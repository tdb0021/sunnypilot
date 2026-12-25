#include "selfdrive/pandad/pandad.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "common/swaglog.h"

// Ram HD CAN-IHS tap. Bus 1 (CAN2) is switched onto the comma power RJ45 CAN pins and run at
// 125 kbps, but only once the Ram HD car safety mode is active. Every panda safety-mode change
// resets the OBD mux to normal, so this is re-checked at 10 Hz.
// Set false to restore stock behavior.
static const bool RAM_HD_CAN_IHS_LISTEN = true;
static const uint16_t CAN_IHS_BUS = 1U;
static const uint16_t CAN_IHS_SPEED_KBPS = 125U;
static const uint16_t CHRYSLER_SAFETY_PARAM_RAM_HD = 2U;

void PandaSafety::configureSafetyMode(bool is_onroad) {
  if (is_onroad && !safety_configured_) {
    updateMultiplexingMode();

    auto car_params = fetchCarParams();
    if (!car_params.empty()) {
      LOGW("got %lu bytes CarParams", car_params[0].size());
      LOGW("got %lu bytes CarParamsSP", car_params[1].size());
      setSafetyMode(car_params);
      safety_configured_ = true;
    }
  } else if (!is_onroad) {
    // Ram HD CAN-IHS (Option A): keep the Ram HD Chrysler safety configuration across the offroad transition so
    // bus 1 stays on CAN-IHS and body TX (bus 1 allowlist only) stays possible while parked.
    if (!(RAM_HD_CAN_IHS_LISTEN && can_ihs_keep_offroad_ && safety_configured_)) {
      initialized_ = false;
      safety_configured_ = false;
      log_once_ = false;
    }
  }
}

// True when the Ram HD CAN-IHS listener should stay up: ignition is off or the device is offroad, and the panda is
// still in the Ram HD Chrysler safety mode that was configured onroad. Ignition can drop while deviceState.started
// is still true, so is_onroad alone must not block keep-alive. pandad then skips the switch to NO_OUTPUT and
// keeps panda power save off (power save disables the CAN transceivers and bus 1 RX).
bool PandaSafety::keepCanIhsOffroad(bool is_onroad) {
  can_ihs_keep_offroad_ = false;
  if (!RAM_HD_CAN_IHS_LISTEN || !safety_configured_) {
    return false;
  }
  auto health_opt = panda_->get_state();
  if (!health_opt) {
    return false;
  }
  const health_t health = *health_opt;
  const bool ignition_on = (health.flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN)) != 0U;
  if (is_onroad && ignition_on) {
    can_ihs_keep_offroad_ = false;
    return false;
  }
  const bool car_safety = health.safety_mode_pkt == (uint8_t)cereal::CarParams::SafetyModel::CHRYSLER;
  const bool ram_hd = (health.safety_param_pkt & CHRYSLER_SAFETY_PARAM_RAM_HD) != 0U;
  can_ihs_keep_offroad_ = car_safety && ram_hd;
  return can_ihs_keep_offroad_;
}

void PandaSafety::updateMultiplexingMode() {
  // Initialize to ELM327 without OBD multiplexing for initial fingerprinting
  if (!initialized_) {
    prev_obd_multiplexing_ = false;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, 1U);
    initialized_ = true;
  }

  // Switch between multiplexing modes based on the OBD multiplexing request
  bool obd_multiplexing_requested = params_.getBool("ObdMultiplexingEnabled");
  if (obd_multiplexing_requested != prev_obd_multiplexing_) {
    const uint16_t safety_param = obd_multiplexing_requested ? 0U : 1U;
    panda_->set_safety_model(cereal::CarParams::SafetyModel::ELM327, safety_param);
    prev_obd_multiplexing_ = obd_multiplexing_requested;
    params_.putBool("ObdMultiplexingChanged", true);
  }
}

// TODO-SP: Use structs instead of vector
std::vector<std::string> PandaSafety::fetchCarParams() {
  if (!params_.getBool("FirmwareQueryDone")) {
    return {};
  }

  if (!log_once_) {
    LOGW("Finished FW query, Waiting for params to set safety model");
    log_once_ = true;
  }

  if (!params_.getBool("ControlsReady")) {
    return {};
  }

  std::string car_params = params_.get("CarParams");
  std::string car_params_sp = params_.get("CarParamsSP");
  if (car_params.empty() || car_params_sp.empty()) {
    return {};
  }
  return {car_params, car_params_sp};
}

// TODO-SP: Use structs instead of vector
void PandaSafety::setSafetyMode(const std::vector<std::string> &params_string) {
  AlignedBuffer aligned_buf;
  AlignedBuffer aligned_buf_sp;

  capnp::FlatArrayMessageReader cmsg(aligned_buf.align(params_string[0].data(), params_string[0].size()));
  cereal::CarParams::Reader car_params = cmsg.getRoot<cereal::CarParams>();

  capnp::FlatArrayMessageReader cmsg_sp(aligned_buf_sp.align(params_string[1].data(), params_string[1].size()));
  cereal::CarParamsSP::Reader car_params_sp = cmsg_sp.getRoot<cereal::CarParamsSP>();

  auto safety_configs = car_params.getSafetyConfigs();
  uint16_t alternative_experience = car_params.getAlternativeExperience();
  uint16_t safety_param_sp = car_params_sp.getSafetyParam();

  cereal::CarParams::SafetyModel safety_model = safety_configs[0].getSafetyModel();
  uint16_t safety_param = safety_configs[0].getSafetyParam();

  LOGW("setting safety model: %d, param: %d, alternative experience: %d, param_sp: %d", (int)safety_model, safety_param, alternative_experience, safety_param_sp);
  panda_->set_alternative_experience(alternative_experience, safety_param_sp);
  panda_->set_safety_model(safety_model, safety_param);
}

void PandaSafety::updateCanIhsListen() {
  if (!RAM_HD_CAN_IHS_LISTEN) {
    return;
  }
  auto health_opt = panda_->get_state();
  if (!health_opt) {
    return;
  }
  const health_t health = *health_opt;
  const bool car_safety = health.safety_mode_pkt == (uint8_t)cereal::CarParams::SafetyModel::CHRYSLER;
  const bool ram_hd = (health.safety_param_pkt & CHRYSLER_SAFETY_PARAM_RAM_HD) != 0U;

  if (!(safety_configured_ && car_safety && ram_hd)) {
    // Fingerprinting (ELM327), offroad (NO_OUTPUT), etc: put bus 1 back on the harness pins at
    // the default 500 kbps, as stock.
    if (can_ihs_listen_) {
      panda_->set_obd_multiplexing(false);
      can_ihs_listen_ = false;
    }
    if (can_ihs_speed_set_) {
      panda_->set_can_speed_kbps(CAN_IHS_BUS, 500U);
      can_ihs_speed_set_ = false;
    }
    return;
  }

  // 1) set 125 kbps while bus 1 is still on the (unused) harness pins
  auto can_opt = panda_->get_can_state(CAN_IHS_BUS);
  if (!can_opt) {
    return;
  }
  if (can_opt->can_speed != CAN_IHS_SPEED_KBPS) {
    panda_->set_can_speed_kbps(CAN_IHS_BUS, CAN_IHS_SPEED_KBPS);
    can_ihs_speed_set_ = true;
    can_ihs_listen_ = false;  // re-assert the mux below
  }

  // 2) then connect bus 1 to the comma power RJ45 CAN pins (CAN-IHS). 0xdb does not change the
  // safety mode, so Chrysler safety (and its TX whitelist) stays in place.
  // The panda resets the mux to normal whenever it re-applies its safety mode: harness orientation
  // change (main.c tick), or a panda reboot (uptime goes backwards). Re-assert on those.
  const bool reinit = (health.car_harness_status_pkt != can_ihs_last_harness_) ||
                      (health.safety_param_pkt != can_ihs_last_safety_param_) ||
                      (health.uptime_pkt < can_ihs_last_uptime_);
  can_ihs_last_harness_ = health.car_harness_status_pkt;
  can_ihs_last_safety_param_ = health.safety_param_pkt;
  can_ihs_last_uptime_ = health.uptime_pkt;
  if (!can_ihs_listen_ || reinit) {
    panda_->set_obd_multiplexing(true);
    if (!can_ihs_listen_) {
      LOGW("Ram HD CAN-IHS listen: bus 1 at 125 kbps, OBD mux on");
    }
    can_ihs_listen_ = true;
  }
}

bool PandaSafety::getOffroadMode() {
  auto offroad_mode = params_.getBool("OffroadMode");
  return offroad_mode;
}
