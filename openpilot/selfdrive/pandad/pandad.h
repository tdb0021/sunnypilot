#pragma once

#include <string>

#include "common/params.h"
#include "selfdrive/pandad/panda.h"

void pandad_main_thread(std::string serial);

// deprecated devices
static const std::vector<cereal::PandaState::PandaType> SUPPORTED_PANDA_TYPES = {
  cereal::PandaState::PandaType::RED_PANDA,
  cereal::PandaState::PandaType::TRES,
  cereal::PandaState::PandaType::CUATRO,
};


class PandaSafety {
public:
  PandaSafety(Panda *panda) : panda_(panda) {}
  void configureSafetyMode(bool is_onroad);
  void updateCanIhsListen();
  bool keepCanIhsOffroad(bool is_onroad);
  bool getOffroadMode();

private:
  void updateMultiplexingMode();
  std::vector<std::string> fetchCarParams();
  void setSafetyMode(const std::vector<std::string> &params_string);

  bool initialized_ = false;
  bool log_once_ = false;
  bool safety_configured_ = false;
  bool prev_obd_multiplexing_ = false;
  bool can_ihs_listen_ = false;
  bool can_ihs_keep_offroad_ = false;
  bool can_ihs_speed_set_ = false;
  uint8_t can_ihs_last_harness_ = 0;
  uint16_t can_ihs_last_safety_param_ = 0;
  uint32_t can_ihs_last_uptime_ = 0;
  Panda *panda_;
  Params params_;
};
