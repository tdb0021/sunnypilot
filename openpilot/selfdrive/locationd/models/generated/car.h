#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_4197857413990184564);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_4626924277819982861);
void car_H_mod_fun(double *state, double *out_5233666999144831399);
void car_f_fun(double *state, double dt, double *out_4859354145903383675);
void car_F_fun(double *state, double dt, double *out_4445993541070953061);
void car_h_25(double *state, double *unused, double *out_1494840210246091298);
void car_H_25(double *state, double *unused, double *out_8418246231636851108);
void car_h_24(double *state, double *unused, double *out_5245675719880358443);
void car_H_24(double *state, double *unused, double *out_6245596632631351542);
void car_h_30(double *state, double *unused, double *out_3819767838442893909);
void car_H_30(double *state, double *unused, double *out_7510164883565451881);
void car_h_26(double *state, double *unused, double *out_6221319415622431054);
void car_H_26(double *state, double *unused, double *out_4676742912762794884);
void car_h_27(double *state, double *unused, double *out_2438350063147753733);
void car_H_27(double *state, double *unused, double *out_1715786589708817999);
void car_h_29(double *state, double *unused, double *out_4256432199405918094);
void car_H_29(double *state, double *unused, double *out_4400781245823635094);
void car_h_28(double *state, double *unused, double *out_5475136114592086418);
void car_H_28(double *state, double *unused, double *out_6364411517388961345);
void car_h_31(double *state, double *unused, double *out_7642877074437759884);
void car_H_31(double *state, double *unused, double *out_4050534810529443408);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}