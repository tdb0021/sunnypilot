#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_5144991326908828386);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_6338209297574345634);
void pose_H_mod_fun(double *state, double *out_7615074617636908574);
void pose_f_fun(double *state, double dt, double *out_2467073793552594415);
void pose_F_fun(double *state, double dt, double *out_7610975354683482865);
void pose_h_4(double *state, double *unused, double *out_6529560116948224728);
void pose_H_4(double *state, double *unused, double *out_5795375891730611713);
void pose_h_10(double *state, double *unused, double *out_3611460020360496774);
void pose_H_10(double *state, double *unused, double *out_3989112003522829731);
void pose_h_13(double *state, double *unused, double *out_1089435772765131099);
void pose_H_13(double *state, double *unused, double *out_1961620428428087689);
void pose_h_14(double *state, double *unused, double *out_7783590521261822406);
void pose_H_14(double *state, double *unused, double *out_2712587459435239417);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}