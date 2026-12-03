#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_5144991326908828386) {
   out_5144991326908828386[0] = delta_x[0] + nom_x[0];
   out_5144991326908828386[1] = delta_x[1] + nom_x[1];
   out_5144991326908828386[2] = delta_x[2] + nom_x[2];
   out_5144991326908828386[3] = delta_x[3] + nom_x[3];
   out_5144991326908828386[4] = delta_x[4] + nom_x[4];
   out_5144991326908828386[5] = delta_x[5] + nom_x[5];
   out_5144991326908828386[6] = delta_x[6] + nom_x[6];
   out_5144991326908828386[7] = delta_x[7] + nom_x[7];
   out_5144991326908828386[8] = delta_x[8] + nom_x[8];
   out_5144991326908828386[9] = delta_x[9] + nom_x[9];
   out_5144991326908828386[10] = delta_x[10] + nom_x[10];
   out_5144991326908828386[11] = delta_x[11] + nom_x[11];
   out_5144991326908828386[12] = delta_x[12] + nom_x[12];
   out_5144991326908828386[13] = delta_x[13] + nom_x[13];
   out_5144991326908828386[14] = delta_x[14] + nom_x[14];
   out_5144991326908828386[15] = delta_x[15] + nom_x[15];
   out_5144991326908828386[16] = delta_x[16] + nom_x[16];
   out_5144991326908828386[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_6338209297574345634) {
   out_6338209297574345634[0] = -nom_x[0] + true_x[0];
   out_6338209297574345634[1] = -nom_x[1] + true_x[1];
   out_6338209297574345634[2] = -nom_x[2] + true_x[2];
   out_6338209297574345634[3] = -nom_x[3] + true_x[3];
   out_6338209297574345634[4] = -nom_x[4] + true_x[4];
   out_6338209297574345634[5] = -nom_x[5] + true_x[5];
   out_6338209297574345634[6] = -nom_x[6] + true_x[6];
   out_6338209297574345634[7] = -nom_x[7] + true_x[7];
   out_6338209297574345634[8] = -nom_x[8] + true_x[8];
   out_6338209297574345634[9] = -nom_x[9] + true_x[9];
   out_6338209297574345634[10] = -nom_x[10] + true_x[10];
   out_6338209297574345634[11] = -nom_x[11] + true_x[11];
   out_6338209297574345634[12] = -nom_x[12] + true_x[12];
   out_6338209297574345634[13] = -nom_x[13] + true_x[13];
   out_6338209297574345634[14] = -nom_x[14] + true_x[14];
   out_6338209297574345634[15] = -nom_x[15] + true_x[15];
   out_6338209297574345634[16] = -nom_x[16] + true_x[16];
   out_6338209297574345634[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_7615074617636908574) {
   out_7615074617636908574[0] = 1.0;
   out_7615074617636908574[1] = 0.0;
   out_7615074617636908574[2] = 0.0;
   out_7615074617636908574[3] = 0.0;
   out_7615074617636908574[4] = 0.0;
   out_7615074617636908574[5] = 0.0;
   out_7615074617636908574[6] = 0.0;
   out_7615074617636908574[7] = 0.0;
   out_7615074617636908574[8] = 0.0;
   out_7615074617636908574[9] = 0.0;
   out_7615074617636908574[10] = 0.0;
   out_7615074617636908574[11] = 0.0;
   out_7615074617636908574[12] = 0.0;
   out_7615074617636908574[13] = 0.0;
   out_7615074617636908574[14] = 0.0;
   out_7615074617636908574[15] = 0.0;
   out_7615074617636908574[16] = 0.0;
   out_7615074617636908574[17] = 0.0;
   out_7615074617636908574[18] = 0.0;
   out_7615074617636908574[19] = 1.0;
   out_7615074617636908574[20] = 0.0;
   out_7615074617636908574[21] = 0.0;
   out_7615074617636908574[22] = 0.0;
   out_7615074617636908574[23] = 0.0;
   out_7615074617636908574[24] = 0.0;
   out_7615074617636908574[25] = 0.0;
   out_7615074617636908574[26] = 0.0;
   out_7615074617636908574[27] = 0.0;
   out_7615074617636908574[28] = 0.0;
   out_7615074617636908574[29] = 0.0;
   out_7615074617636908574[30] = 0.0;
   out_7615074617636908574[31] = 0.0;
   out_7615074617636908574[32] = 0.0;
   out_7615074617636908574[33] = 0.0;
   out_7615074617636908574[34] = 0.0;
   out_7615074617636908574[35] = 0.0;
   out_7615074617636908574[36] = 0.0;
   out_7615074617636908574[37] = 0.0;
   out_7615074617636908574[38] = 1.0;
   out_7615074617636908574[39] = 0.0;
   out_7615074617636908574[40] = 0.0;
   out_7615074617636908574[41] = 0.0;
   out_7615074617636908574[42] = 0.0;
   out_7615074617636908574[43] = 0.0;
   out_7615074617636908574[44] = 0.0;
   out_7615074617636908574[45] = 0.0;
   out_7615074617636908574[46] = 0.0;
   out_7615074617636908574[47] = 0.0;
   out_7615074617636908574[48] = 0.0;
   out_7615074617636908574[49] = 0.0;
   out_7615074617636908574[50] = 0.0;
   out_7615074617636908574[51] = 0.0;
   out_7615074617636908574[52] = 0.0;
   out_7615074617636908574[53] = 0.0;
   out_7615074617636908574[54] = 0.0;
   out_7615074617636908574[55] = 0.0;
   out_7615074617636908574[56] = 0.0;
   out_7615074617636908574[57] = 1.0;
   out_7615074617636908574[58] = 0.0;
   out_7615074617636908574[59] = 0.0;
   out_7615074617636908574[60] = 0.0;
   out_7615074617636908574[61] = 0.0;
   out_7615074617636908574[62] = 0.0;
   out_7615074617636908574[63] = 0.0;
   out_7615074617636908574[64] = 0.0;
   out_7615074617636908574[65] = 0.0;
   out_7615074617636908574[66] = 0.0;
   out_7615074617636908574[67] = 0.0;
   out_7615074617636908574[68] = 0.0;
   out_7615074617636908574[69] = 0.0;
   out_7615074617636908574[70] = 0.0;
   out_7615074617636908574[71] = 0.0;
   out_7615074617636908574[72] = 0.0;
   out_7615074617636908574[73] = 0.0;
   out_7615074617636908574[74] = 0.0;
   out_7615074617636908574[75] = 0.0;
   out_7615074617636908574[76] = 1.0;
   out_7615074617636908574[77] = 0.0;
   out_7615074617636908574[78] = 0.0;
   out_7615074617636908574[79] = 0.0;
   out_7615074617636908574[80] = 0.0;
   out_7615074617636908574[81] = 0.0;
   out_7615074617636908574[82] = 0.0;
   out_7615074617636908574[83] = 0.0;
   out_7615074617636908574[84] = 0.0;
   out_7615074617636908574[85] = 0.0;
   out_7615074617636908574[86] = 0.0;
   out_7615074617636908574[87] = 0.0;
   out_7615074617636908574[88] = 0.0;
   out_7615074617636908574[89] = 0.0;
   out_7615074617636908574[90] = 0.0;
   out_7615074617636908574[91] = 0.0;
   out_7615074617636908574[92] = 0.0;
   out_7615074617636908574[93] = 0.0;
   out_7615074617636908574[94] = 0.0;
   out_7615074617636908574[95] = 1.0;
   out_7615074617636908574[96] = 0.0;
   out_7615074617636908574[97] = 0.0;
   out_7615074617636908574[98] = 0.0;
   out_7615074617636908574[99] = 0.0;
   out_7615074617636908574[100] = 0.0;
   out_7615074617636908574[101] = 0.0;
   out_7615074617636908574[102] = 0.0;
   out_7615074617636908574[103] = 0.0;
   out_7615074617636908574[104] = 0.0;
   out_7615074617636908574[105] = 0.0;
   out_7615074617636908574[106] = 0.0;
   out_7615074617636908574[107] = 0.0;
   out_7615074617636908574[108] = 0.0;
   out_7615074617636908574[109] = 0.0;
   out_7615074617636908574[110] = 0.0;
   out_7615074617636908574[111] = 0.0;
   out_7615074617636908574[112] = 0.0;
   out_7615074617636908574[113] = 0.0;
   out_7615074617636908574[114] = 1.0;
   out_7615074617636908574[115] = 0.0;
   out_7615074617636908574[116] = 0.0;
   out_7615074617636908574[117] = 0.0;
   out_7615074617636908574[118] = 0.0;
   out_7615074617636908574[119] = 0.0;
   out_7615074617636908574[120] = 0.0;
   out_7615074617636908574[121] = 0.0;
   out_7615074617636908574[122] = 0.0;
   out_7615074617636908574[123] = 0.0;
   out_7615074617636908574[124] = 0.0;
   out_7615074617636908574[125] = 0.0;
   out_7615074617636908574[126] = 0.0;
   out_7615074617636908574[127] = 0.0;
   out_7615074617636908574[128] = 0.0;
   out_7615074617636908574[129] = 0.0;
   out_7615074617636908574[130] = 0.0;
   out_7615074617636908574[131] = 0.0;
   out_7615074617636908574[132] = 0.0;
   out_7615074617636908574[133] = 1.0;
   out_7615074617636908574[134] = 0.0;
   out_7615074617636908574[135] = 0.0;
   out_7615074617636908574[136] = 0.0;
   out_7615074617636908574[137] = 0.0;
   out_7615074617636908574[138] = 0.0;
   out_7615074617636908574[139] = 0.0;
   out_7615074617636908574[140] = 0.0;
   out_7615074617636908574[141] = 0.0;
   out_7615074617636908574[142] = 0.0;
   out_7615074617636908574[143] = 0.0;
   out_7615074617636908574[144] = 0.0;
   out_7615074617636908574[145] = 0.0;
   out_7615074617636908574[146] = 0.0;
   out_7615074617636908574[147] = 0.0;
   out_7615074617636908574[148] = 0.0;
   out_7615074617636908574[149] = 0.0;
   out_7615074617636908574[150] = 0.0;
   out_7615074617636908574[151] = 0.0;
   out_7615074617636908574[152] = 1.0;
   out_7615074617636908574[153] = 0.0;
   out_7615074617636908574[154] = 0.0;
   out_7615074617636908574[155] = 0.0;
   out_7615074617636908574[156] = 0.0;
   out_7615074617636908574[157] = 0.0;
   out_7615074617636908574[158] = 0.0;
   out_7615074617636908574[159] = 0.0;
   out_7615074617636908574[160] = 0.0;
   out_7615074617636908574[161] = 0.0;
   out_7615074617636908574[162] = 0.0;
   out_7615074617636908574[163] = 0.0;
   out_7615074617636908574[164] = 0.0;
   out_7615074617636908574[165] = 0.0;
   out_7615074617636908574[166] = 0.0;
   out_7615074617636908574[167] = 0.0;
   out_7615074617636908574[168] = 0.0;
   out_7615074617636908574[169] = 0.0;
   out_7615074617636908574[170] = 0.0;
   out_7615074617636908574[171] = 1.0;
   out_7615074617636908574[172] = 0.0;
   out_7615074617636908574[173] = 0.0;
   out_7615074617636908574[174] = 0.0;
   out_7615074617636908574[175] = 0.0;
   out_7615074617636908574[176] = 0.0;
   out_7615074617636908574[177] = 0.0;
   out_7615074617636908574[178] = 0.0;
   out_7615074617636908574[179] = 0.0;
   out_7615074617636908574[180] = 0.0;
   out_7615074617636908574[181] = 0.0;
   out_7615074617636908574[182] = 0.0;
   out_7615074617636908574[183] = 0.0;
   out_7615074617636908574[184] = 0.0;
   out_7615074617636908574[185] = 0.0;
   out_7615074617636908574[186] = 0.0;
   out_7615074617636908574[187] = 0.0;
   out_7615074617636908574[188] = 0.0;
   out_7615074617636908574[189] = 0.0;
   out_7615074617636908574[190] = 1.0;
   out_7615074617636908574[191] = 0.0;
   out_7615074617636908574[192] = 0.0;
   out_7615074617636908574[193] = 0.0;
   out_7615074617636908574[194] = 0.0;
   out_7615074617636908574[195] = 0.0;
   out_7615074617636908574[196] = 0.0;
   out_7615074617636908574[197] = 0.0;
   out_7615074617636908574[198] = 0.0;
   out_7615074617636908574[199] = 0.0;
   out_7615074617636908574[200] = 0.0;
   out_7615074617636908574[201] = 0.0;
   out_7615074617636908574[202] = 0.0;
   out_7615074617636908574[203] = 0.0;
   out_7615074617636908574[204] = 0.0;
   out_7615074617636908574[205] = 0.0;
   out_7615074617636908574[206] = 0.0;
   out_7615074617636908574[207] = 0.0;
   out_7615074617636908574[208] = 0.0;
   out_7615074617636908574[209] = 1.0;
   out_7615074617636908574[210] = 0.0;
   out_7615074617636908574[211] = 0.0;
   out_7615074617636908574[212] = 0.0;
   out_7615074617636908574[213] = 0.0;
   out_7615074617636908574[214] = 0.0;
   out_7615074617636908574[215] = 0.0;
   out_7615074617636908574[216] = 0.0;
   out_7615074617636908574[217] = 0.0;
   out_7615074617636908574[218] = 0.0;
   out_7615074617636908574[219] = 0.0;
   out_7615074617636908574[220] = 0.0;
   out_7615074617636908574[221] = 0.0;
   out_7615074617636908574[222] = 0.0;
   out_7615074617636908574[223] = 0.0;
   out_7615074617636908574[224] = 0.0;
   out_7615074617636908574[225] = 0.0;
   out_7615074617636908574[226] = 0.0;
   out_7615074617636908574[227] = 0.0;
   out_7615074617636908574[228] = 1.0;
   out_7615074617636908574[229] = 0.0;
   out_7615074617636908574[230] = 0.0;
   out_7615074617636908574[231] = 0.0;
   out_7615074617636908574[232] = 0.0;
   out_7615074617636908574[233] = 0.0;
   out_7615074617636908574[234] = 0.0;
   out_7615074617636908574[235] = 0.0;
   out_7615074617636908574[236] = 0.0;
   out_7615074617636908574[237] = 0.0;
   out_7615074617636908574[238] = 0.0;
   out_7615074617636908574[239] = 0.0;
   out_7615074617636908574[240] = 0.0;
   out_7615074617636908574[241] = 0.0;
   out_7615074617636908574[242] = 0.0;
   out_7615074617636908574[243] = 0.0;
   out_7615074617636908574[244] = 0.0;
   out_7615074617636908574[245] = 0.0;
   out_7615074617636908574[246] = 0.0;
   out_7615074617636908574[247] = 1.0;
   out_7615074617636908574[248] = 0.0;
   out_7615074617636908574[249] = 0.0;
   out_7615074617636908574[250] = 0.0;
   out_7615074617636908574[251] = 0.0;
   out_7615074617636908574[252] = 0.0;
   out_7615074617636908574[253] = 0.0;
   out_7615074617636908574[254] = 0.0;
   out_7615074617636908574[255] = 0.0;
   out_7615074617636908574[256] = 0.0;
   out_7615074617636908574[257] = 0.0;
   out_7615074617636908574[258] = 0.0;
   out_7615074617636908574[259] = 0.0;
   out_7615074617636908574[260] = 0.0;
   out_7615074617636908574[261] = 0.0;
   out_7615074617636908574[262] = 0.0;
   out_7615074617636908574[263] = 0.0;
   out_7615074617636908574[264] = 0.0;
   out_7615074617636908574[265] = 0.0;
   out_7615074617636908574[266] = 1.0;
   out_7615074617636908574[267] = 0.0;
   out_7615074617636908574[268] = 0.0;
   out_7615074617636908574[269] = 0.0;
   out_7615074617636908574[270] = 0.0;
   out_7615074617636908574[271] = 0.0;
   out_7615074617636908574[272] = 0.0;
   out_7615074617636908574[273] = 0.0;
   out_7615074617636908574[274] = 0.0;
   out_7615074617636908574[275] = 0.0;
   out_7615074617636908574[276] = 0.0;
   out_7615074617636908574[277] = 0.0;
   out_7615074617636908574[278] = 0.0;
   out_7615074617636908574[279] = 0.0;
   out_7615074617636908574[280] = 0.0;
   out_7615074617636908574[281] = 0.0;
   out_7615074617636908574[282] = 0.0;
   out_7615074617636908574[283] = 0.0;
   out_7615074617636908574[284] = 0.0;
   out_7615074617636908574[285] = 1.0;
   out_7615074617636908574[286] = 0.0;
   out_7615074617636908574[287] = 0.0;
   out_7615074617636908574[288] = 0.0;
   out_7615074617636908574[289] = 0.0;
   out_7615074617636908574[290] = 0.0;
   out_7615074617636908574[291] = 0.0;
   out_7615074617636908574[292] = 0.0;
   out_7615074617636908574[293] = 0.0;
   out_7615074617636908574[294] = 0.0;
   out_7615074617636908574[295] = 0.0;
   out_7615074617636908574[296] = 0.0;
   out_7615074617636908574[297] = 0.0;
   out_7615074617636908574[298] = 0.0;
   out_7615074617636908574[299] = 0.0;
   out_7615074617636908574[300] = 0.0;
   out_7615074617636908574[301] = 0.0;
   out_7615074617636908574[302] = 0.0;
   out_7615074617636908574[303] = 0.0;
   out_7615074617636908574[304] = 1.0;
   out_7615074617636908574[305] = 0.0;
   out_7615074617636908574[306] = 0.0;
   out_7615074617636908574[307] = 0.0;
   out_7615074617636908574[308] = 0.0;
   out_7615074617636908574[309] = 0.0;
   out_7615074617636908574[310] = 0.0;
   out_7615074617636908574[311] = 0.0;
   out_7615074617636908574[312] = 0.0;
   out_7615074617636908574[313] = 0.0;
   out_7615074617636908574[314] = 0.0;
   out_7615074617636908574[315] = 0.0;
   out_7615074617636908574[316] = 0.0;
   out_7615074617636908574[317] = 0.0;
   out_7615074617636908574[318] = 0.0;
   out_7615074617636908574[319] = 0.0;
   out_7615074617636908574[320] = 0.0;
   out_7615074617636908574[321] = 0.0;
   out_7615074617636908574[322] = 0.0;
   out_7615074617636908574[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_2467073793552594415) {
   out_2467073793552594415[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_2467073793552594415[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_2467073793552594415[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_2467073793552594415[3] = dt*state[12] + state[3];
   out_2467073793552594415[4] = dt*state[13] + state[4];
   out_2467073793552594415[5] = dt*state[14] + state[5];
   out_2467073793552594415[6] = state[6];
   out_2467073793552594415[7] = state[7];
   out_2467073793552594415[8] = state[8];
   out_2467073793552594415[9] = state[9];
   out_2467073793552594415[10] = state[10];
   out_2467073793552594415[11] = state[11];
   out_2467073793552594415[12] = state[12];
   out_2467073793552594415[13] = state[13];
   out_2467073793552594415[14] = state[14];
   out_2467073793552594415[15] = state[15];
   out_2467073793552594415[16] = state[16];
   out_2467073793552594415[17] = state[17];
}
void F_fun(double *state, double dt, double *out_7610975354683482865) {
   out_7610975354683482865[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7610975354683482865[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7610975354683482865[2] = 0;
   out_7610975354683482865[3] = 0;
   out_7610975354683482865[4] = 0;
   out_7610975354683482865[5] = 0;
   out_7610975354683482865[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7610975354683482865[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7610975354683482865[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_7610975354683482865[9] = 0;
   out_7610975354683482865[10] = 0;
   out_7610975354683482865[11] = 0;
   out_7610975354683482865[12] = 0;
   out_7610975354683482865[13] = 0;
   out_7610975354683482865[14] = 0;
   out_7610975354683482865[15] = 0;
   out_7610975354683482865[16] = 0;
   out_7610975354683482865[17] = 0;
   out_7610975354683482865[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_7610975354683482865[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_7610975354683482865[20] = 0;
   out_7610975354683482865[21] = 0;
   out_7610975354683482865[22] = 0;
   out_7610975354683482865[23] = 0;
   out_7610975354683482865[24] = 0;
   out_7610975354683482865[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_7610975354683482865[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_7610975354683482865[27] = 0;
   out_7610975354683482865[28] = 0;
   out_7610975354683482865[29] = 0;
   out_7610975354683482865[30] = 0;
   out_7610975354683482865[31] = 0;
   out_7610975354683482865[32] = 0;
   out_7610975354683482865[33] = 0;
   out_7610975354683482865[34] = 0;
   out_7610975354683482865[35] = 0;
   out_7610975354683482865[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7610975354683482865[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7610975354683482865[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7610975354683482865[39] = 0;
   out_7610975354683482865[40] = 0;
   out_7610975354683482865[41] = 0;
   out_7610975354683482865[42] = 0;
   out_7610975354683482865[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7610975354683482865[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_7610975354683482865[45] = 0;
   out_7610975354683482865[46] = 0;
   out_7610975354683482865[47] = 0;
   out_7610975354683482865[48] = 0;
   out_7610975354683482865[49] = 0;
   out_7610975354683482865[50] = 0;
   out_7610975354683482865[51] = 0;
   out_7610975354683482865[52] = 0;
   out_7610975354683482865[53] = 0;
   out_7610975354683482865[54] = 0;
   out_7610975354683482865[55] = 0;
   out_7610975354683482865[56] = 0;
   out_7610975354683482865[57] = 1;
   out_7610975354683482865[58] = 0;
   out_7610975354683482865[59] = 0;
   out_7610975354683482865[60] = 0;
   out_7610975354683482865[61] = 0;
   out_7610975354683482865[62] = 0;
   out_7610975354683482865[63] = 0;
   out_7610975354683482865[64] = 0;
   out_7610975354683482865[65] = 0;
   out_7610975354683482865[66] = dt;
   out_7610975354683482865[67] = 0;
   out_7610975354683482865[68] = 0;
   out_7610975354683482865[69] = 0;
   out_7610975354683482865[70] = 0;
   out_7610975354683482865[71] = 0;
   out_7610975354683482865[72] = 0;
   out_7610975354683482865[73] = 0;
   out_7610975354683482865[74] = 0;
   out_7610975354683482865[75] = 0;
   out_7610975354683482865[76] = 1;
   out_7610975354683482865[77] = 0;
   out_7610975354683482865[78] = 0;
   out_7610975354683482865[79] = 0;
   out_7610975354683482865[80] = 0;
   out_7610975354683482865[81] = 0;
   out_7610975354683482865[82] = 0;
   out_7610975354683482865[83] = 0;
   out_7610975354683482865[84] = 0;
   out_7610975354683482865[85] = dt;
   out_7610975354683482865[86] = 0;
   out_7610975354683482865[87] = 0;
   out_7610975354683482865[88] = 0;
   out_7610975354683482865[89] = 0;
   out_7610975354683482865[90] = 0;
   out_7610975354683482865[91] = 0;
   out_7610975354683482865[92] = 0;
   out_7610975354683482865[93] = 0;
   out_7610975354683482865[94] = 0;
   out_7610975354683482865[95] = 1;
   out_7610975354683482865[96] = 0;
   out_7610975354683482865[97] = 0;
   out_7610975354683482865[98] = 0;
   out_7610975354683482865[99] = 0;
   out_7610975354683482865[100] = 0;
   out_7610975354683482865[101] = 0;
   out_7610975354683482865[102] = 0;
   out_7610975354683482865[103] = 0;
   out_7610975354683482865[104] = dt;
   out_7610975354683482865[105] = 0;
   out_7610975354683482865[106] = 0;
   out_7610975354683482865[107] = 0;
   out_7610975354683482865[108] = 0;
   out_7610975354683482865[109] = 0;
   out_7610975354683482865[110] = 0;
   out_7610975354683482865[111] = 0;
   out_7610975354683482865[112] = 0;
   out_7610975354683482865[113] = 0;
   out_7610975354683482865[114] = 1;
   out_7610975354683482865[115] = 0;
   out_7610975354683482865[116] = 0;
   out_7610975354683482865[117] = 0;
   out_7610975354683482865[118] = 0;
   out_7610975354683482865[119] = 0;
   out_7610975354683482865[120] = 0;
   out_7610975354683482865[121] = 0;
   out_7610975354683482865[122] = 0;
   out_7610975354683482865[123] = 0;
   out_7610975354683482865[124] = 0;
   out_7610975354683482865[125] = 0;
   out_7610975354683482865[126] = 0;
   out_7610975354683482865[127] = 0;
   out_7610975354683482865[128] = 0;
   out_7610975354683482865[129] = 0;
   out_7610975354683482865[130] = 0;
   out_7610975354683482865[131] = 0;
   out_7610975354683482865[132] = 0;
   out_7610975354683482865[133] = 1;
   out_7610975354683482865[134] = 0;
   out_7610975354683482865[135] = 0;
   out_7610975354683482865[136] = 0;
   out_7610975354683482865[137] = 0;
   out_7610975354683482865[138] = 0;
   out_7610975354683482865[139] = 0;
   out_7610975354683482865[140] = 0;
   out_7610975354683482865[141] = 0;
   out_7610975354683482865[142] = 0;
   out_7610975354683482865[143] = 0;
   out_7610975354683482865[144] = 0;
   out_7610975354683482865[145] = 0;
   out_7610975354683482865[146] = 0;
   out_7610975354683482865[147] = 0;
   out_7610975354683482865[148] = 0;
   out_7610975354683482865[149] = 0;
   out_7610975354683482865[150] = 0;
   out_7610975354683482865[151] = 0;
   out_7610975354683482865[152] = 1;
   out_7610975354683482865[153] = 0;
   out_7610975354683482865[154] = 0;
   out_7610975354683482865[155] = 0;
   out_7610975354683482865[156] = 0;
   out_7610975354683482865[157] = 0;
   out_7610975354683482865[158] = 0;
   out_7610975354683482865[159] = 0;
   out_7610975354683482865[160] = 0;
   out_7610975354683482865[161] = 0;
   out_7610975354683482865[162] = 0;
   out_7610975354683482865[163] = 0;
   out_7610975354683482865[164] = 0;
   out_7610975354683482865[165] = 0;
   out_7610975354683482865[166] = 0;
   out_7610975354683482865[167] = 0;
   out_7610975354683482865[168] = 0;
   out_7610975354683482865[169] = 0;
   out_7610975354683482865[170] = 0;
   out_7610975354683482865[171] = 1;
   out_7610975354683482865[172] = 0;
   out_7610975354683482865[173] = 0;
   out_7610975354683482865[174] = 0;
   out_7610975354683482865[175] = 0;
   out_7610975354683482865[176] = 0;
   out_7610975354683482865[177] = 0;
   out_7610975354683482865[178] = 0;
   out_7610975354683482865[179] = 0;
   out_7610975354683482865[180] = 0;
   out_7610975354683482865[181] = 0;
   out_7610975354683482865[182] = 0;
   out_7610975354683482865[183] = 0;
   out_7610975354683482865[184] = 0;
   out_7610975354683482865[185] = 0;
   out_7610975354683482865[186] = 0;
   out_7610975354683482865[187] = 0;
   out_7610975354683482865[188] = 0;
   out_7610975354683482865[189] = 0;
   out_7610975354683482865[190] = 1;
   out_7610975354683482865[191] = 0;
   out_7610975354683482865[192] = 0;
   out_7610975354683482865[193] = 0;
   out_7610975354683482865[194] = 0;
   out_7610975354683482865[195] = 0;
   out_7610975354683482865[196] = 0;
   out_7610975354683482865[197] = 0;
   out_7610975354683482865[198] = 0;
   out_7610975354683482865[199] = 0;
   out_7610975354683482865[200] = 0;
   out_7610975354683482865[201] = 0;
   out_7610975354683482865[202] = 0;
   out_7610975354683482865[203] = 0;
   out_7610975354683482865[204] = 0;
   out_7610975354683482865[205] = 0;
   out_7610975354683482865[206] = 0;
   out_7610975354683482865[207] = 0;
   out_7610975354683482865[208] = 0;
   out_7610975354683482865[209] = 1;
   out_7610975354683482865[210] = 0;
   out_7610975354683482865[211] = 0;
   out_7610975354683482865[212] = 0;
   out_7610975354683482865[213] = 0;
   out_7610975354683482865[214] = 0;
   out_7610975354683482865[215] = 0;
   out_7610975354683482865[216] = 0;
   out_7610975354683482865[217] = 0;
   out_7610975354683482865[218] = 0;
   out_7610975354683482865[219] = 0;
   out_7610975354683482865[220] = 0;
   out_7610975354683482865[221] = 0;
   out_7610975354683482865[222] = 0;
   out_7610975354683482865[223] = 0;
   out_7610975354683482865[224] = 0;
   out_7610975354683482865[225] = 0;
   out_7610975354683482865[226] = 0;
   out_7610975354683482865[227] = 0;
   out_7610975354683482865[228] = 1;
   out_7610975354683482865[229] = 0;
   out_7610975354683482865[230] = 0;
   out_7610975354683482865[231] = 0;
   out_7610975354683482865[232] = 0;
   out_7610975354683482865[233] = 0;
   out_7610975354683482865[234] = 0;
   out_7610975354683482865[235] = 0;
   out_7610975354683482865[236] = 0;
   out_7610975354683482865[237] = 0;
   out_7610975354683482865[238] = 0;
   out_7610975354683482865[239] = 0;
   out_7610975354683482865[240] = 0;
   out_7610975354683482865[241] = 0;
   out_7610975354683482865[242] = 0;
   out_7610975354683482865[243] = 0;
   out_7610975354683482865[244] = 0;
   out_7610975354683482865[245] = 0;
   out_7610975354683482865[246] = 0;
   out_7610975354683482865[247] = 1;
   out_7610975354683482865[248] = 0;
   out_7610975354683482865[249] = 0;
   out_7610975354683482865[250] = 0;
   out_7610975354683482865[251] = 0;
   out_7610975354683482865[252] = 0;
   out_7610975354683482865[253] = 0;
   out_7610975354683482865[254] = 0;
   out_7610975354683482865[255] = 0;
   out_7610975354683482865[256] = 0;
   out_7610975354683482865[257] = 0;
   out_7610975354683482865[258] = 0;
   out_7610975354683482865[259] = 0;
   out_7610975354683482865[260] = 0;
   out_7610975354683482865[261] = 0;
   out_7610975354683482865[262] = 0;
   out_7610975354683482865[263] = 0;
   out_7610975354683482865[264] = 0;
   out_7610975354683482865[265] = 0;
   out_7610975354683482865[266] = 1;
   out_7610975354683482865[267] = 0;
   out_7610975354683482865[268] = 0;
   out_7610975354683482865[269] = 0;
   out_7610975354683482865[270] = 0;
   out_7610975354683482865[271] = 0;
   out_7610975354683482865[272] = 0;
   out_7610975354683482865[273] = 0;
   out_7610975354683482865[274] = 0;
   out_7610975354683482865[275] = 0;
   out_7610975354683482865[276] = 0;
   out_7610975354683482865[277] = 0;
   out_7610975354683482865[278] = 0;
   out_7610975354683482865[279] = 0;
   out_7610975354683482865[280] = 0;
   out_7610975354683482865[281] = 0;
   out_7610975354683482865[282] = 0;
   out_7610975354683482865[283] = 0;
   out_7610975354683482865[284] = 0;
   out_7610975354683482865[285] = 1;
   out_7610975354683482865[286] = 0;
   out_7610975354683482865[287] = 0;
   out_7610975354683482865[288] = 0;
   out_7610975354683482865[289] = 0;
   out_7610975354683482865[290] = 0;
   out_7610975354683482865[291] = 0;
   out_7610975354683482865[292] = 0;
   out_7610975354683482865[293] = 0;
   out_7610975354683482865[294] = 0;
   out_7610975354683482865[295] = 0;
   out_7610975354683482865[296] = 0;
   out_7610975354683482865[297] = 0;
   out_7610975354683482865[298] = 0;
   out_7610975354683482865[299] = 0;
   out_7610975354683482865[300] = 0;
   out_7610975354683482865[301] = 0;
   out_7610975354683482865[302] = 0;
   out_7610975354683482865[303] = 0;
   out_7610975354683482865[304] = 1;
   out_7610975354683482865[305] = 0;
   out_7610975354683482865[306] = 0;
   out_7610975354683482865[307] = 0;
   out_7610975354683482865[308] = 0;
   out_7610975354683482865[309] = 0;
   out_7610975354683482865[310] = 0;
   out_7610975354683482865[311] = 0;
   out_7610975354683482865[312] = 0;
   out_7610975354683482865[313] = 0;
   out_7610975354683482865[314] = 0;
   out_7610975354683482865[315] = 0;
   out_7610975354683482865[316] = 0;
   out_7610975354683482865[317] = 0;
   out_7610975354683482865[318] = 0;
   out_7610975354683482865[319] = 0;
   out_7610975354683482865[320] = 0;
   out_7610975354683482865[321] = 0;
   out_7610975354683482865[322] = 0;
   out_7610975354683482865[323] = 1;
}
void h_4(double *state, double *unused, double *out_6529560116948224728) {
   out_6529560116948224728[0] = state[6] + state[9];
   out_6529560116948224728[1] = state[7] + state[10];
   out_6529560116948224728[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_5795375891730611713) {
   out_5795375891730611713[0] = 0;
   out_5795375891730611713[1] = 0;
   out_5795375891730611713[2] = 0;
   out_5795375891730611713[3] = 0;
   out_5795375891730611713[4] = 0;
   out_5795375891730611713[5] = 0;
   out_5795375891730611713[6] = 1;
   out_5795375891730611713[7] = 0;
   out_5795375891730611713[8] = 0;
   out_5795375891730611713[9] = 1;
   out_5795375891730611713[10] = 0;
   out_5795375891730611713[11] = 0;
   out_5795375891730611713[12] = 0;
   out_5795375891730611713[13] = 0;
   out_5795375891730611713[14] = 0;
   out_5795375891730611713[15] = 0;
   out_5795375891730611713[16] = 0;
   out_5795375891730611713[17] = 0;
   out_5795375891730611713[18] = 0;
   out_5795375891730611713[19] = 0;
   out_5795375891730611713[20] = 0;
   out_5795375891730611713[21] = 0;
   out_5795375891730611713[22] = 0;
   out_5795375891730611713[23] = 0;
   out_5795375891730611713[24] = 0;
   out_5795375891730611713[25] = 1;
   out_5795375891730611713[26] = 0;
   out_5795375891730611713[27] = 0;
   out_5795375891730611713[28] = 1;
   out_5795375891730611713[29] = 0;
   out_5795375891730611713[30] = 0;
   out_5795375891730611713[31] = 0;
   out_5795375891730611713[32] = 0;
   out_5795375891730611713[33] = 0;
   out_5795375891730611713[34] = 0;
   out_5795375891730611713[35] = 0;
   out_5795375891730611713[36] = 0;
   out_5795375891730611713[37] = 0;
   out_5795375891730611713[38] = 0;
   out_5795375891730611713[39] = 0;
   out_5795375891730611713[40] = 0;
   out_5795375891730611713[41] = 0;
   out_5795375891730611713[42] = 0;
   out_5795375891730611713[43] = 0;
   out_5795375891730611713[44] = 1;
   out_5795375891730611713[45] = 0;
   out_5795375891730611713[46] = 0;
   out_5795375891730611713[47] = 1;
   out_5795375891730611713[48] = 0;
   out_5795375891730611713[49] = 0;
   out_5795375891730611713[50] = 0;
   out_5795375891730611713[51] = 0;
   out_5795375891730611713[52] = 0;
   out_5795375891730611713[53] = 0;
}
void h_10(double *state, double *unused, double *out_3611460020360496774) {
   out_3611460020360496774[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_3611460020360496774[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_3611460020360496774[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_3989112003522829731) {
   out_3989112003522829731[0] = 0;
   out_3989112003522829731[1] = 9.8100000000000005*cos(state[1]);
   out_3989112003522829731[2] = 0;
   out_3989112003522829731[3] = 0;
   out_3989112003522829731[4] = -state[8];
   out_3989112003522829731[5] = state[7];
   out_3989112003522829731[6] = 0;
   out_3989112003522829731[7] = state[5];
   out_3989112003522829731[8] = -state[4];
   out_3989112003522829731[9] = 0;
   out_3989112003522829731[10] = 0;
   out_3989112003522829731[11] = 0;
   out_3989112003522829731[12] = 1;
   out_3989112003522829731[13] = 0;
   out_3989112003522829731[14] = 0;
   out_3989112003522829731[15] = 1;
   out_3989112003522829731[16] = 0;
   out_3989112003522829731[17] = 0;
   out_3989112003522829731[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_3989112003522829731[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_3989112003522829731[20] = 0;
   out_3989112003522829731[21] = state[8];
   out_3989112003522829731[22] = 0;
   out_3989112003522829731[23] = -state[6];
   out_3989112003522829731[24] = -state[5];
   out_3989112003522829731[25] = 0;
   out_3989112003522829731[26] = state[3];
   out_3989112003522829731[27] = 0;
   out_3989112003522829731[28] = 0;
   out_3989112003522829731[29] = 0;
   out_3989112003522829731[30] = 0;
   out_3989112003522829731[31] = 1;
   out_3989112003522829731[32] = 0;
   out_3989112003522829731[33] = 0;
   out_3989112003522829731[34] = 1;
   out_3989112003522829731[35] = 0;
   out_3989112003522829731[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_3989112003522829731[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_3989112003522829731[38] = 0;
   out_3989112003522829731[39] = -state[7];
   out_3989112003522829731[40] = state[6];
   out_3989112003522829731[41] = 0;
   out_3989112003522829731[42] = state[4];
   out_3989112003522829731[43] = -state[3];
   out_3989112003522829731[44] = 0;
   out_3989112003522829731[45] = 0;
   out_3989112003522829731[46] = 0;
   out_3989112003522829731[47] = 0;
   out_3989112003522829731[48] = 0;
   out_3989112003522829731[49] = 0;
   out_3989112003522829731[50] = 1;
   out_3989112003522829731[51] = 0;
   out_3989112003522829731[52] = 0;
   out_3989112003522829731[53] = 1;
}
void h_13(double *state, double *unused, double *out_1089435772765131099) {
   out_1089435772765131099[0] = state[3];
   out_1089435772765131099[1] = state[4];
   out_1089435772765131099[2] = state[5];
}
void H_13(double *state, double *unused, double *out_1961620428428087689) {
   out_1961620428428087689[0] = 0;
   out_1961620428428087689[1] = 0;
   out_1961620428428087689[2] = 0;
   out_1961620428428087689[3] = 1;
   out_1961620428428087689[4] = 0;
   out_1961620428428087689[5] = 0;
   out_1961620428428087689[6] = 0;
   out_1961620428428087689[7] = 0;
   out_1961620428428087689[8] = 0;
   out_1961620428428087689[9] = 0;
   out_1961620428428087689[10] = 0;
   out_1961620428428087689[11] = 0;
   out_1961620428428087689[12] = 0;
   out_1961620428428087689[13] = 0;
   out_1961620428428087689[14] = 0;
   out_1961620428428087689[15] = 0;
   out_1961620428428087689[16] = 0;
   out_1961620428428087689[17] = 0;
   out_1961620428428087689[18] = 0;
   out_1961620428428087689[19] = 0;
   out_1961620428428087689[20] = 0;
   out_1961620428428087689[21] = 0;
   out_1961620428428087689[22] = 1;
   out_1961620428428087689[23] = 0;
   out_1961620428428087689[24] = 0;
   out_1961620428428087689[25] = 0;
   out_1961620428428087689[26] = 0;
   out_1961620428428087689[27] = 0;
   out_1961620428428087689[28] = 0;
   out_1961620428428087689[29] = 0;
   out_1961620428428087689[30] = 0;
   out_1961620428428087689[31] = 0;
   out_1961620428428087689[32] = 0;
   out_1961620428428087689[33] = 0;
   out_1961620428428087689[34] = 0;
   out_1961620428428087689[35] = 0;
   out_1961620428428087689[36] = 0;
   out_1961620428428087689[37] = 0;
   out_1961620428428087689[38] = 0;
   out_1961620428428087689[39] = 0;
   out_1961620428428087689[40] = 0;
   out_1961620428428087689[41] = 1;
   out_1961620428428087689[42] = 0;
   out_1961620428428087689[43] = 0;
   out_1961620428428087689[44] = 0;
   out_1961620428428087689[45] = 0;
   out_1961620428428087689[46] = 0;
   out_1961620428428087689[47] = 0;
   out_1961620428428087689[48] = 0;
   out_1961620428428087689[49] = 0;
   out_1961620428428087689[50] = 0;
   out_1961620428428087689[51] = 0;
   out_1961620428428087689[52] = 0;
   out_1961620428428087689[53] = 0;
}
void h_14(double *state, double *unused, double *out_7783590521261822406) {
   out_7783590521261822406[0] = state[6];
   out_7783590521261822406[1] = state[7];
   out_7783590521261822406[2] = state[8];
}
void H_14(double *state, double *unused, double *out_2712587459435239417) {
   out_2712587459435239417[0] = 0;
   out_2712587459435239417[1] = 0;
   out_2712587459435239417[2] = 0;
   out_2712587459435239417[3] = 0;
   out_2712587459435239417[4] = 0;
   out_2712587459435239417[5] = 0;
   out_2712587459435239417[6] = 1;
   out_2712587459435239417[7] = 0;
   out_2712587459435239417[8] = 0;
   out_2712587459435239417[9] = 0;
   out_2712587459435239417[10] = 0;
   out_2712587459435239417[11] = 0;
   out_2712587459435239417[12] = 0;
   out_2712587459435239417[13] = 0;
   out_2712587459435239417[14] = 0;
   out_2712587459435239417[15] = 0;
   out_2712587459435239417[16] = 0;
   out_2712587459435239417[17] = 0;
   out_2712587459435239417[18] = 0;
   out_2712587459435239417[19] = 0;
   out_2712587459435239417[20] = 0;
   out_2712587459435239417[21] = 0;
   out_2712587459435239417[22] = 0;
   out_2712587459435239417[23] = 0;
   out_2712587459435239417[24] = 0;
   out_2712587459435239417[25] = 1;
   out_2712587459435239417[26] = 0;
   out_2712587459435239417[27] = 0;
   out_2712587459435239417[28] = 0;
   out_2712587459435239417[29] = 0;
   out_2712587459435239417[30] = 0;
   out_2712587459435239417[31] = 0;
   out_2712587459435239417[32] = 0;
   out_2712587459435239417[33] = 0;
   out_2712587459435239417[34] = 0;
   out_2712587459435239417[35] = 0;
   out_2712587459435239417[36] = 0;
   out_2712587459435239417[37] = 0;
   out_2712587459435239417[38] = 0;
   out_2712587459435239417[39] = 0;
   out_2712587459435239417[40] = 0;
   out_2712587459435239417[41] = 0;
   out_2712587459435239417[42] = 0;
   out_2712587459435239417[43] = 0;
   out_2712587459435239417[44] = 1;
   out_2712587459435239417[45] = 0;
   out_2712587459435239417[46] = 0;
   out_2712587459435239417[47] = 0;
   out_2712587459435239417[48] = 0;
   out_2712587459435239417[49] = 0;
   out_2712587459435239417[50] = 0;
   out_2712587459435239417[51] = 0;
   out_2712587459435239417[52] = 0;
   out_2712587459435239417[53] = 0;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_5144991326908828386) {
  err_fun(nom_x, delta_x, out_5144991326908828386);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_6338209297574345634) {
  inv_err_fun(nom_x, true_x, out_6338209297574345634);
}
void pose_H_mod_fun(double *state, double *out_7615074617636908574) {
  H_mod_fun(state, out_7615074617636908574);
}
void pose_f_fun(double *state, double dt, double *out_2467073793552594415) {
  f_fun(state,  dt, out_2467073793552594415);
}
void pose_F_fun(double *state, double dt, double *out_7610975354683482865) {
  F_fun(state,  dt, out_7610975354683482865);
}
void pose_h_4(double *state, double *unused, double *out_6529560116948224728) {
  h_4(state, unused, out_6529560116948224728);
}
void pose_H_4(double *state, double *unused, double *out_5795375891730611713) {
  H_4(state, unused, out_5795375891730611713);
}
void pose_h_10(double *state, double *unused, double *out_3611460020360496774) {
  h_10(state, unused, out_3611460020360496774);
}
void pose_H_10(double *state, double *unused, double *out_3989112003522829731) {
  H_10(state, unused, out_3989112003522829731);
}
void pose_h_13(double *state, double *unused, double *out_1089435772765131099) {
  h_13(state, unused, out_1089435772765131099);
}
void pose_H_13(double *state, double *unused, double *out_1961620428428087689) {
  H_13(state, unused, out_1961620428428087689);
}
void pose_h_14(double *state, double *unused, double *out_7783590521261822406) {
  h_14(state, unused, out_7783590521261822406);
}
void pose_H_14(double *state, double *unused, double *out_2712587459435239417) {
  H_14(state, unused, out_2712587459435239417);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
