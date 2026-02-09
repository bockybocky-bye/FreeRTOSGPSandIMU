#pragma once
#include "mounts.h"

// Rnb = rotation body->nav(ENU)
// out = Rnb * r_b
void lever_arm_rotate_to_nav(const float Rnb[3][3], const mount_offset_t* r_b, float out_nav[3]);

// v_gps_pred = v_ref + Rnb*(omega x r_b)
void lever_arm_gps_vel_pred(const float v_ref[3], const float Rnb[3][3],
                            const float omega_b[3], const mount_offset_t* r_b,
                            float v_gps_pred[3]);

// a_ref = a_meas - (w x (w x r))
void lever_arm_acc_to_ref_b(const float a_i_b[3], const float omega_b[3],
                            const mount_offset_t* r_i,
                            float a_ref_b[3]);