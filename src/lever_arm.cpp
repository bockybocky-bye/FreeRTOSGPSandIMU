#include "lever_arm.h"
#include <math.h>

//คำนวณ Cross Product ระหว่างเวกเตอร์ a×b
//a คือ Gyro (ω), b คือ Lever Arm (r)
static inline void cross3_arr_vec(const float a[3], const mount_offset_t* b, float out[3]){
  out[0] = a[1]*b->z - a[2]*b->y;
  out[1] = a[2]*b->x - a[0]*b->z;
  out[2] = a[0]*b->y - a[1]*b->x;
}

static inline void cross3_arr_arr(const float a[3], const float b[3], float out[3]){
  out[0] = a[1]*b[2] - a[2]*b[1];
  out[1] = a[2]*b[0] - a[0]*b[2];
  out[2] = a[0]*b[1] - a[1]*b[0];
}


void lever_arm_rotate_to_nav(const float Rnb[3][3], const mount_offset_t* r_b, float out_nav[3]){
  out_nav[0] = Rnb[0][0]*r_b->x + Rnb[0][1]*r_b->y + Rnb[0][2]*r_b->z;
  out_nav[1] = Rnb[1][0]*r_b->x + Rnb[1][1]*r_b->y + Rnb[1][2]*r_b->z;
  out_nav[2] = Rnb[2][0]*r_b->x + Rnb[2][1]*r_b->y + Rnb[2][2]*r_b->z;
}

void lever_arm_gps_vel_pred(const float v_ref[3], const float Rnb[3][3],
                            const float omega_b[3], const mount_offset_t* r_b,
                            float v_gps_pred[3])
{
  float oxr_b[3];
  cross3_arr_vec(omega_b, r_b, oxr_b);

  // dv_nav = Rnb * (omega x r)
  float dv_nav[3];
  dv_nav[0] = Rnb[0][0]*oxr_b[0] + Rnb[0][1]*oxr_b[1] + Rnb[0][2]*oxr_b[2];
  dv_nav[1] = Rnb[1][0]*oxr_b[0] + Rnb[1][1]*oxr_b[1] + Rnb[1][2]*oxr_b[2];
  dv_nav[2] = Rnb[2][0]*oxr_b[0] + Rnb[2][1]*oxr_b[1] + Rnb[2][2]*oxr_b[2];

  v_gps_pred[0] = v_ref[0] + dv_nav[0];
  v_gps_pred[1] = v_ref[1] + dv_nav[1];
  v_gps_pred[2] = v_ref[2] + dv_nav[2];
}

void lever_arm_centripetal_acc_b(const float omega_b[3], const mount_offset_t* r_b,
                                 float a_cent_b[3])
{
  float oxr[3];
  cross3_arr_vec(omega_b, r_b, oxr);          // ω×r  (m/s)

  float oxoxr[3];
  cross3_arr_arr(omega_b, oxr, oxoxr);        // ω×(ω×r)  (m/s^2)

  a_cent_b[0] = oxoxr[0];
  a_cent_b[1] = oxoxr[1];
  a_cent_b[2] = oxoxr[2];
}

// ย้าย accel ของ IMU_i ไปที่ reference (แบบง่าย ยังไม่ใส่ α×r)
// a_center ≈ a_imu - w×(w×r)
// w: rad/s (body frame), r: meters (body frame), a: m/s^2 (body frame)
void lever_arm_acc_to_ref_b(const float a_i_b[3], const float omega_b[3],
                            const mount_offset_t* r_i,
                            float a_ref_b[3])
{
  float a_cent[3];
  lever_arm_centripetal_acc_b(omega_b, r_i, a_cent);

  a_ref_b[0] = a_i_b[0] - a_cent[0];
  a_ref_b[1] = a_i_b[1] - a_cent[1];
  a_ref_b[2] = a_i_b[2] - a_cent[2];
}