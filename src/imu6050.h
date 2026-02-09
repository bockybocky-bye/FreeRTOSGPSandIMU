#pragma once
#include <stdint.h>
#include "axis_amp3_t.h"

typedef struct {
  float ax, ay, az;   // m/s^2
  float gx, gy, gz;   // rad/s
} Imu6050Data;



void imu6050_init();
bool imu6050_read(Imu6050Data &out);

// raw helpers (optional)
bool imu6050_read_accel_g_raw(float *ax_g, float *ay_g, float *az_g);
bool imu6050_read_gyro_rad_raw(float *gx, float *gy, float *gz);

// calibration setters (เหมือนของเดิม)
void imu6050_set_accel_calibration(float axb_mps2, float ayb_mps2, float azb_mps2,
                                   float asx, float asy, float asz);
void imu6050_set_gyro_bias(float gxb_rads, float gyb_rads, float gzb_rads);

// axis map (alignment)
void imu6050_set_axis_map(axis_map3_t m);
void imu6050_get_axis_map(axis_map3_t *m);

void imu6050_get_gyro_bias(float *bx, float *by, float *bz);
