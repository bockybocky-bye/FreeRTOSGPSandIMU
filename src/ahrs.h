#ifndef AHRS_H
#define AHRS_H

#include <stdint.h>

typedef struct {
  float q[4];       // quaternion [w x y z]
  float intErr[3];  // integral of error (approx gyro bias)
  float Kp;         // proportional gain
  float Ki;         // integral gain
} AHRSState;

/** init state */
void ahrs_init(AHRSState *s, float kp, float ki);

/** reset quaternion + integrator */
void ahrs_reset(AHRSState *s);

/**
 * Update AHRS using gyro+accel only (fallback when mag missing/noisy)
 * gx,gy,gz: rad/s
 * ax,ay,az: m/s^2 (any unit ok; will be normalized internally)
 * dt: s
 */
void ahrs_update_imu(AHRSState *s,
                     float gx, float gy, float gz,
                     float ax, float ay, float az,
                     float dt);

/**
 * Update AHRS using gyro+accel+mag
 * mx,my,mz: uT (any unit ok; will be normalized internally)
 */
void ahrs_update(AHRSState *s,
                 float gx, float gy, float gz,
                 float ax, float ay, float az,
                 float mx, float my, float mz,
                 float dt);

/**
 * Get roll/pitch/yaw (deg). yaw already wrapped to [0,360)
 * declination_deg: add declination here (W negative)
 */
void ahrs_get_rpy_deg(const AHRSState *s,
                      float declination_deg,
                      float *roll_deg,
                      float *pitch_deg,
                      float *yaw_deg);

void ahrs_set_gains(AHRSState *s, float Kp, float Ki);

#endif