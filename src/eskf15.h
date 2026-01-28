#ifndef ESKF15
#define ESKF15

typedef struct{
  // nominal state: x = [p, v, q, bg, ba]
  // p,v in local navigation frame (แนะนำ ENU: [E,N,U])
  float p[3];     // Position (ENU) [m]
  float v[3];     // Velocity (ENU) [m/s]
  float q[4];     // [w,x,y,z] - (q_nb) - Body to Nav
  float bg[3];    // gyro bias (rad/s)
  float ba[3];    // accel bias (m/s^2)

  // error covariance for δx = [δp, δv, δθ, δbg, δba]  => 15x15
  float P[15][15];

  // gravity in nav frame (ENU => [0,0,-g])
  float g_n[3];

  // noise params (tuning)
  // accel/gyro measurement noise std (continuous) used as impulses ~ dt^2
  float sigma_acc;     // [m/s^2]
  float sigma_gyro;    // [rad/s]
  // bias random walk std
  float sigma_bg_rw;   // [rad/s/sqrt(s)]
  float sigma_ba_rw;   // [m/s^2/sqrt(s)]
}eskf15_t;

// init state + covariance
void eskf15_init(eskf15_t* s);

// predict with IMU (gyro, acc in body frame)
void eskf15_predict(eskf15_t* s, const float gyro[3], const float acc[3], float dt);

void eskf15_set_process_noise(eskf15_t* s,
                              float sigma_acc,
                              float sigma_gyro,
                              float sigma_bg_rw,
                              float sigma_ba_rw);

// GPS position update (position only): z = [E,N,U] (meters)
// R_gps = measurement covariance 3x3
// return false if update rejected (det small, NaN, etc)

int eskf15_update_gps_pos(eskf15_t* s, const float gps_p_enu[3],
                          float sigma_xy, float sigma_z);

int eskf15_update_gps_vel(eskf15_t* s, const float gps_v_enu[3],
                          float sigma_vxy, float sigma_vz);

void eskf15_update_height_constraint(eskf15_t* s, float target_z, float sigma_constraint);
void eskf15_update_heading(eskf15_t* s, float meas_yaw_rad, float sigma_yaw);

#endif