#include "AHRS.h"
#include "Quaternion.h"
#include <math.h>


// NED (North-East-Down) ครับ (หรือพูดให้ถูกคือ Body-Frame Heading ที่ 0 องศา = ทิศหน้ารถ/แกน X)
// ---------- helpers ----------
static inline void normalize3(float v[3]) {
  float n = sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]);
  if (n < 1e-9f) { v[0]=v[1]=v[2]=0; return; }
  float inv = 1.0f / n;
  v[0]*=inv; v[1]*=inv; v[2]*=inv;
}

static inline float wrap360(float deg){
  while (deg < 0.0f) deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}


void ahrs_init(AHRSState *s, float kp, float ki){
  s->q[0]=1.0f; s->q[1]=0.0f; s->q[2]=0.0f; s->q[3]=0.0f;
  s->intErr[0]=0.0f; s->intErr[1]=0.0f; s->intErr[2]=0.0f;
  s->Kp = kp;
  s->Ki = ki;
}

void ahrs_reset(AHRSState *s){
  s->q[0]=1.0f; s->q[1]=0.0f; s->q[2]=0.0f; s->q[3]=0.0f;
  s->intErr[0]=0.0f; s->intErr[1]=0.0f; s->intErr[2]=0.0f;
}

void ahrs_update_imu(AHRSState *s,
                     float gx, float gy, float gz,
                     float ax, float ay, float az,
                     float dt)
{
  if (dt <= 0.0f) return;

  // optional accel gating (ลดผลตอนมี dynamic)
  float an = sqrtf(ax*ax + ay*ay + az*az);
  bool accel_ok = (an > 7.5f && an < 11.5f); // ~9.8 ±2
  float a[3] = {ax, ay, az};
  normalize3(a);
  if (!accel_ok) { a[0]=a[1]=a[2]=0; }

  float q0=s->q[0], q1=s->q[1], q2=s->q[2], q3=s->q[3];

  // estimated gravity direction (unit) in body frame
  float vx = 2.0f*(q1*q3 - q0*q2);
  float vy = 2.0f*(q0*q1 + q2*q3);
  float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

  // error = a x v
  float ex = (a[1]*vz - a[2]*vy);
  float ey = (a[2]*vx - a[0]*vz);
  float ez = (a[0]*vy - a[1]*vx);

  // integral
  if (s->Ki > 0.0f) {
    s->intErr[0] += ex * dt;
    s->intErr[1] += ey * dt;
    s->intErr[2] += ez * dt;
    gx += s->Ki * s->intErr[0];
    gy += s->Ki * s->intErr[1];
    gz += s->Ki * s->intErr[2];
  } else {
    s->intErr[0]=s->intErr[1]=s->intErr[2]=0.0f;
  }

  // proportional
  gx += s->Kp * ex;
  gy += s->Kp * ey;
  gz += s->Kp * ez;

  // propagate quaternion (gyro already corrected)
  quat_update(s->q, gx, gy, gz, dt);
}

void ahrs_update(AHRSState *s,
                 float gx, float gy, float gz,
                 float ax, float ay, float az,
                 float mx, float my, float mz,
                 float dt)
{
  if (dt <= 0.0f) return;

  // accel gating
  float an = sqrtf(ax*ax + ay*ay + az*az);
  bool accel_ok = (an > 7.5f && an < 11.5f);

  float a[3] = {ax, ay, az};
  normalize3(a);
  if (!accel_ok) { a[0]=a[1]=a[2]=0; }

  float m[3] = {mx, my, mz};
  normalize3(m);
  // ถ้า mag แทบเป็น 0 ให้ fallback IMU
  if (fabsf(m[0])<1e-6f && fabsf(m[1])<1e-6f && fabsf(m[2])<1e-6f) {
    ahrs_update_imu(s, gx, gy, gz, ax, ay, az, dt);
    return;
  }

  float q0=s->q[0], q1=s->q[1], q2=s->q[2], q3=s->q[3];

  // estimated gravity
  float vx = 2.0f*(q1*q3 - q0*q2);
  float vy = 2.0f*(q0*q1 + q2*q3);
  float vz = q0*q0 - q1*q1 - q2*q2 + q3*q3;

  float ex=0.0f, ey=0.0f, ez=0.0f;

  // accel error
  ex += (a[1]*vz - a[2]*vy);
  ey += (a[2]*vx - a[0]*vz);
  ez += (a[0]*vy - a[1]*vx);

  // reference direction of Earth's magnetic field
  float hx = 2.0f*m[0]*(0.5f - q2*q2 - q3*q3)
           + 2.0f*m[1]*(q1*q2 - q0*q3)
           + 2.0f*m[2]*(q1*q3 + q0*q2);
  float hy = 2.0f*m[0]*(q1*q2 + q0*q3)
           + 2.0f*m[1]*(0.5f - q1*q1 - q3*q3)
           + 2.0f*m[2]*(q2*q3 - q0*q1);
  float bx = sqrtf(hx*hx + hy*hy);
  float bz = 2.0f*m[0]*(q1*q3 - q0*q2)
           + 2.0f*m[1]*(q2*q3 + q0*q1)
           + 2.0f*m[2]*(0.5f - q1*q1 - q2*q2);

  // estimated mag direction
  float wx = bx*(0.5f - q2*q2 - q3*q3) + bz*(q1*q3 - q0*q2);
  float wy = bx*(q1*q2 - q0*q3)       + bz*(q0*q1 + q2*q3);
  float wz = bx*(q0*q2 + q1*q3)       + bz*(0.5f - q1*q1 - q2*q2);

  // mag error
  ex += (m[1]*wz - m[2]*wy);
  ey += (m[2]*wx - m[0]*wz);
  ez += (m[0]*wy - m[1]*wx);

  // integral
  if (s->Ki > 0.0f) {
    s->intErr[0] += ex * dt;
    s->intErr[1] += ey * dt;
    s->intErr[2] += ez * dt;
    gx += s->Ki * s->intErr[0];
    gy += s->Ki * s->intErr[1];
    gz += s->Ki * s->intErr[2];
  } else {
    s->intErr[0]=s->intErr[1]=s->intErr[2]=0.0f;
  }

  // proportional
  gx += s->Kp * ex;
  gy += s->Kp * ey;
  gz += s->Kp * ez;

  quat_update(s->q, gx, gy, gz, dt);
}

void ahrs_get_rpy_deg(const AHRSState *s,
                      float declination_deg,
                      float *roll_deg,
                      float *pitch_deg,
                      float *yaw_deg)
{
  float r,p,y;
  quat_to_euler(s->q, &r, &p, &y); // radians

  float rd = r * 180.0f / (float)M_PI;
  float pd = p * 180.0f / (float)M_PI;
  float yd = y * 180.0f / (float)M_PI;

  yd = wrap360(yd + declination_deg);

  *roll_deg = rd;
  *pitch_deg = pd;
  *yaw_deg = yd;
}

void ahrs_set_gains(AHRSState *s, float Kp, float Ki) {
  s->Kp = Kp;
  s->Ki = Ki;
}
