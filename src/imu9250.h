#ifndef IMU9250_H
#define IMU9250_H

#include <Arduino.h>

// ข้อมูลหนึ่ง sample จาก IMU (ใช้ feed เข้า EKF ได้เลย)
struct Imu9250Data
{
    // accelerometer [m/s^2]
    float ax, ay, az;

    // gyroscope [rad/s]
    float gx, gy, gz;

    // magnetometer (หน่วย raw หรือ uT แล้วแต่จะสเกลต่อ)
    float mx, my, mz;

    // มุมจาก accel+mag (ไว้ debug / plot)
    float roll_deg;
    float pitch_deg;
    float yaw_deg;   // 0–360 deg
};

// เรียกครั้งเดียวใน setup()
void imu9250_init();

// อ่านค่าล่าสุดจากเซนเซอร์
// คืนค่า true ถ้าอ่านสำเร็จ (mag อาจยังไม่ ready ก็จะคงค่าก่อนหน้าไว้)
bool imu9250_read(Imu9250Data &out);

void imu9250_calibrate_gyro_accel(int samples);

void imu9250_collect_mag_minmax(int samples,
                                float &mx_min, float &mx_max,
                                float &my_min, float &my_max,
                                float &mz_min, float &mz_max);

void imu9250_compute_mag_calib(float mx_min, float mx_max,
                               float my_min, float my_max,
                               float mz_min, float mz_max);

void imu9250_set_calibration(
  float axb, float ayb, float azb,
  float gxb, float gyb, float gzb,
  float mox, float moy, float moz,
  float msx, float msy, float msz);

bool imu9250_read_mag_raw(int16_t *mx, int16_t *my, int16_t *mz);

// อ่าน mag ดิบเป็น µT (เหมาะสำหรับเอาไปบันทึกเข้า Magneto 1.2)
bool imu9250_read_mag_uT(float *mx_uT, float *my_uT, float *mz_uT);

// อ่าน mag ที่ “คาลิเบรตแล้ว” ด้วยค่าจาก Magneto (Ainv,b)
void imu9250_apply_magneto_cal(float mx_raw_uT, float my_raw_uT, float mz_raw_uT,
                               float *mx_cal, float *my_cal, float *mz_cal);

void imu9250_calibrate_gyro(int samples);

bool imu9250_read_gyro_rad_raw(float *gx, float *gy, float *gz);

bool imu9250_read_accel_g_raw(float *ax_g, float *ay_g, float *az_g);

void imu9250_set_accel_calibration(float axb_mps2, float ayb_mps2, float azb_mps2,
                                   float asx, float asy, float asz);
                              
void imu9250_set_rp_zero(float roll_zero_deg, float pitch_zero_deg);
void imu9250_get_rp_zero(float *roll_zero_deg, float *pitch_zero_deg);

bool imu9250_mag_was_updated(void);

typedef struct {
  // เลือกว่าจะเอาแกนไหนของ SENSOR ไปเป็นแกน X/Y/Z ของ BODY
  // idx: 0=X, 1=Y, 2=Z
  uint8_t ix, iy, iz;

  // เครื่องหมายของแกน BODY (+1 หรือ -1)
  int8_t sx, sy, sz;
} axis_map3_t;

void imu9250_set_axis_map(axis_map3_t m);
void imu9250_get_axis_map(axis_map3_t *m);

static inline void apply_axis_map3(float *x, float *y, float *z);


#endif // IMU9250_H
