#ifndef KVH1775_H
#define KVH1775_H

#include <Arduino.h>
#include "axis_amp3_t.h"
// โครงสร้างข้อมูล (Data Structure)
struct KVH1775Data {
    float gx, gy, gz;  // Gyro (rad/s or deg/s depends on config)
    float ax, ay, az;  // Accel (m/s^2)
    float mx, my, mz;  // Mag (uT)
    float temp;        // Temperature (C)
};


// -------------------- Public API --------------------

void kvh1775_init(HardwareSerial* serialPort, int rx_pin, int tx_pin);

// ตั้งค่า Bias (Calibration)
void kvh1775_set_bias(float gx_bias, float gy_bias, float gz_bias, 
                      float ax_bias, float ay_bias, float az_bias);
void kvh1775_get_bias(float* gx, float* gy, float* gz, float* ax, float* ay, float* az);

// ตั้งค่า Mag Hard/Soft Iron
void kvh1775_set_mag_calib(const float bias[3], const float matrix[3][3]);
void kvh1775_enable_mag_calib(bool enable);

// --- [ส่วนที่เพิ่มใหม่สำหรับ Body Frame & Lever Arm] ---

// ตั้งค่าการหมุนจาก Sensor Frame -> Body Frame
// R[3][3] คือ Rotation Matrix
void kvh1775_set_rotation_matrix(float R[3][3]);

// ตั้งค่า Lever Arm (ระยะห่างจากจุด IMU ไปยังจุด CG ของรถ) หน่วยเมตร
// lx, ly, lz คือระยะ offset
void kvh1775_set_lever_arm(float lx, float ly, float lz);

// ฟังก์ชันอ่านค่าหลัก
bool kvh1775_read(KVH1775Data &out);

// ฟังก์ชัน Calibrate Gyro ขณะหยุดนิ่ง
void kvh1775_calibrate_gyro(int samples);

void kvh1775_set_axis_map(axis_map3_t map);

#endif