#ifndef KVH1775_H
#define KVH1775_H

#include <Arduino.h>


// โครงสร้างข้อมูลสำหรับเก็บค่าที่อ่านได้และผ่านการ Calibrate แล้ว
struct KVH1775Data {
    float gx, gy, gz;   // Gyroscope (Unit depends on sensor config, usually rad/s or deg/s)
    float ax, ay, az;   // Accelerometer (Unit usually g or m/s^2)
    float mx, my, mz;   // Magnetometer (Unit: uT)
    float temp;         // Temperature (C)
};

// --- Function Prototypes ---

// เริ่มต้นการทำงาน Serial
void kvh1775_init(HardwareSerial* serialPort, int rx_pin, int tx_pin);

// ตั้งค่า Bias สำหรับ Gyro และ Accel (ใช้ค่าที่ได้จากการ Calibrate)
void kvh1775_set_bias(float gx_bias, float gy_bias, float gz_bias, 
                      float ax_bias, float ay_bias, float az_bias);

// ตั้งค่า Calibration ของ Magnetometer (Hard Iron Bias + Soft Iron Matrix)
void kvh1775_set_mag_calib(const float bias[3], const float matrix[3][3]);

// เปิด/ปิด การใช้ Mag Calibration
void kvh1775_enable_mag_calib(bool enable);

// อ่านค่าจาก Sensor (Non-blocking) Return true เมื่อได้ Packet ครบ
bool kvh1775_read(KVH1775Data &out);

// ฟังก์ชันหาค่า Gyro Bias แบบง่าย (Blocking function)
// วางเซนเซอร์ให้นิ่งที่สุดก่อนเรียกใช้
void kvh1775_calibrate_gyro(int samples);

void kvh1775_enable_mag_calib(bool enable);

// [เพิ่มใหม่] ฟังก์ชันดึงค่า Bias ปัจจุบันออกมา
void kvh1775_get_bias(float* gx, float* gy, float* gz, float* ax, float* ay, float* az);

// อ่านค่าจาก Sensor (Non-blocking) Return true เมื่อได้ Packet ครบ
bool kvh1775_read(KVH1775Data &out);


#endif