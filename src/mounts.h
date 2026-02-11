#pragma once

#include <stdint.h>
#include <stddef.h> // สำหรับ nullptr / NULL

// ใช้ struct เดิมถ้ามีอยู่แล้ว หรือประกาศใหม่
typedef struct { 
    float x; // +Forward (เมตร) : ไปข้างหน้าเป็นบวก
    float y; // +Left    (เมตร) : ไปทางซ้ายเป็นบวก (ENU)
    float z; // +Up      (เมตร) : ขึ้นข้างบนเป็นบวก (ENU)
} mount_offset_t;

typedef enum {
  MOUNT_GPS_MAIN = 0,   // GPS ตัวหลัก (ที่ใช้ลง EKF)
  //MOUNT_GPS_SEC,        // GPS ตัวรอง (ถ้ามี)

  MOUNT_IMU_9250,     // ตัวหน้า (หรือตัวหลัก)
  MOUNT_IMU_6050,     // ตัวหลัง (หรือตัวรอง)  //ถ้ามีเสมอก็ใส่ MOUNT_IMU_AUX...
  MOUNT_IMU_1775,
  MOUNT_COUNT
} mount_id_t;

/**
 * @brief Get lever arm offset from Reference Point (IMU_REF) to Sensor
 * @return Pointer to struct {x,y,z} in Body Frame [meters]
 */
const mount_offset_t* mount_get_config(mount_id_t id);