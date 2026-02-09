#pragma once

#include <stdint.h>
#include <stddef.h> // สำหรับ nullptr / NULL

// ใช้ struct เดิมถ้ามีอยู่แล้ว หรือประกาศใหม่
typedef struct { 
    float x; // +Forward (เมตร)
    float y; // +Right (เมตร)
    float z; // +Down (เมตร) <-- เช็ค EKF ดีๆ ว่าใช้ Up หรือ Down
} mount_offset_t;

typedef enum {
  MOUNT_GPS_MAIN = 0,   // GPS ตัวหลัก (ที่ใช้ลง EKF)
  MOUNT_GPS_SEC,        // GPS ตัวรอง (ถ้ามี)

  MOUNT_IMU_MAIN,        // จุดกึ่งกลางรถ หรือ IMU ตัวหลัก (Reference Point)
  MOUNT_IMU_AUX1,       // IMU เสริมตัวที่ 1
  //ถ้ามีเสมอก็ใส่ MOUNT_IMU_AUX...
  MOUNT_COUNT
} mount_id_t;

/**
 * @brief Get lever arm offset from Reference Point (IMU_REF) to Sensor
 * @return Pointer to struct {x,y,z} in Body Frame [meters]
 */
const mount_offset_t* mount_get_config(mount_id_t id);