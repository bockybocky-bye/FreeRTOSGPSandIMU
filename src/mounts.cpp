#include "mounts.h"
#include <stddef.h> 

// ---------------------------------------------------------
//  CONFIG: Lever Arm Offsets (หน่วย: เมตร)
//  Frame: Body Frame (X=หน้า, Y=ซ้าย, Z=ขึ้น) <-- เช็คทิศดีๆ นะครับ
// ---------------------------------------------------------
static const mount_offset_t offsets[MOUNT_COUNT] = {
    // --- GPS ---
    // GPS: อยู่สูงกว่าจุดหมุน (Z ต้องเป็น +)    
    [MOUNT_GPS_MAIN] = { +0.28f,  +0.00f,  +0.30f }, 
    //[MOUNT_GPS_SEC]  = { -0.30f,  +0.00f,  -0.10f }, 

    // --- IMU ตัวหลัก (จุดอ้างอิง) ---
    // ต้องเป็น 0,0,0 เสมอ เพราะเราให้ตัวนี้เป็นจุดหมุน
    [MOUNT_IMU_9250] = {  -0.12f,   0.00f,   -0.10f }, 

    // --- IMU ตัวเสริม (วัดระยะเทียบกับตัวหลัก) ---
    // ตัวอย่าง: อยู่ขวา14cm
    [MOUNT_IMU_6050] = {  -0.08f,  0.00f,   0.00f }, 
    
    [MOUNT_IMU_1775] = {  0.00f,   0.00f,   0.00f},
    
};

const mount_offset_t* mount_get_config(mount_id_t id) {
    // เช็ค Error กันคนเรียก id เกิน
    if (id < 0 || id >= MOUNT_COUNT) {
        return NULL; 
    }
    return &offsets[id];
}