#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "imu6050.h"   
#include "imu9250.h"
#include "gps_queue_enu.h" // <---- [NEW] เปลี่ยนไปใช้ GPS ตัวใหม่
#include "ahrs.h"
#include "eskf15.h"
#include "Quaternion.h"
#include "mounts.h"
#include "lever_arm.h"
#include "kvh1775.h"   // <--- [NEW] เพิ่ม Driver KVH
#include "config.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_timer.h"
#include "esp_log.h"


// ===================== TAGS & CONFIG =====================
static const char* TAG_GPS  = "gps";
static const char* TAG_LOG  = "logger";
static const char* TAG_FUS  = "fusion";
static const char* TAG_IMU  = "imu-cmp";   // <-- เพิ่มบรรทัดนี้

static const int SDA_PIN = 21;
static const int SCL_PIN = 22;

static const int GPS_UART = 1;
static const int GPS_RX   = 16;
static const int GPS_TX   = 17;
static const uint32_t GPS_BAUD = 9600;

// KVH1775 ใช้ UART2 (4, 5) <--- [NEW]
static const int KVH_RX_PIN = 4;
static const int KVH_TX_PIN = 5;
#define KVH_SERIAL Serial2


static const int IMU_HZ = 100;
static const int LOG_HZ = 10;

typedef enum { MODE_AHRS = 0, MODE_EKF = 1, MODE_RAW = 2 , MODE_IMU = 3} FusionMode;

// ===================== STRUCTS =====================
typedef struct {
  uint32_t seq;
  uint64_t t_us;     // timestamp ณ จุดเริ่มอ่านชุดนี้

  // IMU0 = 9250
  float ax0, ay0, az0;
  float gx0, gy0, gz0;
  float mx0, my0, mz0;

  // IMU1 = 6050
  uint8_t imu1_ok;
  float ax1, ay1, az1;
  float gx1, gy1, gz1;

  // IMU2 = KVH1775  <--- [NEW]
  uint8_t imu2_ok;
  float ax2, ay2, az2;
  float gx2, gy2, gz2;
  float mx2, my2, mz2;
  float temp2;

  // timing
  float dt;          // dt ของ loop นี้ (สำหรับ EKF/AHRS ถ้าจะใช้)
  int32_t skew_us;   // t(หลังอ่าน 9250) - t(หลังอ่าน 6050) หรือจะให้เป็น 6050-9250 ก็ได้
  int32_t kvh_age_us;          // now - kvh_frame_time (us)
  uint16_t kvh_backlog_frames; // backlog (frames) before drain
} imu_msg_t;

typedef struct {
  uint32_t seq;
  uint8_t fix_valid, origin_set;
  float E_m, N_m, U_m;
  float E_v, N_v, U_v;
  uint8_t vel_valid; 
} gps_msg_t;

typedef enum {
  CMD_NONE = 0,
  CMD_SET_ORIGIN,
  CMD_CLEAR_ORIGIN,
  MODE_SET_AHRS,
  MODE_SET_EKF,
  MODE_SET_RAW,
  MODE_SET_IMU // <--- New
} sys_cmd_t;

typedef struct {
  uint8_t mode;

  float roll_deg, pitch_deg, yaw_deg;
  // ตำแหน่ง ENU (เมตร)
  float pos_E, pos_N, pos_U;
  // ความเร็ว ENU (เมตร/วินาที)
  float vel_E, vel_N, vel_U;
  // Linear Acceleration (ร่างกายหุ่นยนต์ขยับจริง ไม่รวมแรงดึงดูดโลก)
  float acc_X, acc_Y, acc_Z;
// --- RAW GPS Data (ค่าดิบเอาไว้เทียบดู) ---
  float gps_E, gps_N, gps_U;    // ตำแหน่งดิบ
  float gps_vE, gps_vN, gps_vU; // ความเร็วดิบ

    // --- RAW IMU compare (IMU0=9250, IMU1=6050) ---
  float imu0_ax, imu0_ay, imu0_az, imu0_gx, imu0_gy, imu0_gz;
  float imu0_mx, imu0_my, imu0_mz; 
  float imu1_ax, imu1_ay, imu1_az, imu1_gx, imu1_gy, imu1_gz;
  uint8_t imu1_ok;

  // +++ [เพิ่มตรงนี้] ตัวแปรสำหรับเก็บค่าที่แก้ Lever Arm แล้ว +++
  float imu0_acx, imu0_acy, imu0_acz; // Corrected 9250
  float imu1_acx, imu1_acy, imu1_acz; // Corrected 6050
  float imu2_acx, imu2_acy, imu2_acz; // <--- [NEW] Corrected KVH 

  // IMU2 (KVH)
  float imu2_ax, imu2_ay, imu2_az;
  float imu2_gx, imu2_gy, imu2_gz;
  float imu2_mx, imu2_my, imu2_mz; // <--- [NEW] เพิ่ม Mag ตรงนี้
  uint8_t imu2_ok;

  // raw from IMU0 for existing logs
  float ax, ay, az, gx, gy, gz;

  float bgx, bgy, bgz;
  float bax, bay, baz;

  int32_t imu_skew_us;   // NEW: t9250 - t6050 (microseconds)

  uint8_t gps_fix;
  uint8_t gps_origin;

  // [NEW] เพิ่มตัวนี้ครับ: เก็บสถานะว่าแต่ละแกนใช้ของใคร (Bitmask)
  // Bit 0-2: Accel (X,Y,Z)
  // Bit 3-5: Gyro  (X,Y,Z)
  // Bit 6:   Mag
  uint8_t source_flags;
  int32_t kvh_age_us;
  uint16_t kvh_backlog_frames;
} state_msg_t;

// ===================== GLOBALS =====================
static QueueHandle_t qImu   = nullptr;
static QueueHandle_t qGps   = nullptr;
static QueueHandle_t qCmd   = nullptr;
static QueueHandle_t qState = nullptr;
static QueueHandle_t qGpsRaw = nullptr; //[New]

static gps_feed_enu_t gps;
static AHRSState ahrs;
static eskf15_t ekf;

static volatile FusionMode current_mode = MODE_EKF;



// ฟังก์ชันหาค่ากลาง (Median) จาก 3 ค่า
// ช่วยตัด Noise แบบ Spike ได้ดีมาก โดยไม่ทำให้ข้อมูลช้าจนเกินไป
static float get_median(float v1, float v2, float v3) {
    float nums[3] = {v1, v2, v3};
    // เรียงลำดับจากน้อยไปมาก (Bubble Sort 3 ตัว)
    if (nums[0] > nums[1]) { float t=nums[0]; nums[0]=nums[1]; nums[1]=t; }
    if (nums[1] > nums[2]) { float t=nums[1]; nums[1]=nums[2]; nums[2]=t; }
    if (nums[0] > nums[1]) { float t=nums[0]; nums[0]=nums[1]; nums[1]=t; }
    return nums[1]; // คืนค่าตัวกลาง
}

// Struct สำหรับเก็บประวัติ 3 ค่าล่าสุดของ KVH
typedef struct {
    float ax_buf[3], ay_buf[3], az_buf[3];
    float gx_buf[3], gy_buf[3], gz_buf[3];
    float mx_buf[3], my_buf[3], mz_buf[3];
    uint8_t idx; // ตัวชี้ตำแหน่งปัจจุบัน (0, 1, 2)
} kvh_history_t;

bool gps_raw_push(const GPSRawData* in){
  if (!qGpsRaw || !in) return false;
  return xQueueSend(qGpsRaw, in, 0) == pdTRUE;
}
// GPSRawData raw = ...; gps_raw_push(&raw); 

// ===================== TASK: IMU0 and IMU1 and IMU2=====================
static void task_imu(void*) {
  Imu9250Data imu0;
  Imu6050Data imu1;

  KVH1775Data kvh_raw;
  KVH1775Data kvh_last_good;
  bool kvh_has_new = false;

  // ====== Config ======
  const int FRAME_BYTES = 38;          // ต้องตรงกับ driver
  const int KEEP_FRAMES = 2;           // เหลือไว้ท้าย ๆ 1-2 เฟรม
  const int BACKLOG_LIMIT_FRAMES = 8;  // เกินนี้ flush
  const int MAX_READ_FRAMES = 2;       // อ่านจริง ๆ ต่อรอบไม่เกิน 2 เฟรม

  const float SPIKE_LIMIT_G   = 15.0f;
  const float SPIKE_LIMIT_RAD = 35.0f;

  uint32_t seq = 0;
  uint64_t prev_us = (uint64_t)esp_timer_get_time();

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / IMU_HZ);

  // timing report
  static uint32_t t_report = 0;
  static uint32_t max_loop_us = 0;

  for (;;) {
    const uint64_t t_start_us = (uint64_t)esp_timer_get_time();
    kvh_has_new = false;

    // ----- IMU0 -----
    imu9250_read(imu0);
    uint64_t t_after_9250 = (uint64_t)esp_timer_get_time();

    // ----- IMU1 -----
    bool ok1 = imu6050_read(imu1);
    uint64_t t_after_6050 = (uint64_t)esp_timer_get_time();

    // ----- KVH metrics -----
    uint64_t t_after_kvh = t_after_6050;   // default
    uint16_t backlog_before = 0;
    uint16_t backlog_after  = 0;
    uint32_t kvh_latency_us = 0;           // latency ภายในรอบนี้ (t_after_kvh - t_start_us)

    // 0) backlog before
    int avail0 = Serial2.available();
    if (avail0 < 0) avail0 = 0;
    backlog_before = (uint16_t)(avail0 / FRAME_BYTES);

    // 1) flush ถ้า backlog เยอะ -> ทิ้งเป็นจำนวนเต็มของเฟรม ให้เหลือ KEEP_FRAMES
    if (backlog_before > BACKLOG_LIMIT_FRAMES) {
      int frames_drop = (int)backlog_before - KEEP_FRAMES;
      if (frames_drop < 0) frames_drop = 0;
      int bytes_drop = frames_drop * FRAME_BYTES;

      while (bytes_drop-- > 0 && Serial2.available() > 0) {
        Serial2.read();
      }
    }

    // 2) อ่านแบบคุมจำนวนเฟรม/รอบ เพื่อไม่ให้รอบนี้ยาว
    int frames_read = 0;
    while (Serial2.available() >= FRAME_BYTES && frames_read < MAX_READ_FRAMES) {
      if (kvh1775_read(kvh_raw)) {
        // sanity check เร็ว ๆ
        float acc_g_x = kvh_raw.ax / 9.80665f;
        float acc_g_y = kvh_raw.ay / 9.80665f;
        float acc_g_z = kvh_raw.az / 9.80665f;

        if (fabs(acc_g_x) > SPIKE_LIMIT_G ||
            fabs(acc_g_y) > SPIKE_LIMIT_G ||
            fabs(acc_g_z) > SPIKE_LIMIT_G ||
            fabs(kvh_raw.gx) > SPIKE_LIMIT_RAD ||
            fabs(kvh_raw.gy) > SPIKE_LIMIT_RAD ||
            fabs(kvh_raw.gz) > SPIKE_LIMIT_RAD) {
          // bad frame -> ข้าม แต่ยังนับว่าอ่านไป 1 เฟรม (กันวนไม่จบ)
          frames_read++;
          continue;
        }

        kvh_last_good = kvh_raw;
        kvh_has_new = true;
        t_after_kvh = (uint64_t)esp_timer_get_time();
        frames_read++;
      } else {
        // resync: ทิ้ง 1 byte
        Serial2.read();
      }
    }

    // backlog after (หลัง flush + read)
    int avail1 = Serial2.available();
    if (avail1 < 0) avail1 = 0;
    backlog_after = (uint16_t)(avail1 / FRAME_BYTES);

    // latency within this loop (meaningful)
    if (t_after_kvh >= t_start_us) kvh_latency_us = (uint32_t)(t_after_kvh - t_start_us);
    else kvh_latency_us = 0;

    // ----- dt -----
    float dt = (t_start_us - prev_us) * 1e-6f;
    prev_us = t_start_us;
    if (dt <= 0.0f || dt > 0.05f) dt = 1.0f / IMU_HZ;

    imu_msg_t m{};
    m.seq  = ++seq;
    m.t_us = t_start_us;
    m.dt   = dt;

    // IMU0
    m.ax0 = imu0.ax; m.ay0 = imu0.ay; m.az0 = imu0.az;
    m.gx0 = imu0.gx; m.gy0 = imu0.gy; m.gz0 = imu0.gz;
    m.mx0 = imu0.mx; m.my0 = imu0.my; m.mz0 = imu0.mz;

    // IMU1
    
    m.imu1_ok = ok1 ? 1 : 0;
    if (ok1) {
      m.ax1 = imu1.ax; m.ay1 = imu1.ay; m.az1 = imu1.az;
      m.gx1 = imu1.gx; m.gy1 = imu1.gy; m.gz1 = imu1.gz;
    } else {
      m.ax1 = m.ay1 = m.az1 = NAN;
      m.gx1 = m.gy1 = m.gz1 = NAN;
    }

    // IMU2 (KVH)
    m.imu2_ok = kvh_has_new ? 1 : 0;
    if (kvh_has_new) {
      m.ax2 = kvh_last_good.ax;  m.ay2 = kvh_last_good.ay;  m.az2 = kvh_last_good.az;
      m.gx2 = kvh_last_good.gx;  m.gy2 = kvh_last_good.gy;  m.gz2 = kvh_last_good.gz;
      m.mx2 = kvh_last_good.mx;  m.my2 = kvh_last_good.my;  m.mz2 = kvh_last_good.mz;
      m.temp2 = kvh_last_good.temp;
    } else {
      m.ax2 = m.ay2 = m.az2 = NAN;
      m.gx2 = m.gy2 = m.gz2 = NAN;
      m.mx2 = m.my2 = m.mz2 = NAN;
      m.temp2 = NAN;
    }

    // skew: (เวลาหลัง KVH - หลัง 9250)
    int64_t skew = (int64_t)t_after_kvh - (int64_t)t_after_9250;
    if (skew >  2000000) skew =  2000000;
    if (skew < -2000000) skew = -2000000;
    m.skew_us = (int32_t)skew;

    // metrics
    m.kvh_backlog_frames = backlog_after;      // ใช้ AFTER จะสะท้อนว่าตามทันไหม
    m.kvh_age_us = kvh_has_new ? (int32_t)kvh_latency_us : -1; // latency ภายในรอบนี้

    if (qImu) xQueueOverwrite(qImu, &m);

    // ---- timing report (max loop) ----
    uint32_t loop_us = (uint32_t)((uint64_t)esp_timer_get_time() - t_start_us);
    if (loop_us > max_loop_us) max_loop_us = loop_us;

    if (millis() - t_report >= 1000) {
      t_report = millis();
      ESP_LOGI("imu-timing", "loop_max=%u us | kvh_backlog=%u | kvh_lat=%d us",
               max_loop_us, (unsigned)m.kvh_backlog_frames, (int)m.kvh_age_us);
      max_loop_us = 0;
    }

    vTaskDelayUntil(&lastWake, period);
  }
}





// ===================== TASK: GPS & COMMAND =====================
static void task_gps(void*) {
  sys_cmd_t cmd;
  uint32_t seq = 0;
  
  GPSRawData raw_last{};
  bool have_raw = false;

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10); // ~100Hz 


  for (;;) {
    GPSRawData raw_in{};
    bool got_new_raw = false;

    //ดึงให้หมด (เอาตัวล่าสุด)
    while (qGpsRaw && xQueueReceive(qGpsRaw, &raw_in, 0) == pdTRUE){
      raw_last = raw_in;
      have_raw = true;
      got_new_raw = true;
    }
    while (qCmd && xQueueReceive(qCmd, &cmd, 0) == pdTRUE) {
      if (cmd == CMD_SET_ORIGIN){
        if (have_raw && raw_last.fix_valid){
          gps_feed_enu_set_origin_from_fix(&gps, &raw_last);
          ESP_LOGW(TAG_GPS, "ORIGIN set from last raw fix");
        }
        else{
          ESP_LOGW(TAG_GPS,"Cannot set origin: no valid raw fix yet");
        }

      }
      else if (cmd == CMD_CLEAR_ORIGIN) gps_feed_enu_clear_origin(&gps);
      else if (cmd == MODE_SET_AHRS) current_mode = MODE_AHRS;
      else if (cmd == MODE_SET_EKF) { current_mode = MODE_EKF; }
      else if (cmd == MODE_SET_RAW) current_mode = MODE_RAW;
      else if (cmd == MODE_SET_IMU) current_mode = MODE_IMU;

      ESP_LOGW(TAG_GPS, "Command processed: %d", (int)cmd);
    }
    
// --- 3. แปรรูปและส่งต่อข้อมูล (เมื่อมีข้อมูลดิบใหม่เข้ามา) ---
    if (got_new_raw){
      
      // อัปเดตข้อมูลเข้าไลบรารี โดยเก็บค่า return มาเป็นสถานะ Fix
      bool has_fix = gps_feed_enu_update_from_raw(&gps, &raw_last); 

      // -------------------------------------------------------------
      // สำคัญ: ต้องสร้าง Message ส่งให้ EKF "เสมอ" ไม่ว่าจะมี Fix หรือไม่
      // เพื่อให้ EKF รู้ว่าตอนนี้สถานะ GPS เป็นยังไง (ถ้าหลุด EKF จะได้ตัด GPS ออก)
      // -------------------------------------------------------------
      gps_msg_t g{}; 
      g.seq = ++seq;
      g.fix_valid = has_fix ? 1 : 0; 
      g.origin_set = gps_feed_enu_has_origin(&gps) ? 1 : 0;

      // ดึงค่าตำแหน่ง ENU (เมตร)
      // (ถ้าไม่มี Fix ฟังก์ชันในไลบรารีคุณจะจ่ายค่า 0.0f ออกมาให้อยู่แล้ว ปลอดภัยครับ)
      gps_feed_enu_get_enu(&gps, &g.E_m, &g.N_m, &g.U_m);

      // ดึงค่าความเร็ว
      float vE, vN;
      if (gps_feed_enu_get_vel_en(&gps, &vE, &vN)){
        g.vel_valid = 1;
        g.E_v = vE;
        g.N_v = vN;
        g.U_v = 0.0f; // ในไลบรารีเรือ = 0 อยู่แล้ว
      } else {
        g.vel_valid = 0;
        g.E_v = 0.0f;
        g.N_v = 0.0f;
        g.U_v = 0.0f;
      }

      // ส่งเข้าคิวให้ task_fusion เอาไปใช้งานต่อ อัปเดตทุกรอบที่มีข้อมูลดิบใหม่
      if (qGps) xQueueOverwrite(qGps, &g);
    }

    vTaskDelayUntil(&lastWake, period);
  }
}

// ===================== HELPER: HEALTH CHECK =====================
// สถานะความเชื่อถือของ KVH (แยกแกนได้ถ้าต้องการ แต่นี่รวมๆ ก่อน)
// ===================== FAULT TOLERANCE SYSTEM =====================

// ค่า Config การตรวจสอบ
const int   ERROR_PERSIST_LIMIT = 30;   // ผิดติดต่อกัน 30 cycles (~0.3 วิ) ถึงจะฟันธงว่าพัง
const float THRESH_ACC_G        = 0.5f; // Accel ต่างกันเกิน 0.5g (ถือว่าเยอะนะ แต่กัน False Alarm จาก Vibration)
const float THRESH_GYRO_RAD     = 0.1f; // Gyro ต่างกันเกิน 0.1 rad/s (~5.73 องศา/วิ)

// Struct เก็บสถานะสุขภาพของ 1 แกน
typedef struct {
    bool is_healthy;      // สถานะปัจจุบัน: ดี/พัง
    int  error_count;     // ตัวนับความผิดปกติ
    const char* name;     // ชื่อแกน (เอาไว้ Log)
} AxisHealth;

// Struct รวมสุขภาพทั้งระบบ (6 แกน)
typedef struct {
    AxisHealth ax, ay, az;
    AxisHealth gx, gy, gz;
} IMUHealthStatus;

// ตัวแปร Global หรือ Static ใน Task
static IMUHealthStatus kvh_health = {
    {true, 0, "Ax"}, {true, 0, "Ay"}, {true, 0, "Az"},
    {true, 0, "Gx"}, {true, 0, "Gy"}, {true, 0, "Gz"}
};

// ฟังก์ชัน "ฉลาดเลือก" (Smart Selector)
// return: ค่าที่ดีที่สุด (ถ้า KVH ดีส่ง KVH, ถ้าพังส่ง Virtual)
float smart_select(float kvh_val, float virt_val, AxisHealth *status, float threshold) {
    // 1. หาความต่าง
    float diff = fabs(kvh_val - virt_val);

    // 2. ตรวจสอบเงื่อนไข
    if (diff > threshold) {
        // เจอความต่าง! นับแต้มเสีย
        if (status->error_count < ERROR_PERSIST_LIMIT * 2) { 
            status->error_count++; 
        }
    } else {
        // ค่ากลับมาปกติ -> ลดแต้มเสีย (Leaky Bucket)
        if (status->error_count > 0) status->error_count--;
    }

    // 3. ตัดสินใจ (State Machine)
    if (status->is_healthy) {
        // ถ้าสถานะเดิมคือ "ดี" แต่แต้มเสียเต็ม -> เปลี่ยนเป็น "พัง"
        if (status->error_count >= ERROR_PERSIST_LIMIT) {
            status->is_healthy = false;
            // ESP_LOGE("FAIL-SAFE", "KVH Axis %s FAILED! (Diff: %.2f) -> Switch to Virtual", status->name, diff);
        }
    } else {
        // ถ้าสถานะเดิมคือ "พัง" แต่แต้มเสียลดเหลือ 0 -> เปลี่ยนเป็น "ดี" (Auto Recovery)
        if (status->error_count == 0) {
            status->is_healthy = true;
            // ESP_LOGI("FAIL-SAFE", "KVH Axis %s RECOVERED!", status->name);
        }
    }

    // 4. เลือกค่าส่งกลับ
    return status->is_healthy ? kvh_val : virt_val;
}

// ===================== TASK: FUSION =====================
static void task_fusion(void*) {
  imu_msg_t m{};
  gps_msg_t g{}; // snapshot gps ล่าสุด (peek)

  static uint32_t last_gps_seq_used = 0;

  ahrs_init(&ahrs, 6.2f, 0.02f);

  static FusionMode prev_mode = MODE_AHRS;
  const mount_offset_t* off_9250 = mount_get_config(MOUNT_IMU_9250);
  const mount_offset_t* off_6050 = mount_get_config(MOUNT_IMU_6050);
  const mount_offset_t* off_kvh = mount_get_config(MOUNT_IMU_1775);

  FusionMode mode = current_mode;
  if (mode != prev_mode) {
    if (mode == MODE_EKF) {

      ESP_LOGI(TAG_FUS, "Waiting for IMU to align Yaw with ENU...");
  
      if (xQueueReceive(qImu, &m, portMAX_DELAY) == pdTRUE) {
      float mag_yaw;
      // 1. Calc Raw Magnetic Yaw
      if (m.imu2_ok) {
          mag_yaw = atan2f(m.my2, m.mx2); // ✅ ใช้ KVH เป็นพระเอก
          ESP_LOGI(TAG_FUS, "Init Yaw using KVH Mag");
      } else {
          mag_yaw = atan2f(m.my0, m.mx0); // 🔄 ตัวสำรอง 9250
          ESP_LOGI(TAG_FUS, "Init Yaw using 9250 Mag");
      }

      // 2. Convert to ENU (East=0, North=90)
      //    Logic: Raw Mag + Declination + 90_deg_offset
      float init_yaw_enu = mag_yaw + (DECLINATION_DEG * 0.0174533f) + M_PI_2;

      // 3. Init EKF & Set Noise
      eskf15_init(&ekf);
      eskf15_set_process_noise(&ekf, 0.05f, 0.001f, 0.0001f, 0.01f); // sigma_acc , sigma_gyro , sigma_bg_rw, sigma_ba_rw 

      // 4. Force Quaternion to init_yaw_enu
      float cy = cosf(init_yaw_enu * 0.5f);
      float sy = sinf(init_yaw_enu * 0.5f);
      ekf.q[0] = cy;   
      ekf.q[1] = 0.0f; 
      ekf.q[2] = 0.0f; 
      ekf.q[3] = sy;   

      ESP_LOGW(TAG_FUS, ">>> ENU STARTED! Yaw: %.2f deg (East=0, North=90)", init_yaw_enu * 57.2957f);
    }
  }
    prev_mode = mode;
  }

  for (;;) {
    if (!qImu || xQueueReceive(qImu, &m, portMAX_DELAY) != pdTRUE) continue;
    
    bool hasGps = false;
    if (qGps && xQueuePeek(qGps, &g, 0) == pdTRUE) hasGps = true;
    // =================================================================
    //  STEP 1: เตรียมข้อมูลดิบ
    // =================================================================
    float a0_center[3]; // ค่า 9250 ที่ย้ายมา Center แล้ว
    float a1_center[3]; // ค่า 6050 ที่ย้ายมา Center เเล้ว
    float a0[3] = {m.ax0, m.ay0, m.az0};
    float g0[3] = {m.gx0, m.gy0, m.gz0}; // rad/s
    // =================================================================
    //  STEP 2: Lever Arm Correction (ย้าย Accel มาที่ Center)
    // =================================================================
    // คำนวณ 9250 -> Center
    lever_arm_acc_to_ref_b(a0, g0, off_9250, a0_center);
    float g1[3] = {0};
    float a1[3] = {0};
    if (m.imu1_ok) {
        a1[0]=m.ax1; a1[1]=m.ay1; a1[2]=m.az1;
        g1[0]=m.gx1; g1[1]=m.gy1; g1[2]=m.gz1;

        // คำนวณ 6050 -> Center
        lever_arm_acc_to_ref_b(a1, g1, off_6050, a1_center);
    } 
    // --- 1.2 Create "VIRTUAL SENSOR" (The Reference) ---
    float virt_a[3], virt_g[3];
    if (m.imu1_ok) {
        // Average 9250 + 6050
        for(int i=0; i<3; i++) {
            virt_a[i] = (a0_center[i] + a1_center[i]) * 0.5f;
            virt_g[i] = (g0[i] + g1[i]) * 0.5f;
      }
    } else {
        // Fallback to 9250 only
        for(int i=0; i<3; i++) {
            virt_a[i] = a0_center[i];
            virt_g[i] = g0[i];
      }
    }

    // --- 1.3 KVH Preparation ---
    float kvh_a_center[3] = {0};
    float kvh_g_raw[3] = {0};
    bool kvh_avail = (m.imu2_ok == 1);

    if (kvh_avail) {
        float a2[3] = {m.ax2, m.ay2, m.az2};
        kvh_g_raw[0]=m.gx2; kvh_g_raw[1]=m.gy2; kvh_g_raw[2]=m.gz2;
        // KVH Accel -> Center
        lever_arm_acc_to_ref_b(a2, kvh_g_raw, off_kvh, kvh_a_center);
    }

    // =================================================================
    //  STEP 2: SMART SELECTION (Per-Axis Health Check)
    // =================================================================
    float fused_a[3];
    float fused_g[3];

    if (kvh_avail) {
        // ตรวจสอบและเลือกทีละแกน (Acc)
        fused_a[0] = smart_select(kvh_a_center[0], virt_a[0], &kvh_health.ax, THRESH_ACC_G);
        fused_a[1] = smart_select(kvh_a_center[1], virt_a[1], &kvh_health.ay, THRESH_ACC_G);
        fused_a[2] = smart_select(kvh_a_center[2], virt_a[2], &kvh_health.az, THRESH_ACC_G);

        // ตรวจสอบและเลือกทีละแกน (Gyro)
        fused_g[0] = smart_select(kvh_g_raw[0], virt_g[0], &kvh_health.gx, THRESH_GYRO_RAD);
        fused_g[1] = smart_select(kvh_g_raw[1], virt_g[1], &kvh_health.gy, THRESH_GYRO_RAD);
        fused_g[2] = smart_select(kvh_g_raw[2], virt_g[2], &kvh_health.gz, THRESH_GYRO_RAD);
    } 
    else {
        // ถ้า KVH ดับไปเลย -> ใช้ Virtual ทั้งหมด
        for(int i=0; i<3; i++) {
            fused_a[i] = virt_a[i];
            fused_g[i] = virt_g[i];
        }
    }

    // =================================================================
    //  STEP 3: MAG SELECTION (Physically Plausible Check)
    // =================================================================
    float fused_m[3];
    bool use_kvh_mag = false;
    
    // ค่าสนามแม่เหล็กประเทศไทย ~45 uT 
    // เราให้ Range กว้างๆ หน่อย เผื่อรถมีเหล็กเยอะ (Soft iron)
    const float MAG_MIN_UT = 20.0f;  // ต่ำกว่านี้คือผิดปกติ (หรือสายขาด)
    const float MAG_MAX_UT = 80.0f;  // สูงกว่านี้คือเจอแม่เหล็กกวน
    
    if (kvh_avail) {
        float m2_norm = sqrtf(m.mx2*m.mx2 + m.my2*m.my2 + m.mz2*m.mz2);
        
        // เช็คเเค่ว่า KVH "สุขภาพดี" ตามหลักฟิสิกส์ไหม
        // (ไม่ต้องเอาไปลบกับ m0_norm เพราะเราไม่ชัวร์ว่า m0 ถูกไหม)
        if (m2_norm > MAG_MIN_UT && m2_norm < MAG_MAX_UT) {
             use_kvh_mag = true;
        }
    }
    // การเลือกใช้ค่า
    if (use_kvh_mag) {
        // พระเอก (KVH) ปกติ -> ใช้พระเอก
        fused_m[0] = m.mx2; 
        fused_m[1] = m.my2; 
        fused_m[2] = m.mz2;
    } else {
        // พระเอกป่วย -> จำใจใช้ตัวแสดงแทน (MPU9250)
        // ข้อควรระวัง: ถ้า KVH โดนกวน MPU ก็มักจะโดนด้วย แต่ก็ดีกว่าไม่มีข้อมูล
        fused_m[0] = m.mx0; 
        fused_m[1] = m.my0; 
        fused_m[2] = m.mz0;
    }
    FusionMode mode = current_mode;

    // --- Mode Change Logic (Re-Align Yaw) ---
    if (mode != prev_mode) {
      if (mode == MODE_EKF) {
        eskf15_init(&ekf);

        // คำนวณทิศปัจจุบัน (เหมือนตอน Start)
        float curr_yaw = atan2f(fused_m[1], fused_m[0]);
        curr_yaw += (DECLINATION_DEG * 0.0174533f) + M_PI_2;

        // Force Set Quaternion
        ekf.q[0] = cosf(curr_yaw * 0.5f);
        ekf.q[1] = 0.0f;
        ekf.q[2] = 0.0f;
        ekf.q[3] = sinf(curr_yaw * 0.5f);

        // Set Noise (สำคัญมาก! ห้ามลืม)
        eskf15_set_process_noise(&ekf, 0.05f, 0.001f, 0.0001f, 0.01f); // sigma_acc , sigma_gyro , sigma_bg_rw, sigma_ba_rw 
        last_gps_seq_used = 0;

        ESP_LOGI(TAG_FUS, "Re-Align ENU Yaw: %.2f", curr_yaw * 57.2957f);
      }
      prev_mode = mode;
    }
    // =================================================================
    //  STEP 4: PREPARE STATE MESSAGE (ประกาศตัวแปร s แค่ครั้งเดียวตรงนี้)
    // =================================================================
    state_msg_t s{};
    s.mode = (uint8_t)mode;

    s.kvh_age_us = m.kvh_age_us;
    s.kvh_backlog_frames = m.kvh_backlog_frames;

    // --- Fill Raw Data ---
    // IMU0 = 9250
    s.imu0_ax = m.ax0; s.imu0_ay = m.ay0; s.imu0_az = m.az0;
    s.imu0_gx = m.gx0; s.imu0_gy = m.gy0; s.imu0_gz = m.gz0;
    s.imu0_mx = m.mx0; s.imu0_my = m.my0; s.imu0_mz = m.mz0;

    // IMU1 = 6050
    s.imu1_ok = m.imu1_ok;
    s.imu1_ax = m.ax1; s.imu1_ay = m.ay1; s.imu1_az = m.az1;
    s.imu1_gx = m.gx1; s.imu1_gy = m.gy1; s.imu1_gz = m.gz1;

    // IMU2 (KVH)
    s.imu2_ok = m.imu2_ok;
    s.imu2_ax = m.ax2; s.imu2_ay = m.ay2; s.imu2_az = m.az2;
    s.imu2_gx = m.gx2; s.imu2_gy = m.gy2; s.imu2_gz = m.gz2;
    s.imu2_mx = m.mx2; s.imu2_my = m.my2; s.imu2_mz = m.mz2;

    // Lever Arm Corrected
    s.imu0_acx = a0_center[0]; s.imu0_acy = a0_center[1]; s.imu0_acz = a0_center[2];
    if (m.imu1_ok) {
        s.imu1_acx = a1_center[0]; s.imu1_acy = a1_center[1]; s.imu1_acz = a1_center[2];
    } else {
        s.imu1_acx = NAN; s.imu1_acy = NAN; s.imu1_acz = NAN;
    }
    if (m.imu2_ok) {
        s.imu2_acx = kvh_a_center[0]; s.imu2_acy = kvh_a_center[1]; s.imu2_acz = kvh_a_center[2];
    } else {
        s.imu2_acx = NAN; s.imu2_acy = NAN; s.imu2_acz = NAN;
    }

    // Fused Data
    s.ax = fused_a[0]; s.ay = fused_a[1]; s.az = fused_a[2];
    s.gx = fused_g[0]; s.gy = fused_g[1]; s.gz = fused_g[2];

    s.gps_fix    = hasGps ? g.fix_valid  : 0;
    s.gps_origin = hasGps ? g.origin_set : 0;
    
    // GPS Debug Info
    if (hasGps) {
        s.gps_E = g.E_m;  s.gps_N = g.N_m;  s.gps_U = g.U_m;
        s.gps_vE = g.E_v; s.gps_vN = g.N_v; s.gps_vU = g.U_v;
    } else {
        s.gps_E = s.gps_N = s.gps_U = 0.0f;
        s.gps_vE = s.gps_vN = s.gps_vU = 0.0f;
    }

    // =================================================================
    //  STEP 5: ALGORITHM PROCESSING
    // =================================================================
    if (mode == MODE_RAW) {
        s.roll_deg = s.pitch_deg = s.yaw_deg = 0;
        s.pos_E = s.pos_N = s.pos_U = 0;
    }
    else if (mode == MODE_AHRS) {
        ahrs_update(&ahrs, fused_g[0], fused_g[1], fused_g[2], fused_a[0], fused_a[1], fused_a[2],fused_m[0], fused_m[1], fused_m[2], m.dt);
        ahrs_get_rpy_deg(&ahrs, DECLINATION_DEG, &s.roll_deg, &s.pitch_deg, &s.yaw_deg);
    }
    else { // MODE_EKF
        // --- 1. Remap แกนจาก Board เป็น EKF Standard (X-Forward, Y-Right, Z-Up) ---
        // 1. Prediction
        float ekf_a[3] = { fused_a[0], fused_a[1],  fused_a[2] };
        float ekf_g[3] = { fused_g[0], fused_g[1],  fused_g[2] };
        eskf15_predict(&ekf, ekf_g, ekf_a, m.dt);

        // ประเมินว่าเรือ "จอดสนิท" หรือไม่ จากค่าการหมุน (Gyro) 
        float gyro_norm = sqrtf(ekf_g[0]*ekf_g[0] + ekf_g[1]*ekf_g[1] + ekf_g[2]*ekf_g[2]);
        
        // กำหนด Threshold: ถ้าหมุนน้อยกว่า ~1.1 องศา/วินาที ถือว่านิ่ง (0.02 rad/s)
        bool imu_is_still = (gyro_norm < 0.02f);


        if ( (!hasGps || !g.fix_valid) && imu_is_still) {
          float zero_vel[3] = {0.0f, 0.0f, 0.0f};
          // ใช้ sigma น้อยๆ (เช่น 0.05) เพื่อล็อคความเร็วให้เป็น 0
          eskf15_update_gps_vel(&ekf, zero_vel, 0.05f, 0.05f);
        }   
        // 2. GPS Update
        if (hasGps && g.fix_valid && g.origin_set && (g.seq != last_gps_seq_used)) {
            last_gps_seq_used = g.seq;

            

            // 1. ดึงค่า Config ของระยะติดตั้งเสาอากาศ GPS เทียบกับ Center (IMU)
            const mount_offset_t* off_gps = mount_get_config(MOUNT_GPS_MAIN);
            float Rnb[3][3];
            quat_to_R(ekf.q, Rnb); 
            float l_gps_n[3];
            lever_arm_rotate_to_nav(Rnb, off_gps, l_gps_n);

            float p_ant_pred[3];
            p_ant_pred[0] = ekf.p[0] + l_gps_n[0];
            p_ant_pred[1] = ekf.p[1] + l_gps_n[1];
            p_ant_pred[2] = ekf.p[2] + l_gps_n[2];


            // 4. คำนวณหา Velocity ที่เสาอากาศ (ถ้าต้องการความละเอียดสูง)
            float v_ant_pred[3];
            lever_arm_gps_vel_pred(ekf.v, Rnb, ekf_g, off_gps, v_ant_pred);

            float v2 = 0.0f;
            if (!isnan(g.E_v) && !isnan(g.N_v)) v2 = g.E_v*g.E_v + g.N_v*g.N_v;

            if (v2 > 0.09f) { 
                float pos_meas[3] = {g.E_m, g.N_m, g.U_m};
                float vel_meas[3] = {g.E_v, g.N_v, g.U_v};

                // ส่งตำแหน่ง GPS จริง เทียบกับ ตำแหน่งเสาอากาศที่คาดหวัง
                // (หมายเหตุ: ขึ้นอยู่กับ Library ESKF ของคุณว่าออกแบบมาให้รับ p_ant_pred หรือจัดการภายใน)
                // หาก ESKF รับแค่ตำแหน่งดิบ คุณต้องลบ Lever Arm ออกจาก Measurement ก่อนส่งเข้าฟิลเตอร์:
                float pos_corrected[3] = {
                pos_meas[0] - l_gps_n[0],
                pos_meas[1] - l_gps_n[1],
                pos_meas[2] - l_gps_n[2]
                };
                eskf15_update_gps_pos(&ekf, pos_corrected, 2.0f, 10.0f);
                eskf15_update_gps_vel(&ekf, vel_meas, 0.5f, 5.0f);
            } 
            else { // Zero Velocity Update (ZUPT)
                float zero_vel[3] = {0.0f, 0.0f, 0.0f};
                eskf15_update_gps_vel(&ekf, zero_vel, 0.01f, 5.0f);
                // Note: Position update stopped to prevent drift
            }
        }


        // 3. Heading & Height Constraint
        static uint32_t t_last_correction = 0;
        if (millis() - t_last_correction >= 10) {  // 20 ms 50 Hz หรือ 10 ms 100 Hz
            t_last_correction = millis();

            float mag_yaw = atan2f(fused_m[1], fused_m[0]); 
            mag_yaw += (DECLINATION_DEG * 0.0174533f) + M_PI_2;
            
            // *** ปรับ Offset ตรงนี้ตามการติดตั้งจริง *** ให้หัวเรือไปอยู่ที่เเกน y โดยทำการ +90 องศา
            // *** ปรับ Offset ตรงนี้ตามการติดตั้งจริง *** ให้หัวเรือไปอยู่ที่เเกน y โดยทำการ +90 องศา
            /*
            if(m.imu2_ok){
              float yaw_offset = M_PI; 
              mag_yaw += yaw_offset;
            }
            */
            if (mag_yaw > M_PI)  mag_yaw -= 2.0f*M_PI;
            if (mag_yaw < -M_PI) mag_yaw += 2.0f*M_PI;

            eskf15_update_heading(&ekf, mag_yaw, 0.25f);  // ปรับตรงนี้ถ้าช้า 
            eskf15_update_height_constraint(&ekf, 0.0f, 0.2f);
        }

        // 4. Output State
        float r,p,y;
        quat_to_euler(ekf.q, &r, &p, &y);
        s.roll_deg  = r * 57.2957f ;
        s.pitch_deg = p * 57.2957f ;
        s.yaw_deg   = y * 57.2957f;
        if (s.yaw_deg < 0) s.yaw_deg += 360.0f;

        s.pos_E = ekf.p[0]; s.pos_N = ekf.p[1]; s.pos_U = ekf.p[2];
        s.vel_E = ekf.v[0]; s.vel_N = ekf.v[1]; s.vel_U = ekf.v[2];
        s.bgx = ekf.bg[0];  s.bgy = ekf.bg[1];  s.bgz = ekf.bg[2];
        s.bax = ekf.ba[0];  s.bay = ekf.ba[1];  s.baz = ekf.ba[2];
    }
    
    // Debug info
    s.imu_skew_us = m.skew_us;

    // =================================================================
    //  STEP 6: SOURCE FLAGS (ใช้ตัวแปร s ตัวเดิม!)
    // =================================================================
    s.source_flags = 0;

    // ถ้า KVH ต่ออยู่ (kvh_avail) และ สุขภาพดี (is_healthy) -> ถือว่าใช้ KVH (Bit = 1)
    // ถ้าไม่ -> ถือว่าใช้ Virtual (Bit = 0)

    if (kvh_avail) {
        if (kvh_health.ax.is_healthy) s.source_flags |= (1 << 0);
        if (kvh_health.ay.is_healthy) s.source_flags |= (1 << 1);
        if (kvh_health.az.is_healthy) s.source_flags |= (1 << 2);
        
        if (kvh_health.gx.is_healthy) s.source_flags |= (1 << 3);
        if (kvh_health.gy.is_healthy) s.source_flags |= (1 << 4);
        if (kvh_health.gz.is_healthy) s.source_flags |= (1 << 5);
        
        if (use_kvh_mag)              s.source_flags |= (1 << 6);
    }
    // ถ้า kvh_avail = false (สายหลุด) ค่าจะเป็น 0 ทั้งหมด = ใช้ Virtual ล้วน

    if (qState) xQueueOverwrite(qState, &s);
  }
}

void print_source_status(uint8_t flags) {
    char ax = (flags & (1<<0)) ? 'K' : 'V';
    char ay = (flags & (1<<1)) ? 'K' : 'V';
    char az = (flags & (1<<2)) ? 'K' : 'V';
    
    char gx = (flags & (1<<3)) ? 'K' : 'V';
    char gy = (flags & (1<<4)) ? 'K' : 'V';
    char gz = (flags & (1<<5)) ? 'K' : 'V';
    
    char mg = (flags & (1<<6)) ? 'K' : '9'; // 9 = 9250

    // สีเขียว = KVH, สีแดง = Virtual/Backup (ใช้ ANSI Color Code)
    // ถ้าไม่อยากได้สี ให้ลบ \033[...m ออกนะครับ
    ESP_LOGI(TAG_LOG, "USED: Acc[%c %c %c] Gyro[%c %c %c] Mag[%c]", 
             ax, ay, az, gx, gy, gz, mg);
}


// ===================== TASK: LOGGER =====================
static void task_logger(void*) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / LOG_HZ); // 10Hz

  state_msg_t s{};

  for (;;) {
    if (qState && xQueuePeek(qState, &s, 0) == pdTRUE) {
      
      print_source_status(s.source_flags);
      static uint32_t t_last_kvh = 0;
      if (millis() - t_last_kvh >= 1000) {
        t_last_kvh = millis();
        ESP_LOGI(TAG_LOG, "KVH | backlog:%u | age:%d us | skew:%d us",
                s.kvh_backlog_frames, s.kvh_age_us, s.imu_skew_us);
      }
      if (s.mode == MODE_RAW) {
        // โหมดดู Sensor ดิบ
        ESP_LOGI(TAG_LOG, "RAW | Ax:%.2f Ay:%.2f Az:%.2f | Gx:%.2f Gy:%.2f Gz:%.2f", 
                 s.ax, s.ay, s.az, s.gx, s.gy, s.gz);
      } 
      else if (s.mode == MODE_AHRS) {
        // โหมดดูมุม (Compass)
        ESP_LOGI(TAG_LOG, "AHRS | RPY: %5.1f, %5.1f, %5.1f | Fix:%d Org:%d", 
                 s.roll_deg, s.pitch_deg, s.yaw_deg, s.gps_fix, s.gps_origin);
      }
      else if (s.mode == MODE_IMU){
        // --- IMU Compare Mode (3 Sensors) ---
        vTaskDelay(pdMS_TO_TICKS(200));  // ✅ yield ให้ task อื่น
        ESP_LOGI(TAG_IMU, "=== IMU COMPARISON (Raw & Corrected) ===");
        
        // 1. MPU-9250
        float a0n = sqrtf(s.imu0_ax*s.imu0_ax + s.imu0_ay*s.imu0_ay + s.imu0_az*s.imu0_az);
        ESP_LOGI(TAG_IMU, "[9250] RAW: %5.2f %5.2f %5.2f (|a|=%.2f) | Gyro: %6.3f %6.3f %6.3f",
                 s.imu0_ax, s.imu0_ay, s.imu0_az, a0n,
                 s.imu0_gx, s.imu0_gy, s.imu0_gz);

        // 2. MPU-6050
        if (s.imu1_ok) {
            float a1n = sqrtf(s.imu1_ax*s.imu1_ax + s.imu1_ay*s.imu1_ay + s.imu1_az*s.imu1_az);
            ESP_LOGI(TAG_IMU, "[6050] RAW: %5.2f %5.2f %5.2f (|a|=%.2f) | Gyro: %6.3f %6.3f %6.3f",
                     s.imu1_ax, s.imu1_ay, s.imu1_az, a1n,
                     s.imu1_gx, s.imu1_gy, s.imu1_gz);
        } else {
            ESP_LOGW(TAG_IMU, "[6050] Disconnected");
        }

        // 3. KVH-1775
        if (s.imu2_ok) {
            float a2n = sqrtf(s.imu2_ax*s.imu2_ax + s.imu2_ay*s.imu2_ay + s.imu2_az*s.imu2_az);
            ESP_LOGI(TAG_IMU, "[KVH ] RAW: %5.2f %5.2f %5.2f (|a|=%.2f) | Gyro: %6.3f %6.3f %6.3f",
                     s.imu2_ax, s.imu2_ay, s.imu2_az, a2n,
                     s.imu2_gx, s.imu2_gy, s.imu2_gz);
        } else {
            ESP_LOGW(TAG_IMU, "[KVH ] Waiting Data...");
        }

        // --- Compare Corrected (Center) Acceleration ---
        // ส่วนนี้สำคัญมาก: ดูว่าเมื่อย้ายทุกตัวมาที่ Center แล้ว ค่าตรงกันไหม
        ESP_LOGI(TAG_IMU, "--- Center Accel (Lever-Arm Corrected) ---");
        ESP_LOGI(TAG_IMU, "9250: %5.2f %5.2f %5.2f", s.imu0_acx, s.imu0_acy, s.imu0_acz);
        
        if (s.imu1_ok) ESP_LOGI(TAG_IMU, "6050: %5.2f %5.2f %5.2f", s.imu1_acx, s.imu1_acy, s.imu1_acz);
        if (s.imu2_ok) ESP_LOGI(TAG_IMU, "KVH : %5.2f %5.2f %5.2f", s.imu2_acx, s.imu2_acy, s.imu2_acz);

        ESP_LOGI(TAG_IMU, "--- Magnetometer Compare ---");
        
        // 1. Mag 9250
        float m0n = sqrtf(s.imu0_mx*s.imu0_mx + s.imu0_my*s.imu0_my + s.imu0_mz*s.imu0_mz);
        ESP_LOGI(TAG_IMU, "[9250] Mag: %6.2f %6.2f %6.2f (|m|=%.2f)", 
                 s.imu0_mx, s.imu0_my, s.imu0_mz, m0n);

        // 2. Mag KVH
        if (s.imu2_ok) {
            float m2n = sqrtf(s.imu2_mx*s.imu2_mx + s.imu2_my*s.imu2_my + s.imu2_mz*s.imu2_mz);
            ESP_LOGI(TAG_IMU, "[KVH ] Mag: %6.2f %6.2f %6.2f (|m|=%.2f)", 
                     s.imu2_mx, s.imu2_my, s.imu2_mz, m2n);
        } else {
            ESP_LOGI(TAG_IMU, "[KVH ] Mag: No Data");
        }
        
        ESP_LOGI(TAG_IMU, "------------------------------------------");
      } 
      else { 
        // MODE_EKF : แสดงผลเทียบกันชัดๆ
        // Fix:0/1 = มีสัญญาณไหม, Org:0/1 = Set Origin หรือยัง
        // P_EKF vs P_GPS = เทียบตำแหน่ง
        // V_EKF vs V_GPS = เทียบความเร็ว (สำคัญมากสำหรับดูการ Drift)
        
        ESP_LOGI(TAG_LOG, 
          "EKF | Fix:%d Org:%d | RPY:%4.0f %4.0f %4.0f | Pos(E,N): %.1f, %.1f (GPS: %.1f, %.1f) | Vel(E,N): %.2f, %.2f (GPS: %.2f, %.2f)",
          s.gps_fix, s.gps_origin,
          s.roll_deg, s.pitch_deg, s.yaw_deg,
          s.pos_E, s.pos_N,       // EKF Pos
          s.gps_E, s.gps_N,       // GPS Pos
          s.vel_E, s.vel_N,       // EKF Vel
          s.gps_vE, s.gps_vN      // GPS Vel (ต้องไม่เป็น NaN และต้องเป็น 0.00 เวลาจอด)
        );
      }
    } 
    
    vTaskDelayUntil(&lastWake, period);
  }
}

static const int MIN_SATS = 6;
static const float MAX_HDOP = 2.5f;
static const int AUTO_ORIGIN_GOOD_COUNT = 20; //อัปเดตทุกๆ 100 ms 10Hz ปรับได้

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  imu9250_init();
  imu6050_init();
  kvh1775_init(&KVH_SERIAL, KVH_RX_PIN, KVH_TX_PIN);
  
  axis_map3_t map9250 = { 0, 1, 2, -1, -1, +1 };
  imu9250_set_axis_map(map9250);

  
  axis_map3_t map6050 = { 0, 1, 2, -1, -1, +1 };
  imu6050_set_axis_map(map6050);

  axis_map3_t mapKVH = { 0, 1, 2 , 1, 1, +1 };
  kvh1775_set_axis_map(mapKVH);

  imu9250_set_accel_calibration(ACC0_BX, ACC0_BY, ACC0_BZ, ACC0_SX, ACC0_SY, ACC0_SZ);
  imu6050_set_accel_calibration(ACC1_BX, ACC1_BY, ACC1_BZ, ACC1_SX, ACC1_SY, ACC1_SZ);
  kvh1775_set_bias(GYRO_BX, GYRO_BY, GYRO_BZ, ACC2_BX, ACC2_BY, ACC2_BZ);

  //gps_enu_init(&gps);
  //gps_enu_begin(&gps, GPS_UART, GPS_BAUD, GPS_RX, GPS_TX);

  gps_feed_enu_init(&gps);
  gps_feed_enu_set_quality_gate(&gps, MIN_SATS, MAX_HDOP);
  gps_feed_enu_set_auto_origin(&gps, true, AUTO_ORIGIN_GOOD_COUNT);



  qImu   = xQueueCreate(1, sizeof(imu_msg_t));
  qGps   = xQueueCreate(1, sizeof(gps_msg_t));
  qCmd   = xQueueCreate(8, sizeof(sys_cmd_t));
  qState = xQueueCreate(1, sizeof(state_msg_t));
  qGpsRaw = xQueueCreate(8, sizeof(GPSRawData)); // รับจากข้างนอกที่ผ่านส่งมา

  xTaskCreatePinnedToCore(task_imu,    "IMU",  6144,  NULL, 6, NULL, 1); // cpre1
  xTaskCreatePinnedToCore(task_fusion, "FUS",  16384, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(task_gps,    "GPS",  4096,  NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(task_logger, "LOG",  8192,  NULL, 2, NULL, 1);

  Serial.println("SYSTEM READY: a=AHRS, k=EKF, r=RAW, i=IMU_TEST,o=Origin, c=ClearOrigin");
}

void loop() {
  if (Serial.available()) {
    char c = (char)Serial.read();
    sys_cmd_t cmd = CMD_NONE;

    if      (c == 'a') cmd = MODE_SET_AHRS;
    else if (c == 'k') cmd = MODE_SET_EKF;
    else if (c == 'r') cmd = MODE_SET_RAW;
    else if (c == 'o') cmd = CMD_SET_ORIGIN;
    else if (c == 'c') cmd = CMD_CLEAR_ORIGIN;
    else if (c == 'i') cmd = MODE_SET_IMU;     // <-- NEW


    if (cmd != CMD_NONE && qCmd) xQueueSend(qCmd, &cmd, 0);
  }
  delay(20);
}
