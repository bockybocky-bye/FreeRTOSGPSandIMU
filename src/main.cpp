#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "imu6050.h"   // <-- เพิ่ม
#include "imu9250.h"
#include "GPS_ENU.h"
#include "ahrs.h"
#include "eskf15.h"
#include "Quaternion.h"
#include "mounts.h"
#include "lever_arm.h"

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

  // timing
  float dt;          // dt ของ loop นี้ (สำหรับ EKF/AHRS ถ้าจะใช้)
  int32_t skew_us;   // t(หลังอ่าน 9250) - t(หลังอ่าน 6050) หรือจะให้เป็น 6050-9250 ก็ได้
} imu_msg_t;

typedef struct {
  uint32_t seq;
  uint8_t fix_valid, origin_set;
  float E_m, N_m, U_m;
  float E_v, N_v, U_v;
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
  float imu1_ax, imu1_ay, imu1_az, imu1_gx, imu1_gy, imu1_gz;
  uint8_t imu1_ok;

  // +++ [เพิ่มตรงนี้] ตัวแปรสำหรับเก็บค่าที่แก้ Lever Arm แล้ว +++
  float imu0_acx, imu0_acy, imu0_acz; // Corrected 9250
  float imu1_acx, imu1_acy, imu1_acz; // Corrected 6050

  // raw from IMU0 for existing logs
  float ax, ay, az, gx, gy, gz;

  float bgx, bgy, bgz;
  float bax, bay, baz;

  int32_t imu_skew_us;   // NEW: t9250 - t6050 (microseconds)

  uint8_t gps_fix;
  uint8_t gps_origin;
} state_msg_t;

// ===================== GLOBALS =====================
static QueueHandle_t qImu   = nullptr;
static QueueHandle_t qGps   = nullptr;
static QueueHandle_t qCmd   = nullptr;
static QueueHandle_t qState = nullptr;

static gps_enu_ctx_t gps;
static AHRSState ahrs;
static eskf15_t ekf;

static volatile FusionMode current_mode = MODE_AHRS;

static const float DECLINATION_DEG = -0.6509f;

// ACC calib (IMU0)
static const float ACC0_BX = 0.631598f, ACC0_BY = 0.328748f, ACC0_BZ = -1.523107f;
static const float ACC0_SX = 1.002661f, ACC0_SY = 1.003251f, ACC0_SZ = 0.987523f;

// ACC calib (IMU1)
static const float ACC1_BX = -0.081551f, ACC1_BY = -0.059086f, ACC1_BZ = 0.014973f;
static const float ACC1_SX = 1.002152f, ACC1_SY = 1.002208f, ACC1_SZ = 0.986796f;


// ===================== TASK: IMU0 and IMU1 =====================
static void task_imu(void*) {
  Imu9250Data imu0;
  Imu6050Data imu1;

  uint32_t seq = 0;
  uint64_t prev_us = (uint64_t)esp_timer_get_time();

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / IMU_HZ);

  for (;;) {
    // จุดเริ่ม “ชุดเดียวกัน”
    uint64_t t0_us = (uint64_t)esp_timer_get_time();

    // อ่าน 9250 ก่อน (มี mag)
    imu9250_read(imu0);
    uint64_t t_after_9250 = (uint64_t)esp_timer_get_time();

    // อ่าน 6050 ต่อทันที
    bool ok1 = imu6050_read(imu1);
    uint64_t t_after_6050 = (uint64_t)esp_timer_get_time();

    // dt อิงจากจุดเริ่มรอบต่อรอบ (เลือกใช้ t0_us หรือ t_after_6050 ก็ได้)
    float dt = (t_after_6050 - prev_us) * 1e-6f;
    prev_us = t0_us;
    if (dt <= 0.0f || dt > 0.1f) dt = 1.0f / IMU_HZ;

    imu_msg_t m{};
    m.seq  = ++seq;
    m.t_us = t0_us;
    m.dt   = dt;

    // IMU0 = 9250
    m.ax0 = imu0.ax; m.ay0 = imu0.ay; m.az0 = imu0.az;
    m.gx0 = imu0.gx; m.gy0 = imu0.gy; m.gz0 = imu0.gz;
    m.mx0 = imu0.mx; m.my0 = imu0.my; m.mz0 = imu0.mz;

    // IMU1 = 6050
    m.imu1_ok = ok1 ? 1 : 0;
    if (ok1) {
      m.ax1 = imu1.ax; m.ay1 = imu1.ay; m.az1 = imu1.az;
      m.gx1 = imu1.gx; m.gy1 = imu1.gy; m.gz1 = imu1.gz;
    } else {
      m.ax1 = m.ay1 = m.az1 = NAN;
      m.gx1 = m.gy1 = m.gz1 = NAN;
    }

    // skew: เวลาห่างระหว่างจบอ่าน 9250 กับจบอ่าน 6050 (บอกค่าใช้เวลาที่เพิ่มเข้ามา)
    int64_t skew = (int64_t)t_after_6050 - (int64_t)t_after_9250;
    if (skew >  2000000) skew =  2000000;
    if (skew < -2000000) skew = -2000000;
    m.skew_us = (int32_t)skew;

    if (qImu) xQueueOverwrite(qImu, &m);

    vTaskDelayUntil(&lastWake, period);
  }
}

// ===================== TASK: GPS & COMMAND =====================
static void task_gps(void*) {
  sys_cmd_t cmd;
  uint32_t seq = 0;
  

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(10); // ~100Hz parse

  for (;;) {
    while (qCmd && xQueueReceive(qCmd, &cmd, 0) == pdTRUE) {
      if (cmd == CMD_SET_ORIGIN) gps_enu_set_origin_from_last_fix(&gps);
      else if (cmd == CMD_CLEAR_ORIGIN) gps_enu_clear_origin(&gps);
      else if (cmd == MODE_SET_AHRS) current_mode = MODE_AHRS;
      else if (cmd == MODE_SET_EKF) { current_mode = MODE_EKF; }
      else if (cmd == MODE_SET_RAW) current_mode = MODE_RAW;
      else if (cmd == MODE_SET_IMU) current_mode = MODE_IMU;

      ESP_LOGW(TAG_GPS, "Command processed: %d", (int)cmd);
    }

    if (gps_enu_update(&gps)) {
      gps_msg_t g{};
      g.seq = ++seq;
      g.fix_valid  = gps.fix_valid ? 1 : 0;
      g.origin_set = gps.origin_set ? 1 : 0;
      g.E_m = gps.E_m; g.N_m = gps.N_m; g.U_m = gps.U_m;
      
      // ---- NEW: velocity ----
      g.E_v = gps.vel_E_mps;
      g.N_v = gps.vel_N_mps;
      g.U_v = gps.vel_U_mps;          // ยังไม่มี vU จาก SOG/COG ก็ใส่ 0 ไปก่อน

      if (qGps) xQueueOverwrite(qGps, &g);
    }

    vTaskDelayUntil(&lastWake, period);
  }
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

  FusionMode mode = current_mode;
  if (mode != prev_mode) {
    if (mode == MODE_EKF) {

      ESP_LOGI(TAG_FUS, "Waiting for IMU to align Yaw with ENU...");
  
      if (xQueueReceive(qImu, &m, portMAX_DELAY) == pdTRUE) {
      
      // 1. Calc Raw Magnetic Yaw
      float mag_yaw = atan2f(m.my0, m.mx0);

      // 2. Convert to ENU (East=0, North=90)
      //    Logic: Raw Mag + Declination + 90_deg_offset
      float init_yaw_enu = mag_yaw + (DECLINATION_DEG * 0.0174533f) + M_PI_2;

      // 3. Init EKF & Set Noise
      eskf15_init(&ekf);
      eskf15_set_process_noise(&ekf, 0.2f, 0.02f, 0.001f, 0.001f);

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
    float a0[3] = {m.ax0, m.ay0, m.az0};
    float g0[3] = {m.gx0, m.gy0, m.gz0}; // rad/s
    // =================================================================
    //  STEP 2: Lever Arm Correction (ย้าย Accel มาที่ Center)
    // =================================================================
    float a0_center[3]; // ค่า 9250 ที่ย้ายมา Center แล้ว
    float a1_center[3]; // ค่า 6050 ที่ย้ายมา Center เเล้ว
    // คำนวณ 9250 -> Center
    lever_arm_acc_to_ref_b(a0, g0, off_9250, a0_center);

    float fused_a[3];
    float fused_g[3];

    // =================================================================
    //  STEP 3: Sensor Fusion (รวม 9250 + 6050)
    // =================================================================
    if (m.imu1_ok) {
        float a1[3] = {m.ax1, m.ay1, m.az1};
        float g1[3] = {m.gx1, m.gy1, m.gz1};

        // คำนวณ 6050 -> Center
        lever_arm_acc_to_ref_b(a1, g1, off_6050, a1_center);

        // จับบวกกันหาร 2 (Weighted Average: 50/50)
        for(int i=0; i<3; i++) {
            fused_a[i] = (a0_center[i] + a1_center[i]) * 0.5f;
            fused_g[i] = (g0[i] + g1[i]) * 0.5f;
        }
    } else {
        // ถ้า 6050 พัง หรืออ่านไม่ได้ ให้ใช้ 9250 ตัวเดียว (Fail-safe)
        for(int i=0; i<3; i++) {
            fused_a[i] = a0_center[i];
            fused_g[i] = g0[i];

            a1_center[i] = 0.0f;
        }
    }

    FusionMode mode = current_mode;

    // --- Mode Change Logic (Re-Align Yaw) ---
    if (mode != prev_mode) {
      if (mode == MODE_EKF) {
        eskf15_init(&ekf);

        // คำนวณทิศปัจจุบัน (เหมือนตอน Start)
        float curr_yaw = atan2f(m.my0, m.mx0);
        curr_yaw += (DECLINATION_DEG * 0.0174533f) + M_PI_2;

        // Force Set Quaternion
        ekf.q[0] = cosf(curr_yaw * 0.5f);
        ekf.q[1] = 0.0f;
        ekf.q[2] = 0.0f;
        ekf.q[3] = sinf(curr_yaw * 0.5f);

        // Set Noise (สำคัญมาก! ห้ามลืม)
        eskf15_set_process_noise(&ekf, 0.2f, 0.02f, 0.001f, 0.001f);
        last_gps_seq_used = 0;

        ESP_LOGI(TAG_FUS, "Re-Align ENU Yaw: %.2f", curr_yaw * 57.2957f);
      }
      prev_mode = mode;
    }



    state_msg_t s{};
    s.mode = (uint8_t)mode;


    // IMU0 = 9250
    s.imu0_ax = m.ax0; s.imu0_ay = m.ay0; s.imu0_az = m.az0;
    s.imu0_gx = m.gx0; s.imu0_gy = m.gy0; s.imu0_gz = m.gz0;

    // IMU1 = 6050
    s.imu1_ok = m.imu1_ok;
    s.imu1_ax = m.ax1; s.imu1_ay = m.ay1; s.imu1_az = m.az1;
    s.imu1_gx = m.gx1; s.imu1_gy = m.gy1; s.imu1_gz = m.gz1;

    // +++ [เพิ่มตรงนี้] ส่งค่า Lever Arm Corrected ออกไป +++
    s.imu0_acx = a0_center[0]; 
    s.imu0_acy = a0_center[1]; 
    s.imu0_acz = a0_center[2];

    if (m.imu1_ok) {
        s.imu1_acx = a1_center[0]; 
        s.imu1_acy = a1_center[1]; 
        s.imu1_acz = a1_center[2];
    } else {
        s.imu1_acx = NAN; s.imu1_acy = NAN; s.imu1_acz = NAN;
    }

    // *** ค่าที่นำไปใช้จริง คือค่า Fused ***
    s.ax = fused_a[0]; s.ay = fused_a[1]; s.az = fused_a[2];
    s.gx = fused_g[0]; s.gy = fused_g[1]; s.gz = fused_g[2];

    s.gps_fix    = hasGps ? g.fix_valid  : 0;
    s.gps_origin = hasGps ? g.origin_set : 0;

    if (mode == MODE_RAW) {
      s.roll_deg = s.pitch_deg = s.yaw_deg = 0;
      s.pos_E = s.pos_N = s.pos_U = 0;
    }
    else if (mode == MODE_AHRS) {
      ahrs_update(&ahrs, m.gx0, m.gy0, m.gz0, m.ax0, m.ay0, m.az0, m.mx0, m.my0, m.mz0, m.dt);
      ahrs_get_rpy_deg(&ahrs, DECLINATION_DEG, &s.roll_deg, &s.pitch_deg, &s.yaw_deg);
      s.pos_E = s.pos_N = s.pos_U = 0;
    }
    else { // MODE_EKF
      // ---------------------------------------------------------
      // 1. Prediction (ทำทุกรอบ! ห้ามหยุด เพื่อความลื่นไหล)
      // ---------------------------------------------------------
      float gin[3] = {m.gx0, m.gy0, m.gz0};
      float ain[3] = {m.ax0, m.ay0, m.az0};
      eskf15_predict(&ekf, fused_g, fused_a, m.dt);
      // ---------------------------------------------------------
      // 2. GPS Update (ทำเฉพาะเมื่อมี "ข้อมูลใหม่")
      // ---------------------------------------------------------
      // (เช่น GPS มา 5Hz = 200ms)

      if (hasGps && g.fix_valid && g.origin_set && (g.seq != last_gps_seq_used)) {
        last_gps_seq_used = g.seq;

        // คำนวณความเร็วรวมจาก GPS
        float v2 = 0.0f;
        if (!isnan(g.E_v) && !isnan(g.N_v)) {
            v2 = g.E_v*g.E_v + g.N_v*g.N_v;
        }

        // ใช้ค่า 0.09f (คือความเร็ว 0.3 m/s)
        // รับรองว่าแค่ "เริ่มก้าวเดิน" EKF ก็จะทำงานทันที ไม่หน่วงครับ
        if (v2 > 0.09f) { 
            float pos[3] = {g.E_m, g.N_m, g.U_m};
            float vel[3] = {g.E_v, g.N_v, g.U_v};
            
            // เชื่อ GPS Position ปกติ (Sigma 2.0 เมตร)
            eskf15_update_gps_pos(&ekf, pos, 2.0f, 10.0f);
            
            // เชื่อ GPS Velocity ปกติ
            eskf15_update_gps_vel(&ekf, vel, 0.5f, 5.0f);
        } 
        // --- ถ้าช้ากว่า 0.3 m/s ถือว่า "จอดนิ่ง" (Zero Velocity) ---
        else {
            ekf.v[0] = 0.0f; // Velocity East
            ekf.v[1] = 0.0f; // Velocity North
            ekf.v[2] = 0.0f; // Velocity Up

            float zero_vel[3] = {0.0f, 0.0f, 0.0f};
            
            // 1. บังคับความเร็วเป็น 0 แบบโหดๆ (Sigma 0.05 คือเชื่อมากกก)
            eskf15_update_gps_vel(&ekf, zero_vel, 0.05f, 5.0f);

            // 2. ***จุดสำคัญ***: หยุด Update Position (หรือเชื่อน้อยมากๆ)
            // เพื่อป้องกันอาการ "ไหล" (Drift) ขณะจอด
            // วิธีทำ: ไม่เรียก update_gps_pos เลย หรือเรียกด้วย Sigma สูงๆ
            
            // ทางเลือก A: ไม่เรียกเลย (Pos จะนิ่งสนิท 100% เท่าเดิมเป๊ะ) <- แนะนำวิธีนี้
            // (Comment บรรทัด update_gps_pos ทิ้งไปเลยใน block นี้)
            
            // ทางเลือก B: เรียกแต่เชื่อน้อยมาก (Sigma 20.0 เมตร) เผื่อ GPS ย้ายที่จริงนานๆ
             float pos[3] = {g.E_m, g.N_m, g.U_m};
             eskf15_update_gps_pos(&ekf, pos, 20.0f, 10.0f); 
        }
      }

      // ---------------------------------------------------------
      // 3. Heading & Height Constraint (ทำเป็นจังหวะ เช่น 10Hz)
      // ---------------------------------------------------------
      static uint32_t t_last_correction = 0;
      if (millis() - t_last_correction >= 100) { // 100ms = 10Hz
        t_last_correction = millis();

        // --- 3.1 Heading ---
        float mag_yaw = atan2f(m.my0, m.mx0); 

        mag_yaw = mag_yaw;

        // (Optional: Tilt Compensation ถ้าอนาคตอยากแม่นขึ้น ให้แทรกตรงนี้)
        mag_yaw += (DECLINATION_DEG * 0.0174533f);
        // 3. ใส่ Offset (สมมติ: หันเหนือแล้วอ่านได้ 0 เราอยากได้ 90 ก็บวก 90)
        // ** คุณต้องทดลองค่าตรงนี้เอง หน้างาน **
        float yaw_offset = M_PI_2; 
        mag_yaw = mag_yaw + yaw_offset;

        // Wrap angle
        if (mag_yaw > M_PI)  mag_yaw -= 2*M_PI;
        if (mag_yaw < -M_PI) mag_yaw += 2*M_PI;

        // สั่งแก้ Yaw: สังเกตว่าผมแยก loop ออกมา ไม่ทำถี่เกินไป
        eskf15_update_heading(&ekf, mag_yaw, 0.5f); // เพิ่ม sigma เป็น 0.5 เผื่อเรือโคลง

        // --- 3.2 Height ---
        // ล็อกความสูงไว้ที่ 0 เสมอ (สำหรับเรือ)
        eskf15_update_height_constraint(&ekf, 0.0f, 0.2f);
      }
      // ---------------------------------------------------------
      // 4. Output State
      // ---------------------------------------------------------
      float r,p,y;
      quat_to_euler(ekf.q, &r, &p, &y);
      s.roll_deg  = r * 57.2957f;
      s.pitch_deg = -p * 57.2957f;
      s.yaw_deg   = y * 57.2957f;
      if (s.yaw_deg < 0) s.yaw_deg += 360.0f;

      s.pos_E = ekf.p[0];
      s.pos_N = ekf.p[1];
      s.pos_U = ekf.p[2];

      s.vel_E = ekf.v[0];
      s.vel_N = ekf.v[1];
      s.vel_U = ekf.v[2];

      s.imu_skew_us = m.skew_us;


      // --- [NEW] ฝากค่า GPS ไปโชว์ด้วย ---
      if (hasGps) {
          s.gps_E = g.E_m;  s.gps_N = g.N_m;  s.gps_U = g.U_m;
          s.gps_vE = g.E_v; s.gps_vN = g.N_v; s.gps_vU = g.U_v;
      } else {
          s.gps_E = s.gps_N = s.gps_U = 0.0f;
          s.gps_vE = s.gps_vN = s.gps_vU = 0.0f;
      }

      s.bgx = ekf.bg[0]; s.bgy = ekf.bg[1]; s.bgz = ekf.bg[2];
      s.bax = ekf.ba[0]; s.bay = ekf.ba[1]; s.baz = ekf.ba[2];
    }

    if (qState) xQueueOverwrite(qState, &s);
  }
}

// ===================== TASK: LOGGER =====================
static void task_logger(void*) {
  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / LOG_HZ); // 10Hz

  state_msg_t s{};

  for (;;) {
    if (qState && xQueuePeek(qState, &s, 0) == pdTRUE) {
      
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
        // --- IMU compare mode ---
        if (s.imu1_ok && !isnan(s.imu1_ax)) {
          float a0n = sqrtf(s.imu0_ax*s.imu0_ax + s.imu0_ay*s.imu0_ay + s.imu0_az*s.imu0_az);
          float a1n = sqrtf(s.imu1_ax*s.imu1_ax + s.imu1_ay*s.imu1_ay + s.imu1_az*s.imu1_az);
          float dot = s.imu0_ax*s.imu1_ax + s.imu0_ay*s.imu1_ay + s.imu0_az*s.imu1_az;
          float cosang = dot / (a0n*a1n + 1e-6f);

          ESP_LOGI(TAG_IMU,
            "A0(9250)=%.2f %.2f %.2f |a0|=%.2f  ||  A1(6050)=%.2f %.2f %.2f |a1|=%.2f  cos=%.3f",
            s.imu0_ax, s.imu0_ay, s.imu0_az, a0n,
            s.imu1_ax, s.imu1_ay, s.imu1_az, a1n,
            cosang
          );

          ESP_LOGI(TAG_IMU,
            "G0(9250)=%.3f %.3f %.3f  ||  G1(6050)=%.3f %.3f %.3f",
            s.imu0_gx, s.imu0_gy, s.imu0_gz,
            s.imu1_gx, s.imu1_gy, s.imu1_gz
          );
          ESP_LOGI(TAG_IMU, "skew_us = %d (%.2f ms)",
          (int)s.imu_skew_us, (double)s.imu_skew_us/1000.0);

          // ---- 3. Lever-arm Corrected Compare (Center) ----
          // สำคัญ! ดูว่าค่าที่แก้ระยะแล้ว มันตรงกันมากขึ้นไหม
          if (s.imu1_ok && !isnan(s.imu0_acx) && !isnan(s.imu1_acx)) {
            float c0n = sqrtf(s.imu0_acx*s.imu0_acx + s.imu0_acy*s.imu0_acy + s.imu0_acz*s.imu0_acz);
            float c1n = sqrtf(s.imu1_acx*s.imu1_acx + s.imu1_acy*s.imu1_acy + s.imu1_acz*s.imu1_acz);
            float dotc = s.imu0_acx*s.imu1_acx + s.imu0_acy*s.imu1_acy + s.imu0_acz*s.imu1_acz;
            float cosc = dotc / (c0n*c1n + 1e-6f);

            ESP_LOGI(TAG_IMU,
              "A_CTR | IMU0:%.2f %.2f %.2f |%.2f|  ||  IMU1:%.2f %.2f %.2f |%.2f|  cos=%.3f",
              s.imu0_acx, s.imu0_acy, s.imu0_acz, c0n,
              s.imu1_acx, s.imu1_acy, s.imu1_acz, c1n,
              cosc
            );
          } else {
             ESP_LOGW(TAG_IMU, "A_CTR | Waiting for IMU1 or valid data...");
          }

          // โชว์ GPS state สั้น ๆ เผื่อดูว่ามีผลรบกวนไหม
          ESP_LOGI(TAG_IMU, "GPS Fix:%d Org:%d | E,N=%.1f,%.1f | vE,vN=%.2f,%.2f",
                   s.gps_fix, s.gps_origin, s.gps_E, s.gps_N, s.gps_vE, s.gps_vN);
        } else {
          ESP_LOGW(TAG_IMU, "No IMU6050 data yet");
        }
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

// ===================== SETUP / LOOP =====================
void setup() {
  Serial.begin(115200);
  delay(200);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  imu9250_init();
  imu6050_init();
  
  axis_map3_t map9250 = { 0, 1, 2, +1, +1, +1 };
  imu9250_set_axis_map(map9250);

  
  axis_map3_t map6050 = { 0, 1, 2, +1, +1, +1 };
  imu6050_set_axis_map(map6050);

  imu9250_set_accel_calibration(ACC0_BX, ACC0_BY, ACC0_BZ, ACC0_SX, ACC0_SY, ACC0_SZ);
  imu6050_set_accel_calibration(ACC1_BX, ACC1_BY, ACC1_BZ, ACC1_SX, ACC1_SY, ACC1_SZ);

  gps_enu_init(&gps);
  gps_enu_begin(&gps, GPS_UART, GPS_BAUD, GPS_RX, GPS_TX);

  qImu   = xQueueCreate(1, sizeof(imu_msg_t));
  qGps   = xQueueCreate(1, sizeof(gps_msg_t));
  qCmd   = xQueueCreate(8, sizeof(sys_cmd_t));
  qState = xQueueCreate(1, sizeof(state_msg_t));

  xTaskCreatePinnedToCore(task_imu,    "IMU",  4096,  NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(task_fusion, "FUS",  16384, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(task_gps,    "GPS",  4096,  NULL, 3, NULL, 0);
  xTaskCreatePinnedToCore(task_logger, "LOG",  4096,  NULL, 2, NULL, 0);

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
