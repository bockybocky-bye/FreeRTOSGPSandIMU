// GPS_ENU.cpp
#include "GPS_ENU.h"

#include <Arduino.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <math.h>
#include <string.h>

// WGS84 Earth radius (meters) — ใช้แบบ simple ENU ระยะใกล้ๆ
// WGS84 ellipsoid constants
static const double WGS84_A  = 6378137.0;                  // semi-major axis (m)
static const double WGS84_F  = 1.0 / 298.257223563;        // flattening
static const double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);  // eccentricity^2

static inline double deg2rad(double deg) { return deg * M_PI / 180.0; }


static void lla_to_ned_flat_wgs84(double lat_deg, double lon_deg, double h_m,
                                  double lat0_deg, double lon0_deg, double href_m,
                                  float *N, float *E, float *D)
{
  // rad
  double lat0 = deg2rad(lat0_deg);
  double dLat = deg2rad(lat_deg - lat0_deg);
  double dLon = deg2rad(lon_deg - lon0_deg);

  // Radii of curvature at lat0
  double s = sin(lat0);
  double denom = sqrt(1.0 - WGS84_E2 * s * s);

  double RN = WGS84_A / denom;                               // prime-vertical
  double RM = WGS84_A * (1.0 - WGS84_E2) / (denom*denom*denom); // meridian

  // Farrell flat-earth NED
  double north = dLat * (RM + href_m);
  double east  = dLon * (RN + href_m) * cos(lat0);
  double down  = (href_m - h_m);

  *N = (float)north;
  *E = (float)east;
  *D = (float)down;
}



static bool quality_ok(const gps_enu_ctx_t* ctx)
{
  if (!ctx->fix_valid) return false;
  if (ctx->sats < ctx->min_sats) return false;
  if (ctx->hdop > ctx->max_hdop) return false;
  return true;
}

void gps_enu_init(gps_enu_ctx_t* ctx)
{
  if (!ctx) return;
  memset(ctx, 0, sizeof(*ctx));

  ctx->gps  = nullptr;
  ctx->uart = nullptr;

  // defaults
  ctx->uart_num = 1;
  ctx->baud     = 9600;
  ctx->rx_pin   = -1;
  ctx->tx_pin   = -1;

  ctx->print_raw_nmea = false;

  ctx->min_sats = 6;
  ctx->max_hdop = 2.5f;

  ctx->auto_origin_enable = true;
  ctx->auto_origin_need_good = 10;
  ctx->auto_origin_good_cnt = 0;

  ctx->origin_set = false;
  ctx->fix_valid  = false;
  ctx->updated    = false;

  ctx->E_m = ctx->N_m = ctx->U_m = 0.0f;
  ctx->D_m = 0.0f;
}

void gps_enu_begin(gps_enu_ctx_t* ctx,
                   int uart_num, uint32_t baud,
                   int rx_pin, int tx_pin)
{
  if (!ctx) return;

  ctx->uart_num = uart_num;
  ctx->baud     = baud;
  ctx->rx_pin   = rx_pin;
  ctx->tx_pin   = tx_pin;

  // Create TinyGPS++ object if needed
  if (ctx->gps == nullptr) {
    ctx->gps = (void*) new TinyGPSPlus();
  }

  // Create HardwareSerial object if needed
  // (หมายเหตุ: ถ้าเรียก begin หลายรอบจะ leak ได้ แต่ปกติเรียกครั้งเดียวตอน setup)
  if (ctx->uart == nullptr) {
    ctx->uart = (void*) new HardwareSerial(uart_num);
  }

  HardwareSerial* uart = (HardwareSerial*)ctx->uart;

  // Start UART
  uart->begin(baud, SERIAL_8N1, rx_pin, tx_pin);

  // flush input a bit
  delay(50);
  while (uart->available()) uart->read();
}

void gps_enu_set_quality_gate(gps_enu_ctx_t* ctx, int min_sats, float max_hdop)
{
  if (!ctx) return;
  ctx->min_sats = min_sats;
  ctx->max_hdop = max_hdop;
}

void gps_enu_set_auto_origin(gps_enu_ctx_t* ctx, bool enable, int need_good_count)
{
  if (!ctx) return;
  ctx->auto_origin_enable = enable;
  ctx->auto_origin_need_good = (need_good_count <= 0) ? 1 : need_good_count;
  ctx->auto_origin_good_cnt = 0;
}

void gps_enu_set_print_raw(gps_enu_ctx_t* ctx, bool enable)
{
  if (!ctx) return;
  ctx->print_raw_nmea = enable;
}

bool gps_enu_set_origin_from_last_fix(gps_enu_ctx_t* ctx)
{
  if (!ctx) return false;
  if (!ctx->fix_valid) return false;

  ctx->lat0_deg = ctx->lat_deg;
  ctx->lon0_deg = ctx->lon_deg;
  ctx->alt0_m   = ctx->alt_m;
  ctx->origin_set = true;
  ctx->auto_origin_good_cnt = 0;
  return true;
}

void gps_enu_clear_origin(gps_enu_ctx_t* ctx)
{
  if (!ctx) return;
  ctx->origin_set = false;
  ctx->auto_origin_good_cnt = 0;
  ctx->E_m = ctx->N_m = ctx->U_m = 0.0f;
  ctx->D_m = 0.0f;
}

bool gps_enu_update(gps_enu_ctx_t* ctx)
{
  if (!ctx) return false;
  if (ctx->gps == nullptr || ctx->uart == nullptr) return false;

  TinyGPSPlus* gps = (TinyGPSPlus*)ctx->gps;
  HardwareSerial* uart = (HardwareSerial*)ctx->uart;

  // 1) feed parser
  while (uart->available() > 0) {
    char c = (char)uart->read();
    gps->encode(c);
    if (ctx->print_raw_nmea) Serial.write(c);
  }

  // 2) update fields
  bool pos_upd = gps->location.isUpdated();
  bool spd_upd = gps->speed.isUpdated();
  bool crs_upd = gps->course.isUpdated();
  ctx->updated = pos_upd || spd_upd || crs_upd;
  
  ctx->fix_valid = gps->location.isValid();

  if (!ctx->updated) return false; // ไม่มีตำแหน่งใหม่ในรอบนี้

  // lat lon alt
  ctx->lat_deg = gps->location.lat();
  ctx->lon_deg = gps->location.lng();
  ctx->alt_m   = gps->altitude.isValid() ? gps->altitude.meters() : 0.0;

  // sats + hdop
  ctx->sats = gps->satellites.isValid() ? gps->satellites.value() : 0;
  ctx->hdop = gps->hdop.isValid() ? gps->hdop.hdop() : 99.0f;

  // 3) auto origin (quality gated)
  if (ctx->auto_origin_enable && !ctx->origin_set) {
    if (quality_ok(ctx)) {
      ctx->auto_origin_good_cnt++;
      if (ctx->auto_origin_good_cnt >= ctx->auto_origin_need_good) {
        ctx->lat0_deg = ctx->lat_deg;
        ctx->lon0_deg = ctx->lon_deg;
        ctx->alt0_m   = ctx->alt_m;
        ctx->origin_set = true;
      }
    } else {
      ctx->auto_origin_good_cnt = 0;
    }
  }

  // 4) ENU (only if origin already set)
  // ส่วนคำนวณตำแหน่ง (Position)
  if (ctx->origin_set) {
    float N, E, D;
    // เลือก h_ref: แนะนำใช้ alt0 ของ origin (ง่ายสุด และทำให้ U = alt - alt0)
    double href = ctx->alt0_m;

    lla_to_ned_flat_wgs84(ctx->lat_deg, ctx->lon_deg, ctx->alt_m,
                          ctx->lat0_deg, ctx->lon0_deg, href,
                          &N, &E, &D);

    // เก็บ NED
    ctx->N_m = N;
    ctx->E_m = E;
    ctx->D_m = D;

    // ถ้ายังอยากใช้ ENU ด้วย: U = -D
    ctx->U_m = -D;
  }
  
  // 2. ส่วนคำนวณความเร็ว (Velocity) - **เพิ่มตรงนี้ครับ**
  // ---------------------------------------------------------
  float raw_vE = 0.0f;
  float raw_vN = 0.0f;

  // เรียกฟังก์ชันที่คุณเขียนมา เพื่อดึง vE, vN จาก GPS
  if (gps_enu_get_vel_en(ctx, &raw_vE, &raw_vN)) {
      
      // --- ถ้ายังไม่ทำ Lever Arm ให้เก็บค่าตรงๆ ไปก่อน ---
      ctx->vel_E_mps = raw_vE; // เข้าแกน X (East)
      ctx->vel_N_mps = raw_vN; // เข้าแกน Y (North)
      ctx->vel_U_mps = 0.0f;   // ปกติเรือวิ่งผิวน้ำ แกน Z velocity ถือเป็น 0 ไปเลยก็ได้เพื่อลด Noise
  }
  // ---------------------------------------------------------
  else {
    ctx->vel_E_mps = ctx->vel_N_mps = ctx->vel_U_mps = NAN;  // ทำ marker ว่า vel ใช้ไม่ได้
  }

  return true;
}

bool gps_enu_has_fix(const gps_enu_ctx_t* ctx)
{
  if (!ctx) return false;
  return ctx->fix_valid;
}

bool gps_enu_has_origin(const gps_enu_ctx_t* ctx)
{
  if (!ctx) return false;
  return ctx->origin_set;
}

void gps_enu_get_enu(const gps_enu_ctx_t* ctx, float* E, float* N, float* U)
{
  if (!ctx || !E || !N || !U) return;
  *E = ctx->E_m;
  *N = ctx->N_m;
  *U = ctx->U_m;
}

bool gps_enu_get_vel_en(const gps_enu_ctx_t* ctx, float* vE, float* vN)
{
  if (!ctx || !vE || !vN) return false;
  if (ctx->gps == nullptr) return false;

  TinyGPSPlus* gps = (TinyGPSPlus*)ctx->gps;

  // 1. เช็คแค่ Speed ก่อน (Course เดี๋ยวค่อยดู)
  if (!gps->speed.isValid()) return false;

  float v = gps->speed.mps();

  // 2. [Logic ใหม่] ถ้าความเร็วต่ำมากๆ (เรือจอด) ให้บังคับเป็น 0 เลย
  // ไม่ต้องสนใจ Course (เพราะตอนจอด Course มันจะเพี้ยน หรือ Invalid)
  if (v < 0.15f) { // ตัดที่ 15 cm/s
      *vN = 0.0f;
      *vE = 0.0f;
      return true; // คืนค่า True เพื่อบอก EKF ว่า "ฉันหยุดนิ่งนะ" (Zero Update)
  }

  // 3. ถ้าเรือวิ่งเร็วพอ ค่อยบังคับว่าต้องมี Course
  if (!gps->course.isValid()) return false;

  float course_deg = gps->course.deg();
  float course_rad = course_deg * (float)M_PI / 180.0f;

  // N = v*cos(course), E = v*sin(course)
  *vN = v * cosf(course_rad);
  *vE = v * sinf(course_rad);

  return true;
}

void gps_enu_get_ned(const gps_enu_ctx_t* ctx, float* N, float* E, float* D)
{
  if (!ctx || !N || !E || !D) return;
  *N = ctx->N_m;
  *E = ctx->E_m;
  *D = ctx->D_m;
}
