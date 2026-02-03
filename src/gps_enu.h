#ifndef GPS_ENU_H
#define GPS_ENU_H

#include <stdint.h>
#include <stdbool.h>

typedef struct gps_enu_ctx_t {
  void* gps;      // TinyGPSPlus*
  void* uart;     // HardwareSerial*

  // config
  int uart_num;
  uint32_t baud;
  int rx_pin;
  int tx_pin;

  bool print_raw_nmea;

  int   min_sats;
  float max_hdop;

  bool auto_origin_enable;
  int  auto_origin_need_good;   // ต้อง good กี่ครั้งติดกันถึง set origin
  int  auto_origin_good_cnt;

  // origin
  bool origin_set;
  double lat0_deg;
  double lon0_deg;
  double alt0_m;

  // last fix
  bool   fix_valid;
  bool   updated;
  double lat_deg;
  double lon_deg;
  double alt_m;
  int    sats;
  float  hdop;

  // ENU
  float E_m, N_m, U_m;
  float D_m;   // Down (NED), meters
  
  float vel_E_mps, vel_N_mps, vel_U_mps;

} gps_enu_ctx_t;


// -------- API --------
void gps_enu_init(gps_enu_ctx_t* ctx);

void gps_enu_begin(gps_enu_ctx_t* ctx,
                   int uart_num, uint32_t baud,
                   int rx_pin, int tx_pin);

void gps_enu_set_quality_gate(gps_enu_ctx_t* ctx, int min_sats, float max_hdop);
void gps_enu_set_auto_origin(gps_enu_ctx_t* ctx, bool enable, int need_good_count);
void gps_enu_set_print_raw(gps_enu_ctx_t* ctx, bool enable);

// set origin manually from last fix (ถ้ามี fix valid)
bool gps_enu_set_origin_from_last_fix(gps_enu_ctx_t* ctx);
void gps_enu_clear_origin(gps_enu_ctx_t* ctx);

// feed UART -> parse -> update state
// return true เมื่อมีตำแหน่ง “อัปเดตใหม่” (location.isUpdated())
bool gps_enu_update(gps_enu_ctx_t* ctx);

// getters
bool gps_enu_has_fix(const gps_enu_ctx_t* ctx);
bool gps_enu_has_origin(const gps_enu_ctx_t* ctx);
void gps_enu_get_enu(const gps_enu_ctx_t* ctx, float* E, float* N, float* U);

// velocity EN (m/s) จาก speed+course ของ GPS (ถ้ามี)
bool gps_enu_get_vel_en(const gps_enu_ctx_t* ctx, float* vE, float* vN);



// เพิ่ม API
void gps_enu_get_ned(const gps_enu_ctx_t* ctx, float* N, float* E, float* D);


#endif