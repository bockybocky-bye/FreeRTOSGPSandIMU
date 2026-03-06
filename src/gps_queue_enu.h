#ifndef GPS_QUEUE_ENU_H
#define GPS_QUEUE_ENU_H

#include <stdio.h>
#include <stdbool.h>

typedef struct {
    
    double latitude;
    double longitude;
    double altitude;
    
    uint8_t satellites;
    float hdop;
    bool fix_valid;

    float course_deg; //deg from North, clockwise
    float speed_mps; // m/s
} GPSRawData;

typedef struct {
    //gate config
    int min_sats;
    float max_hdop;

    //auto-origin config
    bool auto_origin_enable;
    int auto_origin_need_good;
    int auto_origin_good_cnt;

    //origin
    bool origin_set;
    double lat0_deg;
    double lon0_deg;
    double alt0_m;

    //last fix (raw snapshot)
    bool   update;
    bool fix_valid;
    double lat_deg;
    double lon_deg;
    double alt_m;
    int sats;
    float hdop;

    //ENU output (meters)
    float E_m, N_m, U_m;
    float D_m;   // Down (NED), meters

    // velocity ENU(m/s) from speed+coure (optional)
    bool vel_valid;
    float vE_mps, vN_mps, vU_mps;

}gps_feed_enu_t;

void gps_feed_enu_init(gps_feed_enu_t* ctx);

void gps_feed_enu_set_quality_gate(gps_feed_enu_t* ctx, int min_sats, float max_hdop);
void gps_feed_enu_set_auto_origin(gps_feed_enu_t* ctx, bool enable, int need_good_count);

bool gps_feed_enu_set_origin_from_fix(gps_feed_enu_t* ctx, const GPSRawData* raw);
void gps_feed_enu_clear_origin(gps_feed_enu_t* ctx);

//Feed ONE raw sample ->update ctx -> compute ENU.
//Retirn true when accepted update (fix_valid true). ENU is computed only if origin_set true.
bool gps_feed_enu_update_from_raw(gps_feed_enu_t* ctx, const GPSRawData* raw);


bool gps_feed_enu_has_fix(const gps_feed_enu_t* ctx);
bool gps_feed_enu_has_origin(const gps_feed_enu_t* ctx);
void gps_feed_enu_get_enu(const gps_feed_enu_t* ctx, float* E, float* N, float* U);
void gps_feed_enu_get_ned(const gps_feed_enu_t* ctx, float* N, float* E, float* D);
bool gps_feed_enu_get_vel_en(const gps_feed_enu_t* ctx, float* vE, float* vN);

#endif