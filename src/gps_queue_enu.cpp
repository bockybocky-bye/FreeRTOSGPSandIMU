#include "gps_queue_enu.h"
#include <math.h>
#include <string.h>

// WGS84 Earth radius (meters) — ใช้แบบ simple ENU ระยะใกล้ๆ
// WGS84 ellipsoid constants
static const double WGS84_A  = 6378137.0;                  // semi-major axis (m)
static const double WGS84_F  = 1.0 / 298.257223563;        // flattening
static const double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);  // eccentricity^2

static inline double deg2rad(double deg) { return deg * M_PI / 180.0; }

static bool quality_ok(const gps_feed_enu_t* ctx)
{
  if (!ctx->fix_valid) return false;
  if (ctx->sats < ctx->min_sats) return false;
  if (ctx->hdop > ctx->max_hdop) return false;
  return true;
}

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

void gps_feed_enu_init(gps_feed_enu_t* ctx){
    if(!ctx) return;
    memset(ctx, 0, sizeof(*ctx));

    //defaults (ปรับได้)
    ctx->min_sats = 6;
    ctx->max_hdop = 2.5f;

    ctx->auto_origin_enable = true;
    ctx->auto_origin_need_good = 10;
    ctx->auto_origin_good_cnt = 0;

    ctx->origin_set = false;
    ctx->fix_valid = false;

    ctx->E_m = ctx->N_m = ctx->U_m = 0.0f;
    ctx->vel_valid = false;
    ctx->vE_mps = ctx->vN_mps = ctx->vU_mps = 0.0f;
}

void gps_feed_enu_set_quality_gate(gps_feed_enu_t* ctx, int min_sats, float max_hdop){
    if (!ctx) return;
    ctx->min_sats = (min_sats < 0) ? 0 : min_sats;
    ctx->max_hdop = (max_hdop <= 0.0f) ? 99 : max_hdop;
}

void gps_feed_enu_set_auto_origin(gps_feed_enu_t* ctx, bool enable, int need_good_count){
    if (!ctx) return;
    ctx->auto_origin_enable = enable;
    ctx->auto_origin_need_good = (need_good_count <= 0) ? 1 : need_good_count;
    ctx->auto_origin_good_cnt = 0;
}

bool gps_feed_enu_set_origin_from_fix(gps_feed_enu_t* ctx, const GPSRawData* raw){
    if (!ctx || !raw) return false;
    if (!raw->fix_valid) return false;

    ctx->lat0_deg = raw->latitude;
    ctx->lon0_deg = raw->longitude;
    ctx->alt0_m  = raw->altitude;

    ctx->origin_set = true;
    ctx->auto_origin_good_cnt = 0;

    //reset output
    ctx->E_m = ctx->N_m = ctx->U_m = 0.0f;
    return true;
}

void gps_feed_enu_clear_origin(gps_feed_enu_t* ctx){
    if (!ctx) return;
    ctx->origin_set = false;
    ctx->auto_origin_good_cnt = 0;
    ctx->E_m = ctx->N_m = ctx-> U_m = 0.0f;
    ctx->D_m = 0.0f;
}

static bool vel_en_from_raw(const GPSRawData* raw, float* vE, float* vN){
    if (!raw || !vE || !vN) return false;

    float v = raw->speed_mps;
    float course_deg = raw->course_deg;

    if (!isfinite(v) || v < 0.0f) return false;

    // ถ้าช้ามาก ถือว่าจอด -> ให้ 0 เลย (ช่วย EKF มาก)
    if (v < 0.15f){
        *vE = 0.0f;
        *vN = 0.0f;
        return true;
    }

    if (!isfinite(course_deg)) return false;

    float cr = course_deg * (float)M_PI / 180.0f;
    *vN = v * cosf(cr);
    *vE = v * sinf(cr);
    return true;
}

bool gps_feed_enu_update_from_raw(gps_feed_enu_t* ctx, const GPSRawData* raw){
    if (!ctx || !raw) return false;

    ctx->update = true;
    ctx->fix_valid = raw->fix_valid;

    //เก็บค่าดิบล่าสุด
    ctx->lat_deg = raw->latitude;
    ctx->lon_deg = raw->longitude;
    ctx->alt_m = raw->altitude;

    ctx->sats = (int)raw->satellites;
    ctx->hdop = raw->hdop;

    //reset vel flags every update (เเล้วค่อย set ใหม่)
    ctx->vel_valid = false;
    ctx->vE_mps = ctx->vN_mps = ctx->vU_mps = 0.0f;

    if (!ctx->fix_valid){
        //ไม่มี fix -> ไม่ต้องทำอะไรต่อ
        ctx->E_m = ctx->N_m = ctx->U_m = 0.0f;
        ctx->D_m = 0.0f;
        return false;
    }

    //------------auto origin------------------
    if (ctx->auto_origin_enable && !ctx->origin_set){
        if (quality_ok(ctx)){
            ctx->auto_origin_good_cnt++;
            if ( ctx->auto_origin_good_cnt >= ctx->auto_origin_need_good){
                ctx->lat0_deg = ctx->lat_deg;
                ctx->lon0_deg = ctx->lon_deg;
                ctx->alt0_m =ctx->alt_m;
                ctx->origin_set = true;
                ctx->auto_origin_good_cnt = 0;

                // reset ENU when set origin
                ctx->E_m = ctx->N_m = ctx->U_m = 0.0f;
                ctx->D_m = 0.0f;
            }
        }
        else{
            ctx->auto_origin_good_cnt = 0;
        }
    }

    //-------------- position ENU/NED-------------------
    if (ctx->origin_set){
        float N,E,D;
        double href = ctx-> alt0_m; // ใช้ alt origin เป็น h_ref

        lla_to_ned_flat_wgs84(ctx->lat_deg, ctx->lon_deg, ctx->alt_m, ctx->lat0_deg, ctx->lon0_deg, href, &N, &E, &D);
        ctx->N_m = N;
        ctx->E_m = E;
        ctx->D_m = D;
        ctx->U_m = -D; // ENU up
    }else{
        // ยังไม่มี origin -> ยังไม่ให้ ENU
        ctx->E_m = ctx->N_m = ctx->U_m = 0.0f;
        ctx->D_m = 0.0f;
    }

    //------------- velocity ENU -------------------
    float vE = 0.0f, vN = 0.0f;
    if (vel_en_from_raw(raw, &vE, &vN)){
        ctx->vel_valid = true;
        ctx->vE_mps = vE;
        ctx->vN_mps = vN;
        ctx->vU_mps = 0.0f; // เรือ = 0 ได้เลย (ลด noise)
    }
    else{
        ctx->vel_valid = false;
        ctx->vE_mps = ctx->vN_mps = ctx->vU_mps = NAN;
    }
    return true;
}

bool gps_feed_enu_has_fix(const gps_feed_enu_t* ctx){
    return ctx ? ctx->fix_valid : false;
}

bool gps_feed_enu_has_origin(const gps_feed_enu_t* ctx){
    return ctx ? ctx->origin_set : false;
}

void gps_feed_enu_get_enu(const gps_feed_enu_t* ctx, float* E, float* N, float* U){
    if (!ctx || !E || !N || !U) return;
    *E = ctx->E_m;
    *N = ctx->N_m;
    *U = ctx->U_m;
}

void gps_feed_enu_get_ned(const gps_feed_enu_t* ctx, float* N, float* E, float* D){
    if (!ctx || !N || !E || !D) return;
    *N = ctx->N_m;
    *E = ctx->E_m;
    *D = ctx->D_m;
}

bool gps_feed_enu_get_vel_en(const gps_feed_enu_t* ctx, float* vE, float* vN){
    if (!ctx || !vE || !vN) return false;
    if (!ctx->vel_valid) return false;
    *vE = ctx->vE_mps;
    *vN = ctx->vN_mps;
    return true;
}