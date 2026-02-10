#pragma once
#include <Arduino.h>
#include <stdint.h>
#include "axis_amp3_t.h"

// -------------------- HMC5883L data struct --------------------
typedef struct {
  // raw
  int16_t mx_raw, my_raw, mz_raw;

  // scaled uT (after cal + mapping)
  float mx, my, mz;

  // flags
  uint8_t data_ready;  // status.RDY
  uint8_t lock;        // status.LOCK (อ่านช้า/ข้อมูลค้าง)
  uint8_t valid;       // 1 ถ้า sample นี้ใหม่และโอเค
} Hmc5883lData;

// -------------------- config enums --------------------
typedef enum {
  HMC_AVG_1 = 0,
  HMC_AVG_2 = 1,
  HMC_AVG_4 = 2,
  HMC_AVG_8 = 3
} hmc_avg_t;

// Data output rate (CRA bits 4..2)
typedef enum {
  HMC_RATE_0_75HZ = 0,
  HMC_RATE_1_5HZ  = 1,
  HMC_RATE_3HZ    = 2,
  HMC_RATE_7_5HZ  = 3,
  HMC_RATE_15HZ   = 4,
  HMC_RATE_30HZ   = 5,
  HMC_RATE_75HZ   = 6
} hmc_rate_t;

// Gain (CRB bits 7..5)
typedef enum {
  HMC_GAIN_0_88GA = 0, // 1370 LSB/Ga
  HMC_GAIN_1_3GA  = 1, // 1090 LSB/Ga
  HMC_GAIN_1_9GA  = 2, // 820
  HMC_GAIN_2_5GA  = 3, // 660
  HMC_GAIN_4_0GA  = 4, // 440
  HMC_GAIN_4_7GA  = 5, // 390
  HMC_GAIN_5_6GA  = 6, // 330
  HMC_GAIN_8_1GA  = 7  // 230
} hmc_gain_t;

// -------------------- public API --------------------
bool hmc5883l_init(uint8_t i2c_addr = 0x1E);
bool hmc5883l_config(hmc_avg_t avg, hmc_rate_t rate, hmc_gain_t gain, bool continuous);

bool hmc5883l_read(Hmc5883lData* out);                // updated-only
bool hmc5883l_read_mag_raw(int16_t* mx, int16_t* my, int16_t* mz);
bool hmc5883l_read_mag_uT(float* mx_uT, float* my_uT, float* mz_uT);

bool hmc5883l_dataReady();                            // status.RDY
bool hmc5883l_mag_was_updated(void);

// Calibration setters
void hmc5883l_set_axis_map(axis_map3_t m);
void hmc5883l_get_axis_map(axis_map3_t* m);

void hmc5883l_set_simple_cal(float offX_uT, float offY_uT, float offZ_uT,
                             float scX, float scY, float scZ);

void hmc5883l_set_magneto_cal(const float b_uT[3], const float Ainv[3][3], bool enable);
void hmc5883l_apply_magneto_cal(float mx_raw_uT, float my_raw_uT, float mz_raw_uT,
                               float* mx_cal, float* my_cal, float* mz_cal);
