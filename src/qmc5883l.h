#ifndef QMC5883L_H
#define QMC5883L_H

#include <Arduino.h>
#include <stdint.h>
#include "axis_amp3_t.h" // สมมติว่าคุณเก็บ struct axis_map3_t ไว้ที่นี่ หรือประกาศใหม่ข้างล่าง

// ถ้ายังไม่มี axis_map3_t ให้เปิด comment บรรทัดล่างนี้ครับ
/*
typedef struct {
  int8_t x_axis; // 0=x, 1=y, 2=z
  int8_t y_axis;
  int8_t z_axis;
  int8_t x_sign; // +1 or -1
  int8_t y_sign;
  int8_t z_sign;
} axis_map3_t;

static inline void apply_axis_map3(const axis_map3_t* map, float* x, float* y, float* z) {
    float val[3] = {*x, *y, *z};
    *x = val[map->x_axis] * map->x_sign;
    *y = val[map->y_axis] * map->y_sign;
    *z = val[map->z_axis] * map->z_sign;
}
*/

// Configuration Enums
typedef enum {
    QMC_OSR_512 = 0x00,
    QMC_OSR_256 = 0x01,
    QMC_OSR_128 = 0x02,
    QMC_OSR_64  = 0x03
} qmc_osr_t;

typedef enum {
    QMC_RANGE_2G = 0x00,
    QMC_RANGE_8G = 0x01
} qmc_range_t;

typedef enum {
    QMC_ODR_10HZ  = 0x00,
    QMC_ODR_50HZ  = 0x01,
    QMC_ODR_100HZ = 0x02,
    QMC_ODR_200HZ = 0x03
} qmc_odr_t;

// Data Structure
typedef struct {
    // Raw ints
    int16_t mx_raw, my_raw, mz_raw;
    int16_t t_raw; // Temperature

    // Converted & Calibrated (uT)
    float mx, my, mz;
    
    // Status
    uint8_t data_ready;
    uint8_t overflow;
} Qmc5883lData;

// --- API Prototypes ---
bool qmc5883l_init(uint8_t i2c_addr = 0x0D);
bool qmc5883l_config(qmc_osr_t osr, qmc_range_t range, qmc_odr_t odr, bool continuous);

// Read
bool qmc5883l_read(Qmc5883lData* out);
bool qmc5883l_read_mag_raw(int16_t* mx, int16_t* my, int16_t* mz);
bool qmc5883l_read_mag_uT(float* mx_uT, float* my_uT, float* mz_uT);
bool qmc5883l_mag_was_updated(void);

// Calibration
void qmc5883l_set_axis_map(axis_map3_t m);
void qmc5883l_get_axis_map(axis_map3_t* m);
void qmc5883l_set_simple_cal(float offX_uT, float offY_uT, float offZ_uT, float scX, float scY, float scZ);
void qmc5883l_set_magneto_cal(const float b_uT[3], const float Ainv[3][3], bool enable);
void qmc5883l_apply_magneto_cal(float mx_raw_uT, float my_raw_uT, float mz_raw_uT, float* mx_cal, float* my_cal, float* mz_cal);

#endif