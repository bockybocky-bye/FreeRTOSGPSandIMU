// qmc5883l.cpp
#include "qmc5883l.h"
#include <Wire.h>
#include <string.h>
#include <math.h>

// -------------------- I2C address default --------------------
static uint8_t QMC_ADDR = 0x0D;

// -------------------- Registers (QMC5883L) --------------------
#define QMC_X_LSB          0x00
#define QMC_X_MSB          0x01
#define QMC_Y_LSB          0x02
#define QMC_Y_MSB          0x03
#define QMC_Z_LSB          0x04
#define QMC_Z_MSB          0x05
#define QMC_STATUS         0x06
#define QMC_T_LSB          0x07
#define QMC_T_MSB          0x08
#define QMC_CONTROL1       0x09
#define QMC_CONTROL2       0x0A
#define QMC_SET_RESET      0x0B

// STATUS bits
// bit0 = DRDY, bit1 = OVL, bit2 = DOR (data skipped)
#define QMC_STATUS_DRDY    0x01
#define QMC_STATUS_OVL     0x02
#define QMC_STATUS_DOR     0x04

// CONTROL2 bits
#define QMC_SOFT_RST       0x80

// -------------------- calibration params --------------------
// simple (offset+scale)
static float s_offX = 0.0f, s_offY = 0.0f, s_offZ = 0.0f;
static float s_scX  = 1.0f, s_scY  = 1.0f, s_scZ  = 1.0f;

// Magneto (Ainv, b)
static float MAG_B[3] = {0,0,0};

static float MAG_AINV[3][3] = {
  {1,0,0},
  {0,1,0},
  {0,0,1}
};
static bool USE_MAGNETO = false;

// axis map (alignment)
static axis_map3_t g_map = {0,1,2, +1,+1,+1}; // identity

// last state
static Qmc5883lData g_last;
static bool g_lastUpdated = false;

// current config for scaling
static qmc_range_t g_range = QMC_RANGE_8G;

// -------------------- I2C helpers --------------------
static void i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t data)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

static bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t count, uint8_t* dest)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  uint8_t err = Wire.endTransmission(false); // repeated start
  if (err != 0) {
    memset(dest, 0, count);
    return false;
  }

  uint8_t got = Wire.requestFrom((int)addr, (int)count, (int)true);
  if (got != count) {
    while (Wire.available()) Wire.read();
    memset(dest, 0, count);
    return false;
  }

  for (int i = 0; i < count; i++) dest[i] = Wire.read();
  return true;
}

// -------------------- scaling raw -> uT --------------------
// Typical datasheet-ish values used widely:
// 2G: 12000 LSB/G, 8G: 3000 LSB/G
// 1 Gauss = 100 uT
static inline float raw_to_uT(int16_t raw, qmc_range_t range)
{
  float lsb_per_gauss = (range == QMC_RANGE_2G) ? 12000.0f : 3000.0f;
  return ((float)raw / lsb_per_gauss) * 100.0f; // uT
}

// -------------------- public API --------------------
bool qmc5883l_init(uint8_t i2c_addr)
{
  QMC_ADDR = i2c_addr;
  Wire.setClock(400000);

  // Soft reset
  i2cWriteByte(QMC_ADDR, QMC_CONTROL2, QMC_SOFT_RST);
  delay(10);

  // Set/Reset period (recommended nonzero; common = 0x01)
  i2cWriteByte(QMC_ADDR, QMC_SET_RESET, 0x01);
  delay(5);

  // default config: OSR=512, RNG=8G, ODR=200Hz, Continuous
  bool ok = qmc5883l_config(QMC_OSR_512, QMC_RANGE_8G, QMC_ODR_200HZ, true);

  memset(&g_last, 0, sizeof(g_last));
  g_lastUpdated = false;
  return ok;
}

bool qmc5883l_config(qmc_osr_t osr, qmc_range_t range, qmc_odr_t odr, bool continuous)
{
  g_range = range;

  // CONTROL1 layout (QMC5883L):
  // [7:6] OSR, [5:4] RNG, [3:2] ODR, [1:0] MODE
  // MODE: 00=Standby, 01=Continuous
  uint8_t mode = continuous ? 0x01 : 0x00;
  uint8_t c1 = ((uint8_t)osr << 6) | ((uint8_t)range << 4) | ((uint8_t)odr << 2) | mode;
  i2cWriteByte(QMC_ADDR, QMC_CONTROL1, c1);

  // CONTROL2: no special; keep default 0x00 (except reset done already)
  i2cWriteByte(QMC_ADDR, QMC_CONTROL2, 0x00);
  delay(2);

  // quick sanity read status
  uint8_t st = 0;
  if (!i2cReadBytes(QMC_ADDR, QMC_STATUS, 1, &st)) return false;
  return true;
}

bool qmc5883l_read_mag_raw(int16_t* mx, int16_t* my, int16_t* mz)
{
  uint8_t st = 0;
  if (!i2cReadBytes(QMC_ADDR, QMC_STATUS, 1, &st)) return false;

  if (!(st & QMC_STATUS_DRDY)) return false; // no new data

  uint8_t b[6] = {0};
  if (!i2cReadBytes(QMC_ADDR, QMC_X_LSB, 6, b)) return false;

  // Little-endian LSB first
  int16_t x = (int16_t)((b[1] << 8) | b[0]);
  int16_t y = (int16_t)((b[3] << 8) | b[2]);
  int16_t z = (int16_t)((b[5] << 8) | b[4]);

  if (mx) *mx = x;
  if (my) *my = y;
  if (mz) *mz = z;
  return true;
}

bool qmc5883l_read_mag_uT(float* mx_uT, float* my_uT, float* mz_uT)
{
  Qmc5883lData d;
  if (!qmc5883l_read(&d)) return false;
  if (mx_uT) *mx_uT = d.mx;
  if (my_uT) *my_uT = d.my;
  if (mz_uT) *mz_uT = d.mz;
  return true;
}

bool qmc5883l_read(Qmc5883lData* out)
{
  if (!out) return false;

  // start with last (so even if read fails you still have stable outputs upstream)
  *out = g_last;

  // status
  uint8_t st = 0;
  if (!i2cReadBytes(QMC_ADDR, QMC_STATUS, 1, &st)) {
    g_lastUpdated = false;
    return false;
  }

  bool drdy = (st & QMC_STATUS_DRDY) != 0;
  bool ovl  = (st & QMC_STATUS_OVL)  != 0;

  out->data_ready = drdy ? 1 : 0;
  out->overflow   = ovl  ? 1 : 0;

  if (!drdy || ovl) {
    // no fresh data or overflow -> treat as not updated
    g_lastUpdated = false;
    return false;
  }

  // read XYZ + temp
  uint8_t b[8] = {0};
  if (!i2cReadBytes(QMC_ADDR, QMC_X_LSB, 8, b)) {
    g_lastUpdated = false;
    return false;
  }

  int16_t x = (int16_t)((b[1] << 8) | b[0]);
  int16_t y = (int16_t)((b[3] << 8) | b[2]);
  int16_t z = (int16_t)((b[5] << 8) | b[4]);
  int16_t t = (int16_t)((b[7] << 8) | b[6]);

  out->mx_raw = x;
  out->my_raw = y;
  out->mz_raw = z;
  out->t_raw  = t;

  // raw -> uT
  float mx_uT = raw_to_uT(x, g_range);
  float my_uT = raw_to_uT(y, g_range);
  float mz_uT = raw_to_uT(z, g_range);

  // simple offset/scale
  mx_uT = (mx_uT - s_offX) * s_scX;
  my_uT = (my_uT - s_offY) * s_scY;
  mz_uT = (mz_uT - s_offZ) * s_scZ;

  // Magneto Ainv,b (optional)
  if (USE_MAGNETO) {
    float cx, cy, cz;
    qmc5883l_apply_magneto_cal(mx_uT, my_uT, mz_uT, &cx, &cy, &cz);
    mx_uT = cx; my_uT = cy; mz_uT = cz;
  }

  // alignment mapping
  apply_axis_map3(&g_map, &mx_uT, &my_uT, &mz_uT);

  out->mx = mx_uT;
  out->my = my_uT;
  out->mz = mz_uT;

  // save
  g_last = *out;
  g_lastUpdated = true;
  return true;
}

// ---------- Calibration setters ----------
void qmc5883l_set_axis_map(axis_map3_t m){ g_map = m; }
void qmc5883l_get_axis_map(axis_map3_t* m){ if (m) *m = g_map; }

void qmc5883l_set_simple_cal(float offX_uT, float offY_uT, float offZ_uT,
                             float scX, float scY, float scZ)
{
  s_offX = offX_uT; s_offY = offY_uT; s_offZ = offZ_uT;
  s_scX = scX; s_scY = scY; s_scZ = scZ;
}

void qmc5883l_set_magneto_cal(const float b_uT[3], const float Ainv[3][3], bool enable)
{
  if (b_uT) {
    MAG_B[0] = b_uT[0];
    MAG_B[1] = b_uT[1];
    MAG_B[2] = b_uT[2];
  }
  if (Ainv) {
    for (int r = 0; r < 3; r++)
      for (int c = 0; c < 3; c++)
        MAG_AINV[r][c] = Ainv[r][c];
  }
  USE_MAGNETO = enable;
}

void qmc5883l_apply_magneto_cal(float mx_raw_uT, float my_raw_uT, float mz_raw_uT,
                               float* mx_cal, float* my_cal, float* mz_cal)
{
  // h_cal = Ainv * (h - b)
  float x = mx_raw_uT - MAG_B[0];
  float y = my_raw_uT - MAG_B[1];
  float z = mz_raw_uT - MAG_B[2];

  if (mx_cal) *mx_cal = MAG_AINV[0][0]*x + MAG_AINV[0][1]*y + MAG_AINV[0][2]*z;
  if (my_cal) *my_cal = MAG_AINV[1][0]*x + MAG_AINV[1][1]*y + MAG_AINV[1][2]*z;
  if (mz_cal) *mz_cal = MAG_AINV[2][0]*x + MAG_AINV[2][1]*y + MAG_AINV[2][2]*z;
}

bool qmc5883l_mag_was_updated(void)
{
  return g_lastUpdated;
}
