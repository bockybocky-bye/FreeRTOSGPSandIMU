#include "hmc5883l.h"
#include <Wire.h>
#include <string.h>
#include <math.h>

// -------------------- I2C address --------------------
static uint8_t HMC_ADDR = 0x1E;

// -------------------- registers --------------------
#define HMC_REG_CONFIG_A   0x00
#define HMC_REG_CONFIG_B   0x01
#define HMC_REG_MODE       0x02
#define HMC_REG_DATA_START 0x03
#define HMC_REG_STATUS     0x09

// STATUS bits
// bit0=RDY, bit1=LOCK
#define HMC_STATUS_RDY     0x01
#define HMC_STATUS_LOCK    0x02

// MODE bits
// 00=Continuous, 01=Single, 10/11=Idle
#define HMC_MODE_CONT      0x00
#define HMC_MODE_SINGLE    0x01
#define HMC_MODE_IDLE      0x03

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

// axis map
static axis_map3_t g_map = {0,1,2, +1,+1,+1};

// last state
static Hmc5883lData g_last;
static bool g_lastUpdated = false;

// current config
static hmc_gain_t g_gain = HMC_GAIN_1_3GA;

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
// Datasheet typical LSB/Gauss per gain:
// 0.88:1370, 1.3:1090, 1.9:820, 2.5:660, 4.0:440, 4.7:390, 5.6:330, 8.1:230
// 1 Gauss = 100 uT
static inline float raw_to_uT(int16_t raw, hmc_gain_t gain)
{
  float lsb_per_gauss = 1090.0f;
  switch (gain) {
    case HMC_GAIN_0_88GA: lsb_per_gauss = 1370.0f; break;
    case HMC_GAIN_1_3GA:  lsb_per_gauss = 1090.0f; break;
    case HMC_GAIN_1_9GA:  lsb_per_gauss = 820.0f;  break;
    case HMC_GAIN_2_5GA:  lsb_per_gauss = 660.0f;  break;
    case HMC_GAIN_4_0GA:  lsb_per_gauss = 440.0f;  break;
    case HMC_GAIN_4_7GA:  lsb_per_gauss = 390.0f;  break;
    case HMC_GAIN_5_6GA:  lsb_per_gauss = 330.0f;  break;
    case HMC_GAIN_8_1GA:  lsb_per_gauss = 230.0f;  break;
    default: lsb_per_gauss = 1090.0f; break;
  }
  return ((float)raw / lsb_per_gauss) * 100.0f; // uT
}

// -------------------- public API --------------------
bool hmc5883l_init(uint8_t i2c_addr)
{
  HMC_ADDR = i2c_addr;
  Wire.setClock(400000);

  Wire.beginTransmission(HMC_ADDR);
  if (Wire.endTransmission() != 0) return false;

  // default: AVG=8, RATE=75Hz, normal measurement
  // CRA: [7:5]=AVG, [4:2]=RATE, [1:0]=MEAS(00 normal)
  // avg=8 -> 3, rate=75 -> 6 => (3<<5)|(6<<2)=0x78
  // gain default 1.3Ga -> CRB (1<<5)=0x20
  // mode continuous -> 0x00
  bool ok = hmc5883l_config(HMC_AVG_8, HMC_RATE_75HZ, HMC_GAIN_1_3GA, true);

  memset(&g_last, 0, sizeof(g_last));
  g_lastUpdated = false;
  return ok;
}

bool hmc5883l_config(hmc_avg_t avg, hmc_rate_t rate, hmc_gain_t gain, bool continuous)
{
  g_gain = gain;

  uint8_t cra = ((uint8_t)avg << 5) | ((uint8_t)rate << 2) | 0x00; // normal measurement
  uint8_t crb = ((uint8_t)gain << 5);                               // gain bits
  uint8_t mode = continuous ? HMC_MODE_CONT : HMC_MODE_IDLE;

  i2cWriteByte(HMC_ADDR, HMC_REG_CONFIG_A, cra);
  i2cWriteByte(HMC_ADDR, HMC_REG_CONFIG_B, crb);
  i2cWriteByte(HMC_ADDR, HMC_REG_MODE, mode);
  delay(6);

  // sanity read status
  uint8_t st = 0;
  if (!i2cReadBytes(HMC_ADDR, HMC_REG_STATUS, 1, &st)) return false;
  return true;
}

bool hmc5883l_dataReady()
{
  uint8_t st = 0;
  if (!i2cReadBytes(HMC_ADDR, HMC_REG_STATUS, 1, &st)) return false;
  return (st & HMC_STATUS_RDY) != 0;
}

bool hmc5883l_read_mag_raw(int16_t* mx, int16_t* my, int16_t* mz)
{
  uint8_t st = 0;
  if (!i2cReadBytes(HMC_ADDR, HMC_REG_STATUS, 1, &st)) return false;
  if (!(st & HMC_STATUS_RDY)) return false;  // no new data

  uint8_t b[6] = {0};
  if (!i2cReadBytes(HMC_ADDR, HMC_REG_DATA_START, 6, b)) return false;

  // HMC order: X, Z, Y (big-endian)
  int16_t x = (int16_t)((b[0] << 8) | b[1]);
  int16_t z = (int16_t)((b[2] << 8) | b[3]);
  int16_t y = (int16_t)((b[4] << 8) | b[5]);

  if (mx) *mx = x;
  if (my) *my = y;
  if (mz) *mz = z;
  return true;
}

bool hmc5883l_read_mag_uT(float* mx_uT, float* my_uT, float* mz_uT)
{
  Hmc5883lData d;
  if (!hmc5883l_read(&d)) return false;
  if (mx_uT) *mx_uT = d.mx;
  if (my_uT) *my_uT = d.my;
  if (mz_uT) *mz_uT = d.mz;
  return true;
}

bool hmc5883l_read(Hmc5883lData* out)
{
  if (!out) return false;

  // start with last (เหมือน qmc)
  *out = g_last;

  uint8_t st = 0;
  if (!i2cReadBytes(HMC_ADDR, HMC_REG_STATUS, 1, &st)) {
    g_lastUpdated = false;
    return false;
  }

  bool drdy = (st & HMC_STATUS_RDY) != 0;
  bool lock = (st & HMC_STATUS_LOCK) != 0;

  out->data_ready = drdy ? 1 : 0;
  out->lock       = lock ? 1 : 0;

  if (!drdy) {
    out->valid = 0;
    g_lastUpdated = false;
    return false;
  }

  uint8_t b[6] = {0};
  if (!i2cReadBytes(HMC_ADDR, HMC_REG_DATA_START, 6, b)) {
    out->valid = 0;
    g_lastUpdated = false;
    return false;
  }

  int16_t x = (int16_t)((b[0] << 8) | b[1]);
  int16_t z = (int16_t)((b[2] << 8) | b[3]);
  int16_t y = (int16_t)((b[4] << 8) | b[5]);

  out->mx_raw = x;
  out->my_raw = y;
  out->mz_raw = z;

  // raw -> uT
  float mx_uT = raw_to_uT(x, g_gain);
  float my_uT = raw_to_uT(y, g_gain);
  float mz_uT = raw_to_uT(z, g_gain);

  // simple offset/scale
  mx_uT = (mx_uT - s_offX) * s_scX;
  my_uT = (my_uT - s_offY) * s_scY;
  mz_uT = (mz_uT - s_offZ) * s_scZ;

  // Magneto Ainv,b (optional)
  if (USE_MAGNETO) {
    float cx, cy, cz;
    hmc5883l_apply_magneto_cal(mx_uT, my_uT, mz_uT, &cx, &cy, &cz);
    mx_uT = cx; my_uT = cy; mz_uT = cz;
  }

  // alignment map (เหมือนตัวอื่น)
  apply_axis_map3(&g_map, &mx_uT, &my_uT, &mz_uT);

  out->mx = mx_uT;
  out->my = my_uT;
  out->mz = mz_uT;

  out->valid = 1;

  // save
  g_last = *out;
  g_lastUpdated = true;
  return true;
}

bool hmc5883l_mag_was_updated(void)
{
  return g_lastUpdated;
}

// ---------- Calibration setters ----------
void hmc5883l_set_axis_map(axis_map3_t m){ g_map = m; }
void hmc5883l_get_axis_map(axis_map3_t* m){ if (m) *m = g_map; }

void hmc5883l_set_simple_cal(float offX_uT, float offY_uT, float offZ_uT,
                             float scX, float scY, float scZ)
{
  s_offX = offX_uT; s_offY = offY_uT; s_offZ = offZ_uT;
  s_scX = scX; s_scY = scY; s_scZ = scZ;
}

void hmc5883l_set_magneto_cal(const float b_uT[3], const float Ainv[3][3], bool enable)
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

void hmc5883l_apply_magneto_cal(float mx_raw_uT, float my_raw_uT, float mz_raw_uT,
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
