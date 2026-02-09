#include "imu6050.h"
#include <Wire.h>
#include <math.h>
#include <string.h>

// -------------------- I2C address --------------------
#define MPU6050_ADDR  0x69

// -------------------- registers --------------------
#define MPU6050_PWR_MGMT_1    0x6B
#define MPU6050_CONFIG        0x1A
#define MPU6050_GYRO_CONFIG   0x1B
#define MPU6050_ACCEL_CONFIG  0x1C
#define MPU6050_ACCEL_XOUT_H  0x3B

// -------------------- calibration params --------------------
static float accelBiasX = 0.0f, accelBiasY = 0.0f, accelBiasZ = 0.0f;
static float accelScaleX = 1.0f, accelScaleY = 1.0f, accelScaleZ = 1.0f;

static float gyroBiasX  = -0.021285f, gyroBiasY  = -0.005232f, gyroBiasZ  = 0.005263f;

// axis map (alignment)
static axis_map3_t g_map = { 0,1,2, +1,+1,+1 }; // identity


void imu6050_set_axis_map(axis_map3_t m){ g_map = m; }
void imu6050_get_axis_map(axis_map3_t *m){ if(m) *m = g_map; }

// -------------------- I2C helpers --------------------
static void i2cWriteByte(uint8_t addr, uint8_t reg, uint8_t data)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission();
}

static bool i2cReadBytes(uint8_t addr, uint8_t reg, uint8_t count, uint8_t *dest)
{
  Wire.beginTransmission(addr);
  Wire.write(reg);
  uint8_t err = Wire.endTransmission(false);  // repeated start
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

// -------------------- init --------------------
void imu6050_init()
{
  Wire.setClock(400000);

  // wake up
  i2cWriteByte(MPU6050_ADDR, MPU6050_PWR_MGMT_1, 0x00);
  delay(100);

  // DLPF config (เหมือนสไตล์เดิมของคุณ)
  i2cWriteByte(MPU6050_ADDR, MPU6050_CONFIG, 0x03); // ~44Hz (ขึ้นกับตระกูล/setting)

  // ตั้ง full-scale ให้ “สอดคล้องกับตัวเลขเดิมที่คุณคุ้น”
  // gyro ±500 dps  => 65.5 LSB/dps
  i2cWriteByte(MPU6050_ADDR, MPU6050_GYRO_CONFIG, 0x08);

  // accel ±8g      => 4096 LSB/g
  i2cWriteByte(MPU6050_ADDR, MPU6050_ACCEL_CONFIG, 0x10);
}

// -------------------- setters --------------------
void imu6050_set_accel_calibration(float axb_mps2, float ayb_mps2, float azb_mps2,
                                   float asx, float asy, float asz)
{
  accelBiasX = axb_mps2; accelBiasY = ayb_mps2; accelBiasZ = azb_mps2;
  accelScaleX = asx; accelScaleY = asy; accelScaleZ = asz;
}

void imu6050_set_gyro_bias(float gxb_rads, float gyb_rads, float gzb_rads)
{
  gyroBiasX = gxb_rads; gyroBiasY = gyb_rads; gyroBiasZ = gzb_rads;
}

// -------------------- raw helpers --------------------
bool imu6050_read_accel_g_raw(float *ax_g, float *ay_g, float *az_g)
{
  uint8_t buf[14];
  if (!i2cReadBytes(MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, 14, buf)) return false;

  int16_t ax_raw = (int16_t)(buf[0] << 8 | buf[1]);
  int16_t ay_raw = (int16_t)(buf[2] << 8 | buf[3]);
  int16_t az_raw = (int16_t)(buf[4] << 8 | buf[5]);

  // ±8g => 4096 LSB/g
  *ax_g = (float)ax_raw / 4096.0f;
  *ay_g = (float)ay_raw / 4096.0f;
  *az_g = (float)az_raw / 4096.0f;
  return true;
}

bool imu6050_read_gyro_rad_raw(float *gx, float *gy, float *gz)
{
  uint8_t buf[14];
  if (!i2cReadBytes(MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, 14, buf)) return false;

  int16_t gx_raw = (int16_t)(buf[8]  << 8 | buf[9]);
  int16_t gy_raw = (int16_t)(buf[10] << 8 | buf[11]);
  int16_t gz_raw = (int16_t)(buf[12] << 8 | buf[13]);

  // ±500 dps => 65.5 LSB/dps
  const float GYRO_LSB = 65.5f;
  const float DEG2RAD = (float)M_PI / 180.0f;

  float gx_dps = (float)gx_raw / GYRO_LSB;
  float gy_dps = (float)gy_raw / GYRO_LSB;
  float gz_dps = (float)gz_raw / GYRO_LSB;

  *gx = gx_dps * DEG2RAD;
  *gy = gy_dps * DEG2RAD;
  *gz = gz_dps * DEG2RAD;
  return true;
}

// -------------------- main read --------------------
bool imu6050_read(Imu6050Data &out)
{
    uint8_t buf[14];
    if (!i2cReadBytes(MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, 14, buf)) {
    return false;
    }

    int16_t ax_raw = (int16_t)(buf[0]  << 8 | buf[1]);
    int16_t ay_raw = (int16_t)(buf[2]  << 8 | buf[3]);
    int16_t az_raw = (int16_t)(buf[4]  << 8 | buf[5]);
    int16_t gx_raw = (int16_t)(buf[8]  << 8 | buf[9]);
    int16_t gy_raw = (int16_t)(buf[10] << 8 | buf[11]);
    int16_t gz_raw = (int16_t)(buf[12] << 8 | buf[13]);

    // accel -> m/s^2 (±8g => 4096 LSB/g)
    const float g0 = 9.80665f;
    float ax_g = (float)ax_raw / 4096.0f;
    float ay_g = (float)ay_raw / 4096.0f;
    float az_g = (float)az_raw / 4096.0f;

    out.ax = (ax_g * g0 - accelBiasX) * accelScaleX;
    out.ay = (ay_g * g0 - accelBiasY) * accelScaleY;
    out.az = (az_g * g0 - accelBiasZ) * accelScaleZ;

    // gyro -> rad/s (±500 dps => 65.5 LSB/dps)
    const float DEG2RAD = (float)M_PI / 180.0f;
    float gx_dps = (float)gx_raw / 65.5f;
    float gy_dps = (float)gy_raw / 65.5f;
    float gz_dps = (float)gz_raw / 65.5f;

    out.gx = gx_dps * DEG2RAD - gyroBiasX;
    out.gy = gy_dps * DEG2RAD - gyroBiasY;
    out.gz = gz_dps * DEG2RAD - gyroBiasZ;

  // apply alignment mapping (สำคัญสำหรับเทส multi sensor)
    apply_axis_map3(&g_map, &out.ax, &out.ay, &out.az);
    apply_axis_map3(&g_map, &out.gx, &out.gy, &out.gz);

    return true;
}

void imu6050_get_gyro_bias(float *bx, float *by, float *bz)
{
  if (bx) *bx = gyroBiasX;
  if (by) *by = gyroBiasY;
  if (bz) *bz = gyroBiasZ;
}