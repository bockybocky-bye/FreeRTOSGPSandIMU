#include "imu9250.h"
#include <Wire.h>
#include <math.h>
#include <string.h>

// -------------------- I2C addresses --------------------
#define MPU9250_ADDR  0x68
#define AK8963_ADDR   0x0C


// -------------------- MPU-9250 registers --------------------
#define MPU9250_PWR_MGMT_1    0x6B
#define MPU9250_CONFIG        0x1A
#define MPU9250_GYRO_CONFIG   0x1B
#define MPU9250_ACCEL_CONFIG  0x1C
#define MPU9250_ACCEL_CONFIG2 0x1D
#define MPU9250_INT_PIN_CFG   0x37
#define MPU9250_USER_CTRL 0x6A

#define MPU9250_ACCEL_XOUT_H  0x3B

// -------------------- AK8963 registers --------------------
#define AK8963_ST1   0x02
#define AK8963_HXL   0x03
#define AK8963_CNTL1 0x0A
#define AK8963_ASAX  0x10

// -------------------- mag calibration (ปรับเองทีหลัง) --------------------
static float magOffsetX = 0.0f;
static float magOffsetY = 0.0f;
static float magOffsetZ = 0.0f;

static float magScaleX  = 1.0f;
static float magScaleY  = 1.0f;
static float magScaleZ  = 1.0f;


// ----- NEW: accel & gyro bias -----
static float accelBiasX = 0.0f;
static float accelBiasY = 0.0f;
static float accelBiasZ = 0.0f;  // ควรใกล้ -g หรือ +g แล้วแต่ orientation


static float accelScaleX = 1.0f;
static float accelScaleY = 1.0f;
static float accelScaleZ = 1.0f;


static float gyroBiasX  = -0.047896f;  // [rad/s]
static float gyroBiasY  = -0.059386f;
static float gyroBiasZ  =  0.003476f;


// ค่าเก็บไว้ล่าสุด (ถ้า mag ยังไม่ ready จะใช้ค่าก่อนหน้า)
static Imu9250Data g_lastData;

static bool g_lastMagUpdated = false;   // บอกว่า "รอบล่าสุดอ่าน mag ใหม่ได้ไหม"

static float magAdjX = 1.0f, magAdjY = 1.0f, magAdjZ = 1.0f;

// 16-bit sensitivity 
static const float MAG_UT_PER_LSB = 0.15f;  // 16-bit: 0.15 µT/LSB (AK8963)

static float rpZeroRollDeg  = -0.987f;
static float rpZeroPitchDeg = -0.800f;


// ===================== Magneto 1.2 calibration params =====================
// ✅ ใส่ค่าจากหน้าจอ Magneto 1.2 ตรง "Combined bias (b)" (3 ค่า)
static const float MAG_B[3] = {
  -32.668990f,  36.659508f,  36.107776f
};

// ✅ ใส่ค่าจากหน้าจอ Magneto 1.2 ตรง "Correction ... (A^-1)" (3x3)
static const float MAG_AINV[3][3] = {
  { 1.072879f, -0.003218f, 0.037015f },
  { -0.003218f,  0.962937f,  0.104665f },
  {  0.037015f,  0.104665f,  0.988078f }
};

// เปิด/ปิดการใช้ Magneto calibration ในงานจริง
static const bool USE_MAGNETO_CAL = true;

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

    // ใช้ repeated-start เพื่อความชัวร์กับอุปกรณ์ I2C หลายตัว
    uint8_t err = Wire.endTransmission(false);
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


// -------------------- init MPU9250 --------------------
static void initMPU9250()
{
    // wake up
    i2cWriteByte(MPU9250_ADDR, MPU9250_PWR_MGMT_1, 0x00);
    delay(100);

    // low-pass filter
    i2cWriteByte(MPU9250_ADDR, MPU9250_CONFIG, 0x03);       // ~44 Hz

    // gyro ±500 dps → 65.5 LSB/dps (เหมือนโค้ด mpu6050 เดิม)
    i2cWriteByte(MPU9250_ADDR, MPU9250_GYRO_CONFIG, 0x08);  // FS_SEL=1

    // accel ±8 g → 4096 LSB/g
    i2cWriteByte(MPU9250_ADDR, MPU9250_ACCEL_CONFIG, 0x10); // AFS_SEL=2

    // accel DLPF
    i2cWriteByte(MPU9250_ADDR, MPU9250_ACCEL_CONFIG2, 0x03);

    // ปิด I2C master mode เผื่อค้าง
    i2cWriteByte(MPU9250_ADDR, MPU9250_USER_CTRL, 0x00);
    delay(10);

    // เปิด I2C bypass เพื่อให้ MCU คุยกับ AK8963 ได้ตรง ๆ
    i2cWriteByte(MPU9250_ADDR, MPU9250_INT_PIN_CFG, 0x02);

    delay(10);
}

// -------------------- init AK8963 (mag) --------------------
static void initAK8963()
{
    // power down
    i2cWriteByte(AK8963_ADDR, AK8963_CNTL1, 0x00);
    delay(10);

    // enter Fuse ROM access mode
    i2cWriteByte(AK8963_ADDR, AK8963_CNTL1, 0x0F);
    delay(10);

    // read ASA (factory sensitivity adjustment)
    uint8_t asa[3] = {0};
    if (i2cReadBytes(AK8963_ADDR, AK8963_ASAX, 3, asa)) {
        magAdjX = ((asa[0] - 128) / 256.0f) + 1.0f;
        magAdjY = ((asa[1] - 128) / 256.0f) + 1.0f;
        magAdjZ = ((asa[2] - 128) / 256.0f) + 1.0f;
    }

    // power down
    i2cWriteByte(AK8963_ADDR, AK8963_CNTL1, 0x00);
    delay(10);
    // 16-bit output, continuous mode 2 (100 Hz)
    // [bit4:5]=01 (16-bit), [bit0:3]=0110 (cont.2) => 0x16
    i2cWriteByte(AK8963_ADDR, AK8963_CNTL1, 0x16);
    delay(10);
    Serial.print("AK8963 ASA adj = ");
    Serial.print(magAdjX, 4); Serial.print(", ");
    Serial.print(magAdjY, 4); Serial.print(", ");
    Serial.println(magAdjZ, 4);
}

// -------------------- read accel + gyro --------------------
static void readAccelGyro(Imu9250Data &out)
{
    uint8_t buf[14];
    if (!i2cReadBytes(MPU9250_ADDR, MPU9250_ACCEL_XOUT_H, 14, buf)) {
        // อ่านไม่ได้ → ไม่เปลี่ยนค่า (กันค่าหลุด)
        return;
    }
    int16_t ax_raw = (int16_t)(buf[0]  << 8 | buf[1]);
    int16_t ay_raw = (int16_t)(buf[2]  << 8 | buf[3]);
    int16_t az_raw = (int16_t)(buf[4]  << 8 | buf[5]);
    // int16_t temp_raw = (int16_t)(buf[6]  << 8 | buf[7]);
    int16_t gx_raw = (int16_t)(buf[8]  << 8 | buf[9]);
    int16_t gy_raw = (int16_t)(buf[10] << 8 | buf[11]);
    int16_t gz_raw = (int16_t)(buf[12] << 8 | buf[13]);

    // Accel: ±8g → 4096 LSB/g → แปลงเป็น m/s^2
    const float g = 9.80665f;
    float ax_g = (float)ax_raw / 4096.0f;
    float ay_g = (float)ay_raw / 4096.0f;
    float az_g = (float)az_raw / 4096.0f;


    // NEW: ลบ bias แก้ “เลื่อนศูนย์”
    out.ax = (ax_g * g - accelBiasX) * accelScaleX;
    out.ay = (ay_g * g - accelBiasY) * accelScaleY;
    out.az = (az_g * g - accelBiasZ) * accelScaleZ;

    // Gyro: ±500 dps → 65.5 LSB/dps → แปลงเป็น rad/s
    float gx_dps = (float)gx_raw / 65.5f;
    float gy_dps = (float)gy_raw / 65.5f;
    float gz_dps = (float)gz_raw / 65.5f;

    const float DEG2RAD = PI / 180.0f;

    // NEW: ลบ bias
    out.gx = gx_dps * DEG2RAD - gyroBiasX;
    out.gy = gy_dps * DEG2RAD - gyroBiasY;
    out.gz = gz_dps * DEG2RAD - gyroBiasZ;
}

bool imu9250_read_accel_g_raw(float *ax_g, float *ay_g, float *az_g)
{
    uint8_t buf[14];
    if (!i2cReadBytes(MPU9250_ADDR, MPU9250_ACCEL_XOUT_H, 14, buf)) {
        return false;
    }

    int16_t ax_raw = (int16_t)(buf[0] << 8 | buf[1]);
    int16_t ay_raw = (int16_t)(buf[2] << 8 | buf[3]);
    int16_t az_raw = (int16_t)(buf[4] << 8 | buf[5]);

    // ±8g => 4096 LSB/g (ตามที่คุณตั้งไว้)
    *ax_g = (float)ax_raw / 4096.0f;
    *ay_g = (float)ay_raw / 4096.0f;
    *az_g = (float)az_raw / 4096.0f;

    return true;
}

bool imu9250_read_gyro_rad_raw(float *gx, float *gy, float *gz)
{
    uint8_t buf[14];
    if (!i2cReadBytes(MPU9250_ADDR, MPU9250_ACCEL_XOUT_H, 14, buf)) {
        return false;
    }

    int16_t gx_raw = (int16_t)(buf[8]  << 8 | buf[9]);
    int16_t gy_raw = (int16_t)(buf[10] << 8 | buf[11]);
    int16_t gz_raw = (int16_t)(buf[12] << 8 | buf[13]);

    // ±500 dps => 65.5 LSB/dps
    const float GYRO_LSB = 65.5f;
    const float DEG2RAD = PI / 180.0f;

    float gx_dps = (float)gx_raw / GYRO_LSB;
    float gy_dps = (float)gy_raw / GYRO_LSB;
    float gz_dps = (float)gz_raw / GYRO_LSB;

    *gx = gx_dps * DEG2RAD;
    *gy = gy_dps * DEG2RAD;
    *gz = gz_dps * DEG2RAD;

    return true;
}


// -------------------- read magnetometer --------------------
static bool readMag(Imu9250Data &out)
{
    uint8_t b[8] = {0};
    if (!i2cReadBytes(AK8963_ADDR, AK8963_ST1, 8, b)) return false;

    if (!(b[0] & 0x01)) return false;  // no new data
    if (b[7] & 0x08) return false;     // overflow

    int16_t mx_raw = (int16_t)((b[2] << 8) | b[1]);
    int16_t my_raw = (int16_t)((b[4] << 8) | b[3]);
    int16_t mz_raw = (int16_t)((b[6] << 8) | b[5]);

    // 1) counts -> µT (16-bit) + ASA
    float mx_uT = (float)mx_raw * MAG_UT_PER_LSB * magAdjX;
    float my_uT = (float)my_raw * MAG_UT_PER_LSB * magAdjY;
    float mz_uT = (float)mz_raw * MAG_UT_PER_LSB * magAdjZ;

    // 2) ใช้งานจริง: apply Magneto calibration (Ainv, b)
    if (USE_MAGNETO_CAL) {
        float cx, cy, cz;
        imu9250_apply_magneto_cal(mx_uT, my_uT, mz_uT, &cx, &cy, &cz);
        out.mx = cx;
        out.my = cy;
        out.mz = cz;
    } else {
        // ถ้าปิด Magneto: ส่งดิบเป็น µT ไปก่อน
        out.mx = mx_uT;
        out.my = my_uT;
        out.mz = mz_uT;
    }
    return true;
}


bool imu9250_read_mag_raw(int16_t *mx, int16_t *my, int16_t *mz)
{
    uint8_t b[8] = {0};
    if (!i2cReadBytes(AK8963_ADDR, AK8963_ST1, 8, b)) return false;
    if (!(b[0] & 0x01)) return false;
    if (b[7] & 0x08) return false;

    *mx = (int16_t)((b[2] << 8) | b[1]);
    *my = (int16_t)((b[4] << 8) | b[3]);
    *mz = (int16_t)((b[6] << 8) | b[5]);
    return true;
}

bool imu9250_read_mag_uT(float *mx_uT, float *my_uT, float *mz_uT)
{
    uint8_t b[8] = {0};
    if (!i2cReadBytes(AK8963_ADDR, AK8963_ST1, 8, b)) return false;
    if (!(b[0] & 0x01)) return false;   // no new data
    if (b[7] & 0x08) return false;      // overflow

    int16_t mx_raw = (int16_t)((b[2] << 8) | b[1]);
    int16_t my_raw = (int16_t)((b[4] << 8) | b[3]);
    int16_t mz_raw = (int16_t)((b[6] << 8) | b[5]);

    // counts -> µT (16-bit) + ASA adjustment
    *mx_uT = (float)mx_raw * MAG_UT_PER_LSB * magAdjX;
    *my_uT = (float)my_raw * MAG_UT_PER_LSB * magAdjY;
    *mz_uT = (float)mz_raw * MAG_UT_PER_LSB * magAdjZ;

    return true;
}

void imu9250_apply_magneto_cal(float mx_raw_uT, float my_raw_uT, float mz_raw_uT,
                               float *mx_cal, float *my_cal, float *mz_cal)
{
    // h_cal = Ainv * (h - b)
    float x = mx_raw_uT - MAG_B[0];
    float y = my_raw_uT - MAG_B[1];
    float z = mz_raw_uT - MAG_B[2];

    *mx_cal = MAG_AINV[0][0]*x + MAG_AINV[0][1]*y + MAG_AINV[0][2]*z;
    *my_cal = MAG_AINV[1][0]*x + MAG_AINV[1][1]*y + MAG_AINV[1][2]*z;
    *mz_cal = MAG_AINV[2][0]*x + MAG_AINV[2][1]*y + MAG_AINV[2][2]*z;
}



// -------------------- compute angles (roll, pitch, yaw) --------------------
static void computeAngles(Imu9250Data &out)
{
    // ใช้ accel หา roll/pitch
    float ax = out.ax;
    float ay = out.ay;
    float az = out.az;

    // แปลงกลับเป็น g ชั่วคราว (เพราะสูตรเดิมใช้ g)
    const float g = 9.80665f;
    float ax_g = ax / g;
    float ay_g = ay / g;
    float az_g = az / g;

    float roll  = atan2( ay_g, sqrt(ax_g * ax_g + az_g * az_g) );
    float pitch = -atan2( ax_g, sqrt(ay_g * ay_g + az_g * az_g) );

    out.roll_deg  = roll  * 180.0f / PI;
    out.pitch_deg = pitch * 180.0f / PI;

    // tilt-compensated mag
    float mx = out.mx;
    float my = out.my;
    float mz = out.mz;

    //normalize ให้ขนาดไม่มีผล
    float n = sqrtf(mx*mx + my*my + mz*mz);
    if (n > 1e-6f) {
    mx /= n; my /= n; mz /= n;
    }

    // ชดเชย pitch ก่อน
    float mx2 = mx * cos(pitch) + mz * sin(pitch);
    float my2 = mx * sin(roll) * sin(pitch) + my * cos(roll) - mz * sin(roll) * cos(pitch);

    // ได้ yaw_deg จาก mag แล้ว (0..360)
    static const float DECLINATION_DEG = -0.6862f;  // Bangkok area (W = negative)
    
    float yaw = atan2(-my2, mx2);
    float yaw_deg = yaw * 180.0f / PI;
    yaw_deg += DECLINATION_DEG;
    if (yaw_deg < 0.0f) yaw_deg += 360.0f;
    else if (yaw_deg >= 360.0f) yaw_deg -= 360.0f;

    out.yaw_deg = yaw_deg;
    out.roll_deg  -= rpZeroRollDeg;
    out.pitch_deg -= rpZeroPitchDeg;
}

// -------------------- public API --------------------
void imu9250_init()
{

    Wire.setClock(400000);

    initMPU9250();
    initAK8963();

    // clear data
    memset(&g_lastData, 0, sizeof(g_lastData));
    g_lastMagUpdated = false;
}

bool imu9250_read(Imu9250Data &out)
{
    out = g_lastData;

    readAccelGyro(out);

    g_lastMagUpdated = readMag(out);   // ✅ ได้/ไม่ได้

    //ตอนจะใช้อันอื่นค่อยปิด
    /*if (g_lastMagUpdated) {
    computeAngles(out);   // จะคำนวณ roll/pitch/yaw_deg ให้
    }
    */
    apply_axis_map3(&out.ax, &out.ay, &out.az);
    apply_axis_map3(&out.gx, &out.gy, &out.gz);
    apply_axis_map3(&out.mx, &out.my, &out.mz);  
    g_lastData = out;

    return g_lastMagUpdated;
}

void imu9250_calibrate_gyro(int samples)
{
    // ต้องตรงกับ setting ของคุณ: ±500 dps => 65.5 LSB/dps
    const float GYRO_LSB = 65.5f;
    const float DEG2RAD = PI / 180.0f;

    double gx_sum = 0, gy_sum = 0, gz_sum = 0;
    int good = 0;

    // flush/warmup เล็กน้อย
    for (int i = 0; i < 100; i++) { delay(5); }

    for (int i = 0; i < samples; i++) {
        uint8_t buf[14];
        if (!i2cReadBytes(MPU9250_ADDR, MPU9250_ACCEL_XOUT_H, 14, buf)) {
            delay(5);
            continue;
        }

        int16_t gx_raw = (int16_t)(buf[8]  << 8 | buf[9]);
        int16_t gy_raw = (int16_t)(buf[10] << 8 | buf[11]);
        int16_t gz_raw = (int16_t)(buf[12] << 8 | buf[13]);

        float gx = (gx_raw / GYRO_LSB) * DEG2RAD;
        float gy = (gy_raw / GYRO_LSB) * DEG2RAD;
        float gz = (gz_raw / GYRO_LSB) * DEG2RAD;

        // กันหลุด: ถ้ามีการขยับแรง ๆ ให้ข้าม sample นั้น
        // (threshold ~ 30 deg/s)
        const float TH = 30.0f * DEG2RAD;
        if (fabsf(gx) > TH || fabsf(gy) > TH || fabsf(gz) > TH) {
            delay(5);
            continue;
        }

        gx_sum += gx; gy_sum += gy; gz_sum += gz;
        good++;

        delay(5); // ~200Hz/5ms (ปรับได้)
    }

    if (good < 50) {
        Serial.println("Gyro calib failed: too few valid samples (sensor moved?)");
        return;
    }

    gyroBiasX = (float)(gx_sum / good);
    gyroBiasY = (float)(gy_sum / good);
    gyroBiasZ = (float)(gz_sum / good);

    Serial.println("Gyro bias calibrated!");
    Serial.print("gyroBias [rad/s] = ");
    Serial.print(gyroBiasX, 6); Serial.print(", ");
    Serial.print(gyroBiasY, 6); Serial.print(", ");
    Serial.println(gyroBiasZ, 6);
    Serial.print("samples used = ");
    Serial.println(good);
}

void imu9250_calibrate_gyro_accel(int samples)
{
    // scale เดิม: accel ±8g => 4096 LSB/g, gyro ±500 dps => 65.5 LSB/dps
    const float g0 = 9.80665f;
    const float ACC_LSB = 4096.0f; // ±8g
    const float GYRO_LSB = 65.5f;  // ±500 dps
    const float DEG2RAD = PI / 180.0f;

    double ax_sum = 0, ay_sum = 0, az_sum = 0;
    double gx_sum = 0, gy_sum = 0, gz_sum = 0;

    int good = 0;

    for (int i = 0; i < samples; i++)
    {
        uint8_t buf[14];
        if (!i2cReadBytes(MPU9250_ADDR, MPU9250_ACCEL_XOUT_H, 14, buf)) {
            delay(5);
            continue;
        }
        int16_t ax_raw = (int16_t)(buf[0]  << 8 | buf[1]);
        int16_t ay_raw = (int16_t)(buf[2]  << 8 | buf[3]);
        int16_t az_raw = (int16_t)(buf[4]  << 8 | buf[5]);

        int16_t gx_raw = (int16_t)(buf[8]  << 8 | buf[9]);
        int16_t gy_raw = (int16_t)(buf[10] << 8 | buf[11]);
        int16_t gz_raw = (int16_t)(buf[12] << 8 | buf[13]);

        // accel -> m/s^2
        ax_sum += ((double)ax_raw / ACC_LSB) * g0;
        ay_sum += ((double)ay_raw / ACC_LSB) * g0;
        az_sum += ((double)az_raw / ACC_LSB) * g0;

        // gyro -> rad/s
        gx_sum += ((double)gx_raw / GYRO_LSB) * DEG2RAD;
        gy_sum += ((double)gy_raw / GYRO_LSB) * DEG2RAD;
        gz_sum += ((double)gz_raw / GYRO_LSB) * DEG2RAD;

        good++;
        delay(5);
    }

    if (good < 10){
        Serial.println("Calib failed: too few valid samples");
        return;
    }

    double ax_mean = (ax_sum / good);
    double ay_mean = (ay_sum / good);
    double az_mean = (az_sum / good);

    double gx_mean = (gx_sum / good);
    double gy_mean = (gy_sum / good);
    double gz_mean = (gz_sum / good);


    // gyro bias = mean
    gyroBiasX = (float)gx_mean;
    gyroBiasY = (float)gy_mean;
    gyroBiasZ = (float)gz_mean;

    // accel bias: หาแนว gravity จาก mean แล้วเอา "ส่วนที่เกิน g" ออก
    float norm = sqrtf(ax_mean*ax_mean + ay_mean*ay_mean + az_mean*az_mean);
    if (norm < 1e-3f) norm = 1.0f;

    float ux = ax_mean / norm;
    float uy = ay_mean / norm;
    float uz = az_mean / norm;

    // expected gravity vector = g0 * u
    accelBiasX = ax_mean - g0 * ux;
    accelBiasY = ay_mean - g0 * uy;
    accelBiasZ = az_mean - g0 * uz;


    Serial.println("IMU9250 calib done.");
    Serial.print("accelBias [m/s^2] = ");
    Serial.print(accelBiasX); Serial.print(", ");
    Serial.print(accelBiasY); Serial.print(", ");
    Serial.println(accelBiasZ);

    Serial.print("gyroBias [rad/s] = ");
    Serial.print(gyroBiasX); Serial.print(", ");
    Serial.print(gyroBiasY); Serial.print(", ");
    Serial.println(gyroBiasZ);
}

void imu9250_collect_mag_minmax(int samples,
                                float &mx_min, float &mx_max,
                                float &my_min, float &my_max,
                                float &mz_min, float &mz_max)
{
    mx_min = my_min = mz_min =  1e9;
    mx_max = my_max = mz_max = -1e9;

    Imu9250Data d;
    int got = 0;

    while (got < samples)
    {
        imu9250_read(d);

        if (!g_lastMagUpdated){
            // รอบนี้ไม่มี mag ใหม่จริงๆ
            delay(5);
            continue;
        }

        // อัปเดต min/max เฉพาะตอนมี sample ใหม่
        if (d.mx < mx_min) mx_min = d.mx;
        if (d.mx > mx_max) mx_max = d.mx;

        if (d.my < my_min) my_min = d.my;
        if (d.my > my_max) my_max = d.my;

        if (d.mz < mz_min) mz_min = d.mz;
        if (d.mz > mz_max) mz_max = d.mz;

        got++;

        if ((got % 100) == 0) {
            Serial.print("mag calib collected = ");
            Serial.println(got);
        }
        // debug
        //Serial.print("mag sample "); Serial.print(got);
        //Serial.print(" | mx="); Serial.print(d.mx);
        //Serial.print(" my="); Serial.print(d.my);
        //Serial.print(" mz="); Serial.println(d.mz);

        delay(20);
    }

    Serial.print("mx_min="); Serial.print(mx_min);
    Serial.print(" mx_max="); Serial.println(mx_max);
    Serial.print("my_min="); Serial.print(my_min);
    Serial.print(" my_max="); Serial.println(my_max);
    Serial.print("mz_min="); Serial.print(mz_min);
    Serial.print(" mz_max="); Serial.println(mz_max);
}


void imu9250_compute_mag_calib(float mx_min, float mx_max,
                               float my_min, float my_max,
                               float mz_min, float mz_max)
{
    magOffsetX = (mx_max + mx_min) * 0.5f;
    magOffsetY = (my_max + my_min) * 0.5f;
    magOffsetZ = (mz_max + mz_min) * 0.5f;

    float mx_range = (mx_max - mx_min) * 0.5f;
    float my_range = (my_max - my_min) * 0.5f;
    float mz_range = (mz_max - mz_min) * 0.5f;

    Serial.print("range X = "); Serial.println(mx_range);
    Serial.print("range Y = "); Serial.println(my_range);
    Serial.print("range Z = "); Serial.println(mz_range);

    // ป้องกันหาร 0
    if (mx_range < 1e-3f || my_range < 1e-3f || mz_range < 1e-3f) {
        Serial.println("WARNING: mag axis range too small! calib may be invalid.");
    }

    float avg = (mx_range + my_range + mz_range) / 3.0f;

    // ถ้าแกนไหน range เล็กเกิน ให้ไม่ scale แกนนั้นก่อน (=1.0f)
    magScaleX = (mx_range < 1e-3f) ? 1.0f : (avg / mx_range);
    magScaleY = (my_range < 1e-3f) ? 1.0f : (avg / my_range);
    magScaleZ = (mz_range < 1e-3f) ? 1.0f : (avg / mz_range);

    Serial.println("Mag calib:");
    Serial.print("offset = ");
    Serial.print(magOffsetX); Serial.print(", ");
    Serial.print(magOffsetY); Serial.print(", ");
    Serial.println(magOffsetZ);

    Serial.print("scale  = ");
    Serial.print(magScaleX); Serial.print(", ");
    Serial.print(magScaleY); Serial.print(", ");
    Serial.println(magScaleZ);
}

void imu9250_set_calibration(
  float axb, float ayb, float azb,
  float gxb, float gyb, float gzb,
  float mox, float moy, float moz,
  float msx, float msy, float msz)
{
  accelBiasX = axb; accelBiasY = ayb; accelBiasZ = azb;
  gyroBiasX  = gxb; gyroBiasY  = gyb; gyroBiasZ  = gzb;
  magOffsetX = mox; magOffsetY = moy; magOffsetZ = moz;
  magScaleX  = msx; magScaleY  = msy; magScaleZ  = msz;
}

void imu9250_set_accel_calibration(float axb_mps2, float ayb_mps2, float azb_mps2,
                                   float asx, float asy, float asz)
{
    accelBiasX = axb_mps2;
    accelBiasY = ayb_mps2;
    accelBiasZ = azb_mps2;

    accelScaleX = asx;
    accelScaleY = asy;
    accelScaleZ = asz;
}

void imu9250_set_rp_zero(float roll_zero_deg, float pitch_zero_deg)
{
    rpZeroRollDeg  = roll_zero_deg;
    rpZeroPitchDeg = pitch_zero_deg;
}

void imu9250_get_rp_zero(float *roll_zero_deg, float *pitch_zero_deg)
{
    if (roll_zero_deg)  *roll_zero_deg  = rpZeroRollDeg;
    if (pitch_zero_deg) *pitch_zero_deg = rpZeroPitchDeg;
}

bool imu9250_mag_was_updated(void)
{
    return g_lastMagUpdated;
}
static axis_map3_t g_map = { 0,1,2, +1,+1,+1 }; // default = identity

void imu9250_set_axis_map(axis_map3_t m){ g_map = m; }
void imu9250_get_axis_map(axis_map3_t *m){ if(m) *m = g_map; }

static inline void apply_axis_map3(float *x, float *y, float *z)
{
  float s[3] = {*x, *y, *z};
  float bx = (float)g_map.sx * s[g_map.ix];
  float by = (float)g_map.sy * s[g_map.iy];
  float bz = (float)g_map.sz * s[g_map.iz];
  *x = bx; *y = by; *z = bz;
}