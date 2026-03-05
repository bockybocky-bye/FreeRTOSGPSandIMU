#ifndef IMU_CONFIG_H
#define IMU_CONFIG_H

// ==========================================
// 1. กำหนดประเภทของ IMU
// ==========================================
#define IMU_TYPE_MPU6050 0
#define IMU_TYPE_MPU9250 1
#define IMU_TYPE_KVH1775 2


static const float DECLINATION_DEG = -0.6490f;

// ACC calib (IMU0) IMU9250
static const float ACC0_BX = 0.746057, ACC0_BY = 0.155018f, ACC0_BZ = -2.317970f;
static const float ACC0_SX = 1.003011f, ACC0_SY = 1.002525f, ACC0_SZ = 0.984282f;
static float gyroBiasX_IMU0  = -0.065138f;  // [rad/s]
static float gyroBiasY_IMU0  = -0.055220f;
static float gyroBiasZ_IMU0  =  0.05669f;
// ===================== Magneto 1.2 calibration params =====================
//  ใส่ค่าจากหน้าจอ Magneto 1.2 ตรง "Combined bias (b)" (3 ค่า)
static const float MAG_B[3] = {
  -31.96901f,  40.010620f,  51.380755f
};

//  ใส่ค่าจากหน้าจอ Magneto 1.2 ตรง "Correction ... (A^-1)" (3x3)
static const float MAG_AINV[3][3] = {
  { 1.774751f, -0.034780f, 0.053972f },
  { -0.034780f,  1.640995f,  0.227938f },
  {  0.053972f,  0.227938f,  1.733573f }
};

// ACC calib (IMU1) IMU6050
static const float ACC1_BX = 0.369749f, ACC1_BY = 0.073370f, ACC1_BZ = 0.421640f;
static const float ACC1_SX = 1.000061f, ACC1_SY = 0.999472f, ACC1_SZ = 0.976314f;
static float gyroBiasX_IMU1  = -0.020918f, gyroBiasY_IMU1  = 0.011192f, gyroBiasZ_IMU1  = 0.010069f;

// ACC calib (IMU2) IMU1775
static const float ACC2_BX = -0.02642f, ACC2_BY = -0.00328f, ACC2_BZ = -0.03845f;
static const float GYRO_BX = -0.04f, GYRO_BY = -0.0004f, GYRO_BZ = -0.0004f;

static float _magBias[3] = {-4.521702,2.512510,-0.347855};
static float _magMatrix[3][3] = {{2.254061,-0.079683,0.438615},
                                {-0.079683,2.653432,0.152758},
                                {0.438615,0.152758,1.662342}};


#endif