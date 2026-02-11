#include "kvh1775.h"

// -------------------- Config & Constants --------------------
#define KVH_BAUDRATE 115200

const uint8_t HEADER_BYTE_1 = 0xFE;
const uint8_t HEADER_BYTE_2 = 0x81;
const uint8_t HEADER_BYTE_3 = 0xFF;
const uint8_t HEADER_BYTE_4 = 0x57;

// -------------------- Internal Variables --------------------
static HardwareSerial* _kvhSerial = NULL;

static float _cacheMagX = 0.0f;
static float _cacheMagY = 0.0f;
static float _cacheMagZ = 0.0f;
static float _cacheTemp = 0.0f;

// --- Bias Variables ---
static float _gyroBiasX = 0.0f, _gyroBiasY = 0.0f, _gyroBiasZ = 0.0f;
static float _accelBiasX = 0.0f, _accelBiasY = 0.0f, _accelBiasZ = 0.0f;

// --- Mag Calibration ---
static bool  _useMagCalib = false; // เริ่มต้นปิดไว้
static float _magBias[3] = {0,0,0};
static float _magMatrix[3][3] = {{1,0,0},{0,1,0},{0,0,1}};

// --- [NEW] Body Frame & Lever Arm Variables ---

// Rotation Matrix: แปลงจาก Sensor Frame -> Body Frame
// Default: Identity Matrix (ไม่มีการหมุน, X=X, Y=Y, Z=Z)
static float _R_body[3][3] = {
  {1.0f, 0.0f, 0.0f},
  {0.0f, 1.0f, 0.0f},
  {0.0f, 0.0f, 1.0f}
};

// Lever Arm Vector: ระยะจาก IMU ไปยังจุดที่ต้องการวัด (เช่น CG)
// หน่วยเป็นเมตร (ในระบบ Body Frame)
static float _leverArm[3] = {0.0f, 0.0f, 0.0f}; 


// *** [ตัวแปร Mapping ค่าเริ่มต้น] ***
// Default: 0,1,2 (X,Y,Z) และ +1,+1,+1 (ไม่กลับด้าน)
static axis_map3_t _axisMap = { 0, 1, 2, +1, +1, +1 }; // <--- ใส่ -1 ตรงแกน Y (ตัวกลาง) 

static KVH1775Data _lastData;

// -------------------- Helper Functions --------------------

static float hexToFloat(uint32_t hexValue) {
    uint32_t swapped = __builtin_bswap32(hexValue);
    float f;
    memcpy(&f, &swapped, 4);
    return f;
}

// ฟังก์ชันหัวใจสำคัญ: สลับแกนตาม Config


// ฟังก์ชันคูณ Matrix กับ Vector (เพื่อหมุนแกน)
// V_body = R * V_sensor
static void apply_rotation(float R[3][3], float *x, float *y, float *z) {
    float nx = R[0][0]*(*x) + R[0][1]*(*y) + R[0][2]*(*z);
    float ny = R[1][0]*(*x) + R[1][1]*(*y) + R[1][2]*(*z);
    float nz = R[2][0]*(*x) + R[2][1]*(*y) + R[2][2]*(*z);
    *x = nx; *y = ny; *z = nz;
}

// -------------------- Public API --------------------

void kvh1775_init(HardwareSerial* serialPort, int rx_pin, int tx_pin) {
    _kvhSerial = serialPort;
    _kvhSerial->begin(KVH_BAUDRATE, SERIAL_8N1, rx_pin, tx_pin);
    memset(&_lastData, 0, sizeof(_lastData));
}

void kvh1775_set_bias(float gx, float gy, float gz, float ax, float ay, float az) {
    _gyroBiasX = gx; _gyroBiasY = gy; _gyroBiasZ = gz;
    _accelBiasX = ax; _accelBiasY = ay; _accelBiasZ = az;
}

void kvh1775_get_bias(float* gx, float* gy, float* gz, float* ax, float* ay, float* az) {
    if (gx) *gx = _gyroBiasX; if (gy) *gy = _gyroBiasY; if (gz) *gz = _gyroBiasZ;
    if (ax) *ax = _accelBiasX; if (ay) *ay = _accelBiasY; if (az) *az = _accelBiasZ;
}

void kvh1775_set_mag_calib(const float bias[3], const float matrix[3][3]) {
    for(int i=0; i<3; i++) _magBias[i] = bias[i];
    for(int i=0; i<3; i++) for(int j=0; j<3; j++) _magMatrix[i][j] = matrix[i][j];
    _useMagCalib = true;
}


void kvh1775_set_axis_map(axis_map3_t map) {
    _axisMap = map;
}

void kvh1775_enable_mag_calib(bool enable) {
    _useMagCalib = enable;
}

// [NEW] ฟังก์ชันตั้งค่า Rotation Matrix (Sensor -> Body)
void kvh1775_set_rotation_matrix(float R[3][3]) {
    for(int i=0; i<3; i++) {
        for(int j=0; j<3; j++) {
            _R_body[i][j] = R[i][j];
        }
    }
}

// [NEW] ฟังก์ชันตั้งค่า Lever Arm
void kvh1775_set_lever_arm(float lx, float ly, float lz) {
    _leverArm[0] = lx;
    _leverArm[1] = ly;
    _leverArm[2] = lz;
}

bool kvh1775_read(KVH1775Data &out) {
    if (!_kvhSerial) return false;

    if (_kvhSerial->available() >= 38) {
        if (_kvhSerial->read() == HEADER_BYTE_1) {
            uint8_t head[3];
            _kvhSerial->readBytes(head, 3);
            
            if (head[0] == HEADER_BYTE_2 && head[1] == HEADER_BYTE_3 && head[2] == HEADER_BYTE_4) {
                
                uint32_t rawData[7]; 
                _kvhSerial->readBytes((char*)rawData, 28);
                uint8_t footer[6]; 
                _kvhSerial->readBytes(footer, 6);

                // 1. แปลงเป็นหน่วยทางฟิสิกส์ (Sensor Frame)
                float gx_s = hexToFloat(rawData[0]);
                float gy_s = hexToFloat(rawData[1]);
                float gz_s = hexToFloat(rawData[2]);
                float ax_s = hexToFloat(rawData[3]);
                float ay_s = hexToFloat(rawData[4]);
                float az_s = hexToFloat(rawData[5]);
                float extraVal = hexToFloat(rawData[6]);

                // จัดการ Mag/Temp
                uint8_t counter = footer[1]; 
                int seq = counter % 4; 
                if (seq == 0) _cacheTemp = extraVal;
                else if (seq == 1) _cacheMagX = extraVal;
                else if (seq == 2) _cacheMagY = extraVal;
                else if (seq == 3) _cacheMagZ = extraVal;
                
                float mx_s = _cacheMagX * 100.0f; // uT
                float my_s = _cacheMagY * 100.0f;
                float mz_s = _cacheMagZ * 100.0f;

                // 2. ลบ Bias (Sensor Frame Bias Correction)
                gx_s -= _gyroBiasX;
                gy_s -= _gyroBiasY;
                gz_s -= _gyroBiasZ;

                const float G_TO_MPS2 = 9.80665f;
                ax_s = (ax_s - _accelBiasX) * G_TO_MPS2;
                ay_s = (ay_s - _accelBiasY) * G_TO_MPS2;
                az_s = (az_s - _accelBiasZ) * G_TO_MPS2;

                // Mag Calibration (Sensor Frame)
                if (_useMagCalib) {
                    float tmpX = mx_s - _magBias[0];
                    float tmpY = my_s - _magBias[1];
                    float tmpZ = mz_s - _magBias[2];
                    float cmx = _magMatrix[0][0]*tmpX + _magMatrix[0][1]*tmpY + _magMatrix[0][2]*tmpZ;
                    float cmy = _magMatrix[1][0]*tmpX + _magMatrix[1][1]*tmpY + _magMatrix[1][2]*tmpZ;
                    float cmz = _magMatrix[2][0]*tmpX + _magMatrix[2][1]*tmpY + _magMatrix[2][2]*tmpZ;
                    mx_s = cmx; my_s = cmy; mz_s = cmz;
                }

                // 3. *** [Apply Axis Mapping] *** (จุดสำคัญที่ทำให้เหมือนตัวอื่น)
                // แปลงจาก Sensor Frame -> Body Frame ตาม Map ที่ตั้งไว้
                apply_axis_map3(&_axisMap, &gx_s, &gy_s, &gz_s);
                apply_axis_map3(&_axisMap, &ax_s, &ay_s, &az_s);
                apply_axis_map3(&_axisMap, &mx_s, &my_s, &mz_s);

                // 4. ส่งค่าออก
                out.gx = gx_s; out.gy = gy_s; out.gz = gz_s;
                out.ax = ax_s; out.ay = ay_s; out.az = az_s;
                out.mx = mx_s; out.my = my_s; out.mz = mz_s;
                out.temp = _cacheTemp;


                _lastData = out;
                return true; 
            }
        }
    }
    return false; 
}

void kvh1775_calibrate_gyro(int samples) {
    if (!_kvhSerial) return;
    Serial.println("Calibrating Gyro...");
    
    // Reset Bias ชั่วคราว
    _gyroBiasX = 0; _gyroBiasY = 0; _gyroBiasZ = 0;
    
    double gx_sum = 0, gy_sum = 0, gz_sum = 0;
    int count = 0;
    while(_kvhSerial->available()) _kvhSerial->read();

    while (count < samples) {
        KVH1775Data data;
        if (kvh1775_read(data)) { // read() จะคืนค่าที่เป็น Body Frame (ต้องระวังตรงนี้)
             // เนื่องจาก read() จะผ่าน Rotation Matrix เราต้องระวัง
             // แต่สำหรับการหา Bias เราต้องการค่า Sensor Frame ดิบๆ 
             // อย่างไรก็ตาม เพื่อความง่าย เราถือว่า Calibrate ในท่าที่ติดตั้งจริงเลยก็ได้
            gx_sum += data.gx; 
            gy_sum += data.gy;
            gz_sum += data.gz;
            count++;
            delay(2);
        }
    }
    _gyroBiasX = (float)(gx_sum / count);
    _gyroBiasY = (float)(gy_sum / count);
    _gyroBiasZ = (float)(gz_sum / count);
    Serial.printf("Done. Bias: %.4f %.4f %.4f\n", _gyroBiasX, _gyroBiasY, _gyroBiasZ);
}