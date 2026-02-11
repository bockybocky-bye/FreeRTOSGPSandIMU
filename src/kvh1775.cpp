#include "kvh1775.h"

// -------------------- Config & Constants --------------------
#define KVH_BAUDRATE 115200

// Header ของ KVH: FE 81 FF 57
const uint8_t HEADER_BYTE_1 = 0xFE;
const uint8_t HEADER_BYTE_2 = 0x81;
const uint8_t HEADER_BYTE_3 = 0xFF;
const uint8_t HEADER_BYTE_4 = 0x57;

// -------------------- Internal Variables --------------------
static HardwareSerial* _kvhSerial = NULL;

// ตัวแปร Cache สำหรับเก็บค่า Mag และ Temp ที่ส่งมาทีละรอบ
static float _cacheMagX = 0.0f;
static float _cacheMagY = 0.0f;
static float _cacheMagZ = 0.0f;
static float _cacheTemp = 0.0f;

// --- Calibration Variables (Gyro/Accel) ---
static float _gyroBiasX = 0.0f;
static float _gyroBiasY = 0.0f;
static float _gyroBiasZ = 0.0f;

static float _accelBiasX = 0.0f;
static float _accelBiasY = 0.0f;
static float _accelBiasZ = 0.0f;

// --- Calibration Variables (Magnetometer) ---
static bool  _useMagCalib = true; // จะเริ่มใช้ต่อเมื่อมีการ set ค่าเข้ามา
static float _magBias[3] = {-2.172488f, 0.009188f, -17.63961f};      // Hard Iron (Offset)

// Soft Iron Matrix (Scale & Skew) - เริ่มต้นเป็น Identity Matrix (คูณ 1 ไม่เปลี่ยนค่า)
static float _magMatrix[3][3] = {
  {1.549389f, -0.024860f, 0.300692f},
  {-0.024860f, 1.677775f, 0.102315f},
  {0.300692f, 0.102315f, 1.146855f}
};




// ข้อมูลล่าสุด
static KVH1775Data _lastData;

// -------------------- Helper Functions --------------------

// แปลง Big Endian Hex (KVH) -> Float (Little Endian ESP32)
static float hexToFloat(uint32_t hexValue) {
    uint32_t swapped = __builtin_bswap32(hexValue);
    float f;
    memcpy(&f, &swapped, 4);
    return f;
}

// -------------------- Public API Implementation --------------------

void kvh1775_init(HardwareSerial* serialPort, int rx_pin, int tx_pin) {
    _kvhSerial = serialPort;
    _kvhSerial->begin(KVH_BAUDRATE, SERIAL_8N1, rx_pin, tx_pin);
    
    // เคลียร์ค่าเริ่มต้น
    memset(&_lastData, 0, sizeof(_lastData));
    
    // Reset Biases
    _gyroBiasX = 0.0f; _gyroBiasY = 0.0f; _gyroBiasZ = 0.0f;
    _accelBiasX = 0.0f; _accelBiasY = 0.0f; _accelBiasZ = 0.0f;
    
    // Reset Mag Calib
    _useMagCalib = false;
    for(int i=0; i<3; i++) _magBias[i] = 0.0f;
    _magMatrix[0][0] = 1.0f; _magMatrix[0][1] = 0.0f; _magMatrix[0][2] = 0.0f;
    _magMatrix[1][0] = 0.0f; _magMatrix[1][1] = 1.0f; _magMatrix[1][2] = 0.0f;
    _magMatrix[2][0] = 0.0f; _magMatrix[2][1] = 0.0f; _magMatrix[2][2] = 1.0f;
}

void kvh1775_set_bias(float gx_bias, float gy_bias, float gz_bias, 
                      float ax_bias, float ay_bias, float az_bias) {
    _gyroBiasX = gx_bias;
    _gyroBiasY = gy_bias;
    _gyroBiasZ = gz_bias;
    _accelBiasX = ax_bias;
    _accelBiasY = ay_bias;
    _accelBiasZ = az_bias;
}

// ฟังก์ชันตั้งค่า Mag Calib (Hard Iron + Soft Iron)
void kvh1775_set_mag_calib(const float bias[3], const float matrix[3][3]) {
    // Copy Bias
    for(int i=0; i<3; i++) _magBias[i] = bias[i];
    
    // Copy Matrix
    for(int i=0; i<3; i++) {
        for(int j=0; j<3; j++) {
            _magMatrix[i][j] = matrix[i][j];
        }
    }
    _useMagCalib = true; // เปิดใช้งานการคำนวณทันที
}

void kvh1775_enable_mag_calib(bool enable) {
    _useMagCalib = enable;
}

// [เพิ่มใหม่] implementation ของ get_bias
void kvh1775_get_bias(float* gx, float* gy, float* gz, float* ax, float* ay, float* az) {
    if (gx) *gx = _gyroBiasX;
    if (gy) *gy = _gyroBiasY;
    if (gz) *gz = _gyroBiasZ;
    if (ax) *ax = _accelBiasX;
    if (ay) *ay = _accelBiasY;
    if (az) *az = _accelBiasZ;
}

bool kvh1775_read(KVH1775Data &out) {
    if (!_kvhSerial) return false;

    // แพ็กเกจขนาด 38 bytes (Header 4 + Data 28 + Footer 6)
    if (_kvhSerial->available() >= 38) {
        
        // 1. ตรวจสอบ Header Byte แรก
        // ถ้าไม่ใช่ HEADER_BYTE_1 ฟังก์ชัน read() จะดึงมันทิ้งไป
        // ทำให้รอบหน้าเราจะขยับไปเช็ค byte ถัดไปโดยอัตโนมัติ (Sliding window)
        if (_kvhSerial->read() == HEADER_BYTE_1) {
            uint8_t head[3];
            _kvhSerial->readBytes(head, 3);
            
            if (head[0] == HEADER_BYTE_2 && head[1] == HEADER_BYTE_3 && head[2] == HEADER_BYTE_4) {
                
                // 2. อ่านข้อมูลดิบ 28 bytes (7 floats)
                uint32_t rawData[7]; 
                _kvhSerial->readBytes((char*)rawData, 28);
                
                // 3. อ่าน Footer 6 bytes
                uint8_t footer[6]; 
                _kvhSerial->readBytes(footer, 6);

                // 4. แปลงค่า Gyro & Accel
                float gx_raw = hexToFloat(rawData[0]);
                float gy_raw = hexToFloat(rawData[1]);
                float gz_raw = hexToFloat(rawData[2]);
                
                float ax_raw = hexToFloat(rawData[3]);
                float ay_raw = hexToFloat(rawData[4]);
                float az_raw = hexToFloat(rawData[5]);

                // 5. จัดการ Multiplexed Data (Temp/Mag)
                float extraVal = hexToFloat(rawData[6]);
                uint8_t counter = footer[1]; 
                int seq = counter % 4; 

                if (seq == 0) _cacheTemp = extraVal;
                else if (seq == 1) _cacheMagX = extraVal;
                else if (seq == 2) _cacheMagY = extraVal;
                else if (seq == 3) _cacheMagZ = extraVal;
                

                // 6. ใส่ค่าลงใน Struct
                
                // --- Gyro / Accel (Apply Bias) ---
                out.gx = gx_raw - _gyroBiasX;
                out.gy = gy_raw - _gyroBiasY;
                out.gz = gz_raw - _gyroBiasZ;

                // ค่ามาตรฐาน Gravity = 9.80665 m/s^2
                const float G_TO_MPS2 = 9.80665f;
                // ลบ Bias (หน่วย g) ก่อน แล้วค่อยคูณแปลงเป็น m/s^2
                out.ax = (ax_raw - _accelBiasX) * G_TO_MPS2;
                out.ay = (ay_raw - _accelBiasY) * G_TO_MPS2;
                out.az = (az_raw - _accelBiasZ) * G_TO_MPS2;
                
                out.temp = _cacheTemp;

                // --- Magnetometer (Apply Calibration) ---
                // แปลง Gauss -> uT ก่อนคำนวณ (*100)
                float mx_uT = _cacheMagX * 100.0f;
                float my_uT = _cacheMagY * 100.0f;
                float mz_uT = _cacheMagZ * 100.0f;

                if (_useMagCalib) {
                    // สูตร: Corrected = SoftIronMatrix * (Raw - HardIronBias)
                    
                    // 1. ลบ Hard Iron Bias
                    float tmpX = mx_uT - _magBias[0];
                    float tmpY = my_uT - _magBias[1];
                    float tmpZ = mz_uT - _magBias[2];

                    // 2. คูณ Soft Iron Matrix
                    out.mx = _magMatrix[0][0]*tmpX + _magMatrix[0][1]*tmpY + _magMatrix[0][2]*tmpZ;
                    out.my = _magMatrix[1][0]*tmpX + _magMatrix[1][1]*tmpY + _magMatrix[1][2]*tmpZ;
                    out.mz = _magMatrix[2][0]*tmpX + _magMatrix[2][1]*tmpY + _magMatrix[2][2]*tmpZ;
                } else {
                    // ถ้าไม่ Calib ก็ส่งค่าดิบหน่วย uT
                    out.mx = mx_uT;
                    out.my = my_uT;
                    out.mz = mz_uT;
                }


                // อัปเดต Global last data
                _lastData = out;
                
                return true; // อ่านสำเร็จ
            }
        }
    }
    return false; // ยังไม่มีข้อมูลใหม่ หรือ Header ไม่ตรง
}

void kvh1775_calibrate_gyro(int samples) {
    if (!_kvhSerial) return;

    Serial.println("Starting Gyro Calibration... Keep sensor still!");
    
    // ตั้ง Bias เป็น 0 ชั่วคราว เพื่ออ่านค่าดิบ
    _gyroBiasX = 0; _gyroBiasY = 0; _gyroBiasZ = 0;
    
    double gx_sum = 0, gy_sum = 0, gz_sum = 0;
    int count = 0;

    // เคลียร์ Buffer ที่ค้างอยู่
    while(_kvhSerial->available()) _kvhSerial->read();

    while (count < samples) {
        KVH1775Data data;
        // เรียก read() 
        if (kvh1775_read(data)) {
            gx_sum += data.gx; 
            gy_sum += data.gy;
            gz_sum += data.gz;
            
            count++;
            if (count % 10 == 0) Serial.print("."); // แสดงสถานะ
            delay(2);
        }
    }
    Serial.println();

    // หาค่าเฉลี่ย
    _gyroBiasX = (float)(gx_sum / count);
    _gyroBiasY = (float)(gy_sum / count);
    _gyroBiasZ = (float)(gz_sum / count);

    Serial.println("Calibration Done.");
    Serial.printf("New Gyro Bias: X=%.4f Y=%.4f Z=%.4f\n", _gyroBiasX, _gyroBiasY, _gyroBiasZ);
}