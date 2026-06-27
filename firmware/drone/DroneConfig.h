#ifndef DRONECONFIG_H
#define DRONECONFIG_H

#include <Arduino.h>
#include <WiFiUdp.h>
#define DispCommPackets false   // 顯示通訊封包

#define M1_CH 0
#define M2_CH 1
#define M3_CH 2
#define M4_CH 3
#define GY91_SCK  22
#define GY91_SDA  21
#define GY91_CS_IMU 27
#define GY91_CS_BARO 17

#define MPU_INT_PIN 23
#define MOTOR1_GPIO 18      // M1: 左前 (CCW)  
#define MOTOR2_GPIO 19      // M2: 右前 (CW)
#define MOTOR3_GPIO 4       // M3: 右後 (CCW)
#define MOTOR4_GPIO 5       // M4: 左後 (CW)  
#define VOLTAGE_PIN 35      // 電壓分壓接腳 
#define LED_GPIO 2
#define HEAD_LED_R 26
#define HEAD_LED_G 14
#define HEAD_LED_B 2  //16
#define BATTERY_PIN 25      // 原TUNING_PIN,短路到 GND 啟動自動調優，懸空或高電位則鎖定 Offset
                            // pull high開機檢查 high 4S電池,low 3S電池 
#define BARO_SDA 32         // BMP280 I2C
#define BARO_SCL 33         // BMP280 I2C

// 定義 MTF-02P 使用的 UART 腳位
#define MTF_RX_PIN 16
#define MTF_TX_PIN 17

#define PWM_FREQ 400
#define PWM_RESOLUTION 14
#define PWM_MIN_DUTY 6554   // 1000us / 2500us * 16384 = 6554
#define PWM_MAX_DUTY 13107  // 2000us / 2500us * 16384 = 13107
#define MAX_THROTTLE 1000
#define SAFETY_MODE true    //true 限制最大油門為 SAFETY_Mx_VAL, 室外設為 false
#define SAFETY_Mx_VAL 850   //限定m1.m2,m3,m4 油門最大值,該值要< SOFT_THROTTLE_LIMI
#define START_THROTTLE_7inches 380.0f   // dmp mod3 下原為380.0f
#define START_THROTTLE_5inches 190;//245.0f   // dmp mod3 下原為380.0f  , 懸停約為265-275之間
#define MAX_LOG_1 1300

#define LowVoltThreshold 14.5f // 4S 低電壓警示門檻
#define MICOLINK_MSG_HEAD 0xEF
#define MICOLINK_MAX_PAYLOAD_LEN 64

#define WipedOutFLASH false     // WipedOutFLASH? wiped out parameter "drone_cfg" in flash : -

const int droneRxPort = 2345;    // 飛機自己開 2345 大門聽遙控器
const int joystickRxPort = 5432; // 遙控器開 5432 大門聽狀態
IPAddress remoteIP;              // 自動學習手機/遙控器的 IP
uint16_t remotePort;             // 自動學習手機/遙控器的 Port

// ================== 2. 結構定義 (Structures) ==================
// 1. 原始感測器讀數 (RAW)
// 用途：存放感測器最原始的數據，供 Raw Data 模式、校準或異常對比使用。
struct SensorRaw {
    volatile float ax = 0.0f; // 加速度計 X 軸原始數據
    volatile float ay = 0.0f; // 加速度計 Y 軸原始數據
    volatile float az = 0.0f; // 加速度計 Z 軸原始數據
    volatile float gx = 0.0f; // 陀螺儀 X 軸原始數據
    volatile float gy = 0.0f; // 陀螺儀 Y 軸原始數據
    volatile float gz = 0.0f; // 陀螺儀 Z 軸原始數據
};

// 2. 飛行狀態 (FlightState)
// 用途：PID 控制迴圈的唯一真理來源，無論來源是 DMP 還是 Raw 融合，最終都寫入這裡。
struct FlightState {
    // 1. 當前姿態數據
    volatile float smooth_p_global = 0.0f;   // 最終 Pitch 角度 (抬頭為正)
    volatile float smooth_r_global = 0.0f;   // 最終 Roll 角度 (右傾為正)
    volatile float gz_global       = 0.0f;   // 最終 Yaw 角速度 (右旋為正)

    // 2. 遙控器目標指令
    volatile float target_pitch = 0.0f;      // 遙控器目標俯仰角
    volatile float target_roll  = 0.0f;      // 遙控器目標橫滾角
    volatile float target_yaw   = 0.0f;      // 遙控器目標偏航角速度
    volatile float pos_hold_pitch= 0.0f;      // 定點補償量   
    volatile float pos_hold_roll= 0.0f;      // 定點補償量

    // 3. 最終M1-M4動力輸出
    volatile int m1_val = 0, m2_val = 0, m3_val = 0, m4_val = 0;

    // 4. 油門動力與狀態控制
    volatile int   current_throttle = 0;     // 當前油門輸入值
    volatile bool  throttle_armed   = false; // 馬達解鎖狀態
    volatile bool  is_flying        = false; // 飛行偵測旗標

    // 5. MTF-02P
    float raw_roll;  // 搖桿原始數值
    float raw_pitch; // 搖桿原始數值
    bool pos_hold_active            = false; // 當前是否處於定點模式
};

// 3. 系統電壓與環境狀態 (SystemInfo)
// 用途：存放系統隨時間變化的動態參數，用於補償計算。
struct SystemInfo {
    volatile float current_vbat = 16.8f;     // 當前電池電壓(預設值 4S)
    float vComp    = 1.0f;                   // P/R 軸電壓動力補償因子
    float vYawComp = 1.0f;                   // Yaw 軸電壓補償因子
};

// 4. 系統狀態與模式旗標 (SystemState)
// 用途：存放開機即確定的系統配置，屬於「靜態配置」或「模式切換」。
struct SystemState {
    volatile bool isDevMode             = false;    // isDevMode? OTA and webserial : normal mode
    volatile bool g_auto_tuning_enabled = false;    // Bit 0 ? 開啟 : 關閉 
    volatile bool g_esc_calib_mode      = false;    // Bit 1 ? 電調校正 : -
    volatile bool g_debug_enabled       = false;    // Bit 2: 是否啟用序列埠數據輸出
    volatile bool g_motor_test_on       = false;    // Bit 3 ? 馬達順序測試 : -
    volatile bool useDefaultPid         = false;    // Bit 4 ? 預設PID : Flash PID
    volatile bool isRawData1000         = false;    // Bit 8 ? Raw 1000Hz : DMP 200Hz
    volatile bool is7Inches             = false;    // Bit 9 ? 7吋槳 : 5吋槳
    volatile bool isWifiMode            = false;    // Bit 10 ? WiFi : ESP-NOW
    // 設備狀態
    volatile bool hasBmpxxx             = false;    // hasBmpxxx? 有氣壓計:無氣壓計
    volatile bool Use4sBattery          = true;     // Use4sBattery=BATTERY_PIN 25 open為 hight, 接Gnd為low, Use4sBattery? 4S:3S
    volatile bool isAltOn               = false;
    volatile bool isPosOn               = false;
};

// --- 5. 任務句柄管理 (Task Handles) ---
struct TaskContext {
    TaskHandle_t imuTaskHandle           = NULL; // PID 控制核心任務
    TaskHandle_t teleTaskHandle          = NULL; // 遙控數據回傳任務
    TaskHandle_t smoothTaskHandle        = NULL; // 油門平滑處理任務
    TaskHandle_t safetyTaskHandle        = NULL; // 斷線安全檢查任務
    TaskHandle_t monitorTaskHandle       = NULL; // 序列埠監控任務
    TaskHandle_t checkBootIntoOtaHandle  = NULL; // 系統模式切換監控任務
    TaskHandle_t blackboxTaskHandle      = NULL; // 黑盒子記錄任務
    TaskHandle_t motorsTaskHandle        = NULL; // 用於通知馬達任務
    TaskHandle_t altitudetaskHandle      = NULL; // 氣壓計高度任務 (新增以補齊您列出的)
    TaskHandle_t laserTaskHandle         = NULL; // MTF-02P光流
};

struct TuningParams {
    float adjOffsets[3]; 
    float reserved[4];
};

// 強制 1 byte 對齊，避免編譯器自動補位 (Padding)
struct __attribute__((packed)) FlightParams {
    float pitch[3];
    float roll[3];
    float yaw[3];
    float offsets[3];
    float lpf_freq;
    float max_angle;
    float expo;
    float throttle_mid;
    float adjVGain;
    float sys_status;
    float setHeight;       // 定高高度 米, 預設最低1.1
    float reserved;
};

struct __attribute__((packed)) ControlPacket {
    uint8_t  header;    // 0xAA
    uint8_t  throttle;
    uint8_t  yaw;
    uint8_t  pitch;
    uint8_t  roll;
    uint8_t  checksum;
};

struct __attribute__((packed)) ConfigPacket {
    uint8_t  header;    // 0xCC
    uint8_t  cmd;       // 0x6c 或 0x6a
    int16_t  params[20]; // 40 bytes 的參數資料
    uint8_t  checksum;
};

// 最終的共用定義
union DronePacket {
    uint8_t raw[43];             // 總長度 43 bytes
    ControlPacket ctrl;          // 當它是 0xAA 封包時 (只會用到前 6 bytes)
    ConfigPacket config;         // 當它是 0xCC 封包時
};

struct PID {
    float kp, ki, kd;
    float prev_error;
    float integral;
    float d_lpf;
    float last_total_out;
    float filtered_derivative;
};

struct FlightLog {
    int16_t thr;
    int16_t fxH;            // 定高時補償油門
    int16_t erH;            // 到定高差多少 公尺*100
    int16_t p, r, y;
    int16_t m1, m2, m3, m4;
    int16_t gz, ap, ar;
    int16_t altP, altI, altD, kp;
    int16_t azR, conf, f2;
    int8_t  altOn;          // 記錄定高時狀態  0,1,2; 1是定高作業中
    bool isArmed;
    bool pos_hold_active        = false; // 當前是否處於定點模式
    uint8_t flow_quality        = 0;     // 光流質量 
    int16_t pos_hold_pitch      = 0;
    int16_t pos_hold_roll       = 0;
    volatile int16_t vertical_velocity = 0; //  垂直速度
};

// BMP388 氣壓計的專用結構
struct BMP_Data {
    float filtered_alt; // 濾波後高度 (m)
    float velocity;     // 垂直速度 (cm/s)
    bool  is_ready;     // 硬體狀態
};

struct __attribute__((packed)) MTF02P_Data{
    // 硬體狀態 (放入結構體內，方便全局判斷)
    bool            is_connected=false;    // 模組通訊狀態
    volatile bool new_pos_flag = false;     // 給定點用
    volatile bool new_alt_flag = false; // 給定高用
    volatile float vertical_velocity = 0.0f; //  垂直速度    
    // 基本測距數據
    volatile uint32_t        distance=0;        // mm
    uint8_t         strength=0;        // 訊號強度
    uint8_t         tof_status=0;      // ToF 狀態
    
    // 光流數據
    int16_t         flow_vel_x=0;      // X軸速度
    int16_t         flow_vel_y=0;      // Y軸速度

    // 在實務飛行中，我們通常以 150 作為分水嶺：
    // < 50 (危險區)：這是「失鎖」狀態，光流數據極不可靠，絕對不能啟用定點功能，否則飛機會瘋狂亂竄。
    // 50 ~ 100 (警示區)：這代表環境特徵偏弱（可能是光線太暗、地面紋理太單調、或是飛得太高導致紋理模糊）。在這個區間，定點效果會變得很差，容易「飄移」。
    // 100 ~ 149 (穩定區)
    // > 150 (安全區/高信心)：「八九成把握」。此時地面紋理清晰，光流解析器已經穩穩咬住地面特徵，可以放心地開啟定點功能。
    uint8_t         flow_quality=0;    // 光流品質 (非常重要，低於一定值則建議切換模式)
    
    // 時間戳記
    uint32_t        last_update_ms=0;  // 用於判斷資料是否「過期」(Timeout)
};

// don't modify any component in this struct
struct __attribute__((packed)) MICOLINK_MSG {
    uint8_t head;           // 0xef
    uint8_t dev_id;         // 0x0f
    uint8_t sys_id;         // 0x00
    uint8_t msg_id;         // 0x51
    uint8_t seq;            // 0-0xff
    uint8_t len;            // 0x14
    uint8_t payload[20]; // MICOLINK_MAX_PAYLOAD_LEN
    uint8_t checksum;
    //uint8_t status;
    //uint8_t payload_cnt;
};
// don't modify any component in this struct
struct __attribute__((packed)) MICOLINK_PAYLOAD_RANGE_SENSOR {
    uint32_t system_time;   // 0-3      ms
    uint32_t distance;      // 4-7      mm , 最小值為2, 0 代表數據不可用
    uint8_t  strength;      // 8
    uint8_t  precision;     // 9
    uint8_t  status;        // 10       1 代表測距數據可用
    uint8_t  reserved;      // 11
    int16_t  flow_vel_x;    // 12-13    cm/s@1m, 實際速度(cm/s)=光流速度*高度(m)
    int16_t  flow_vel_y;    // 14-15    cm/s@1m, 實際速度(cm/s)=光流速度*高度(m)
    uint8_t  flow_quality;  // 16       0-255, 愈大有表可信度愈高
    uint8_t  flow_status;   // 17       1 代表光流數據可用
    uint16_t reserved2;     // 18-19
};

// 7吋機 - Raw Data 模式 imu 200Hz, motors 1000Hz(PID版本)
// const FlightParams PRESET_7INCH_RAW = {
//     {0.55f, 0.60f, 0.35f}, 
//     {0.50f, 0.60f, 0.38f}, 
//     {1.00f, 0.10f, 0.05f}, // Pitch, Roll, Yaw PID
//     {1.00f,-1.33f, 3.90f},                                 // Pitch, Roll, Yaw Offsets
//     13.0f, 10.0f, 0.70f, 0.35f, 1.02f, 0.0f, 1.1f, 0.0f    // LPF_freq, max_angle, expo, throttle_mid, adjVGain, sys_status, reserved
// };
// 7吋機 - Raw Data 模式 imu 500Hz, motors 1000Hz(PID版本)
// const FlightParams PRESET_7INCH_RAW = {
//     {0.55f, 0.33f, 0.48f}, 
//     {0.50f, 0.35f, 0.52f}, 
//     {0.40f, 0.05f, 0.05f}, // Pitch, Roll, Yaw PID
//     {-1.55f,-1.73f, 3.90f},                                 // Pitch, Roll, Yaw Offsets
//     13.0f, 10.0f, 0.70f, 0.35f, 1.02f, 0.0f, 1.1f, 0.0f     // LPF_freq, max_angle, expo, throttle_mid, adjVGain, sys_status, reserved
// };
// 7吋機 - Raw Data 模式 imu 1000Hz, motors 1000Hz(PID版本)
const FlightParams PRESET_7INCH_RAW = {
    {0.48f, 0.30f, 0.38f}, 
    {0.42f, 0.32f, 0.40f}, 
    {0.85f, 0.15f, 0.01f}, // Pitch, Roll, Yaw PID
    {-0.25f,-2.33f, 3.90f},                                 // Pitch, Roll, Yaw Offsets
    15.0f, 20.0f, 0.20f, 0.52f, 1.02f, 0.0f, 1.1f, 0.0f     // LPF_freq, max_angle, expo, throttle_mid, adjVGain, sys_status, reserved
};

// 7吋機 - DMP 模式  imu 200Hz, motors 200Hz
const FlightParams PRESET_7INCH_DMP = {
    {1.00f, 0.55f, 0.28f}, 
    {0.90f, 0.55f, 0.35f}, 
    {0.90f, 0.08f, 0.05f}, // Pitch, Roll, Yaw PID
    {1.50f,-0.83f, 3.90f},                                 // Pitch, Roll, Yaw Offsets
    13.0f, 10.0f, 0.70f, 0.35f, 1.02f, 0.0f, 1.1f, 0.0f    // LPF_freq, max_angle, expo, throttle_mid, adjVGain, sys_status, reserved
};

// 5吋機 - raw data 
const FlightParams PRESET_5INCH_DEFAULT = {
    {0.48f, 0.40f, 0.16f}, 
    {0.42f, 0.20f, 0.12f}, 
    {0.45f, 0.05f, 0.02f}, // Pitch, Roll, Yaw PID
    {0.85f, 0.85f, 3.90f},                                 // Pitch, Roll, Yaw Offsets
    23.0f, 25.0f, 0.90f, 0.37f, 1.02f, 0.0f, 1.1f, 0.0f    // LPF_freq, max_angle, expo, throttle_mid, adjVGain, sys_status, reserved
};

// ================== 3. 全域變數的「外部宣告」(extern) ==================
// 這樣做是為了讓之後拆出去的 .ino 或 .cpp 檔案知道這些變數存在於 Main.ino
extern SystemInfo  sys;
extern SensorRaw   raw;
extern FlightState flight;
extern SystemState sysState;
extern TaskContext tasks;
extern FlightParams activeConfig;
extern TuningParams tuningConfig;
extern WiFiUDP udp;
extern float ground_pressure;
//extern int AltHz;
//extern volatile int alt_count;
extern TaskHandle_t altitudetaskHandle;
class Adafruit_BMP3XX;
extern Adafruit_BMP3XX bmp; // 宣告為全域以便在各檔案使用
extern volatile float filtered_altitude;
extern MTF02P_Data mtfData;
extern BMP_Data bmpData;
extern struct MICOLINK_MSG globalMsg;
extern PID pid_pos_roll;
extern PID pid_pos_pitch;

// 來自 Sensors_IMU.ino
void IRAM_ATTR DmpDataReady();
void calibrateMpuLevel();
void Altitude_Task(void* arg);
void collisionProtection();

// 來自 Motor_Control.ino
void outputMotorMixing(float p, float r, float y, float thr);
void set_motor_pwm(int m1, int m2, int m3, int m4);
void esc_arm();

// 來自 PID_Control.ino
float update_pid(PID* pid, float error, float dt, float throttle, float max_step);
void reset_pid_all();
void reset_pid_for_takeoff();

// 來自 Comm_System.ino
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len);
void sendToRemote(uint8_t *data, int len);
void unifiedPacketHandler(const uint8_t *incomingData, int len, const uint8_t *mac= nullptr);

#endif