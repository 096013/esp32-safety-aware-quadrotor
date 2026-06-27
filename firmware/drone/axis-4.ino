#include "DroneConfig.h"
#include <esp_wifi.h>
#include <WiFi.h>
#include <esp_now.h> // [新增] 引入 ESP-NOW
#include <Wire.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <ESPAsyncWebServer.h>
#include <WebSerial.h>
//#include <Adafruit_BMP280.h>  // 確保引入氣壓計庫
#include <Adafruit_BMP3XX.h>    // bmp 388
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include <nvs_flash.h>

SensorRaw   raw;
FlightState flight;
SystemInfo  sys;
SystemState sysState;
TaskContext tasks;
TuningParams tuningConfig;
FlightParams activeConfig;
MTF02P_Data mtfData;
BMP_Data bmpData = {0.0f, 0.0f, false};
MICOLINK_MSG globalMsg;

static FlightLog blackbox_1[MAX_LOG_1];     // 飛行記錄緩衝區
WiFiUDP udp;
/* ================== PID 核心變數物件 ================== */
PID pid_pitch = {0};
PID pid_roll  = {0};
PID pid_yaw   = {0};

PID pid_pos_roll  = {0.15f, 0.01f, 0.06f};  // 0.14, 0.008, 0.06
PID pid_pos_pitch = {0.15f, 0.01f, 0.06f};

MPU6050 Mpu6050(0x69); // default 0x68, ADO 接 3.3V,強制指定這顆 MPU 走 0x69;氣壓計（0x76）;GY91（0x68)
uint8_t FifoBuffer[64]; 
Quaternion Q;           
VectorFloat Gravity;    
float Ypr[3];           
volatile bool MpuInterrupt = false;

// 宣告一個給 BMP280 專用的新物件，名稱必須與 Wire 不同
TwoWire BmpWire = TwoWire(1); 
//Adafruit_BMP280 bmp(&BmpWire); // 告訴氣壓計去使用這個新的 BmpWire
Adafruit_BMP3XX bmp;   // 告訴氣壓計去使用這個新的 BmpWire


#define VOLT_R_UP   19.7f
#define VOLT_R_DOWN 3.26f
// 計算係數: (19.8 + 3.2) / 3.2 = 7.1875 * 1.027    ; 1.027為實測 esp32 ADC誤差
const float VOLT_FACTOR = ((VOLT_R_UP + VOLT_R_DOWN) / VOLT_R_DOWN) * 1.027f; 
#define MPU_ADDR 0x69

float filter_pitch = 0.0f;     // Raw 模式專用
float filter_roll = 0.0f;      // Raw 模式專用

volatile bool emergencyStop = false;  // 緊急停止旗標
volatile bool is_link_up = false; // 連線狀態旗標，預設為斷線

bool isMtfConnected = false;    // MTF-02P 光流 

float gyro_p_bias = 0.0f; // Pitch 軸修正偏移量
float gyro_r_bias = 0.0f; // Roll 軸修正偏移量

// --- 自動調優控制變數 ---
// 定高控制變數
//float alt_KP = 2.5f;                 // 定高 P 項 (高度差轉油門的比例)

float target_altitude = 1.1f; // 目標設定"定高高度 "
float alt_kp = 4.5f;         // 高度 PID 的 P 值，請根據飛機動力調整
float alt_ki = 0.002f;
float alt_kd = 9.0f;       // 微分項：負責阻尼與預判
float alt_velocity = 0.0f; // 垂直速度
volatile bool isAltChange = false; // 使用 volatile 確保跨 Task 存取安全
// --- [新增同步橋樑] ---
portMUX_TYPE myMutex = portMUX_INITIALIZER_UNLOCKED;
volatile float p_sync = 0, r_sync = 0, y_sync = 0;

/* 氣壓計 參數 */  
float ground_pressure = 0.0f;   // 地面基準氣壓
float current_altitude = 0.0f;  // 目前相對高度
volatile float filtered_altitude = 0.0f; // 濾波後的平滑高度


volatile float alt_error=0.0f;   // 到指定高度還差多少公尺
static volatile int altOn = 0;           // 定高補償狀態

volatile uint32_t core1_cnt = 0; // 記錄 IMU_PID_Task 執行次數
volatile uint32_t core0_cnt = 0; // 記錄 Motor_Output_Task 執行次數

/* 黑盒子記錄最大筆數(目前1秒50筆) */
uint32_t autotuneStartTime = 0;      // 記錄調優開始的時間點
bool isAutotuningStarted = false;    // 標記是否已經進入調優狀態

/* ================== 全域系統物件 ================== */
Preferences prefs;                          // Flash 儲存物件
AsyncWebServer server(80);                  // 網頁伺服器宣告

/* ================== 姿態偏移補償 (Offset) ================== */
volatile float P_OFFSET = 0.0f;             // Pitch 補償
volatile float R_OFFSET = 0.0f;             // Roll 補償
volatile float YAW_OFFSET = 0.0f;           // Yaw 航向補償
volatile float START_THROTTLE = 380.0f;     // 起飛油門 7吋380,  5吋 250
volatile float dynamic_threshold = 300.0;

/* ================== 飛行控制狀態量 ================== */
volatile int base_throttle = 0;             // 遙控器傳入的原始油門 (0-1000)
volatile float filtered_thr = 0.0f;         // 油門平滑運算的中間變數 (維持 float 精度)


/* ================== 系統狀態監控 ================== */
volatile bool is_flying_2 = false; 
int takeoff_confidence = 0; // 用來累計穩定起飛的信心值
volatile bool emergency_triggered = false;  // 緊急停機保護狀態
volatile int32_t TotalImuHz=0, TotalMotorHz=0, TotalAltitudeHz=0, TotalMTF02PHz=0, TotalCalcuateAltHz=0;
volatile int16_t ImuHz=0, MotorHz=0, AltHz=0, MTF02PHz=0, CalculateAltHz=0;

bool fistRunSetup = true;                      //第1次setup時為true
float debug_az_real = 0.0f;
float debug_z_delta = 0.0f;
volatile float alt_compensate = 0.0f;       // 定高時補償油門
volatile static float altP=0.0f, altI=0.0f, altD=0.0f; // 定高時 PID補償, 3者相加=alt_compensate

/* ================== ESP-NOW 通訊相關 ================== */
uint8_t remote_mac[6] = {0, 0, 0, 0, 0, 0}; // 遙控器 MAC 地址
bool has_remote_mac = false;                // 是否已學習遙控器地址
int64_t last_recv_time = -2000000;          // 最後接收封包的時間點 (微秒)
const char* ssid = "01-pi-wifi";            // OTA 用的 SSID
const char* password = "89252928";          // OTA 用的 密碼

/* ================== 自動調優 (Auto-Tuning) ================== */
bool tuning_completed = false;              // 調優是否已完成
uint32_t tuning_start_ms = 0;               // 開始調優的時間紀錄
volatile uint32_t stable_count = 0;         // 調優時姿態穩定的計數器

// --- 微調結果變數 ---
float adj_P = 0.0f; 
float adj_R = 0.0f;
float adj_Y = 0.0f;

/* ================== 黑盒子與數據診斷 ================== */
static int logIndex_1 = 0;                  // 當前記錄筆數
static bool logFull_1 = false;              // 緩衝區是否已滿
static int logSkipCount = 0;                // 降頻控制 (約 50Hz)
volatile uint32_t g_total_bb_micros = 0;
float p_corr = 0, r_corr = 0, yaw_corr = 0;

uint32_t dmp_success_cnt = 0;               // DMP 讀取成功次數
uint32_t dmp_fail_cnt = 0;                  // DMP 讀取失敗次數
uint32_t imu_loop_count = 0;                // IMU 任務循環頻率計數
uint16_t trigger_thr = 0;                   // 起飛瞬間的油門快照
int trigger_idx1 = 0;                       // 起飛瞬間的黑盒子索引
uint32_t last_record_ms = 0;                // 最後一次記錄動作的時間

/* ================== 開發與模式切換 ================== */
volatile bool g_request_dump = false;       // 請求從網頁端輸出黑盒子數據
volatile int g_led_blink_count = 0;         // ASR 指令成功後的 LED 閃爍次數

unsigned long bootTimer = 0;                // BOOT 鍵按下的時間計時
uint32_t task_stopped_ms = 0;               // 停止飛行任務進入 OTA 的時間點

/* ================== 傳感器數據變數 ================== */
volatile float g_pitch = 0, g_roll = 0;     // IMU 計算出的原始俯仰/橫滾角
bool is_calibrating = false;                // 是否正在執行電調行程校準

/* 程式開始 */

void runSafeAutoTune(float currP, float currR, float currAx, float currAy) {
    if (!isAutotuningStarted) {
        autotuneStartTime = millis();
        isAutotuningStarted = true;
    }

    uint32_t elapsed = millis() - autotuneStartTime;

    // [1. 地基期 0-10s]：專注修正 Offset (重心平衡)
    // 考慮到 5 吋機反應快，我們稍微拉長地基期到 10 秒
    if (elapsed < 10000) {
        // 關鍵修正：步進比例從 0.003 提升到 0.01，讓程式更有感的修正
        float pStep = currP * 0.01f; 
        float rStep = currR * 0.01f;

        // 5度內進入精細調整模式 (原本是3度)
        if (abs(currP) < 5.0f) pStep *= 0.3f; 
        if (abs(currR) < 5.0f) rStep *= 0.3f;

        // 執行 Offset 累加修正
        if (abs(currP) > 0.1f) activeConfig.offsets[0] -= pStep; 
        if (abs(currR) > 0.1f) activeConfig.offsets[1] -= rStep;

        // 昨天我們測到 -10.5 才噴發，所以範圍必須給到 +/- 15.0 才有空間找平衡
        activeConfig.offsets[0] = constrain(activeConfig.offsets[0], -20.0f, 20.0f);
        activeConfig.offsets[1] = constrain(activeConfig.offsets[1], -20.0f, 20.0f);
    } 
    // [2. 防護期]：調整 PID 的 P 項
    else if (elapsed < 15000) {
        // ... (這部分暫時維持原本邏輯)
    } 
    else {
        sysState.g_auto_tuning_enabled = false;
        // 調優結束後，我們可以把結果印出來看
        // Serial.printf("Tuning Done! Final Offsets: P=%.2f, R=%.2f\n", activeConfig.offsets[0], activeConfig.offsets[1]);
    }
}

void initDroneDefaultParams() {
    const FlightParams* selectedPreset;

    if (sysState.is7Inches) {
        if (!sysState.isRawData1000) {
            selectedPreset = &PRESET_7INCH_DMP;     // DMP mode 200Hz
            Serial.printf(">>>>PRESET_7INCH_DMP\n");
        } else {
            selectedPreset = &PRESET_7INCH_RAW;     // raw data mode 1000Hz
            Serial.printf(">>>>PRESET_7INCH_RAW\n");
        }
    } else {
        // 5吋機預設
        selectedPreset = &PRESET_5INCH_DEFAULT;     // raw data mode 1000Hz
        Serial.printf(">>>>PRESET_5INCH_DEFAULT\n");
    }

    // 【核心重構】：只選擇性複製 PID 與物理參數，絕對不碰 activeConfig.sys_status！
    for (int i = 0; i < 3; i++) {
        activeConfig.pitch[i]   = selectedPreset->pitch[i];
        activeConfig.roll[i]    = selectedPreset->roll[i];
        activeConfig.yaw[i]     = selectedPreset->yaw[i];
        activeConfig.offsets[i] = selectedPreset->offsets[i];
    }
    
    activeConfig.lpf_freq     = selectedPreset->lpf_freq;
    activeConfig.max_angle    = selectedPreset->max_angle;
    activeConfig.expo         = selectedPreset->expo;
    activeConfig.throttle_mid = selectedPreset->throttle_mid;
    activeConfig.adjVGain     = selectedPreset->adjVGain;
    activeConfig.setHeight     = selectedPreset->setHeight;

    Serial.printf(">>> throttle_mid=%.1f\n", activeConfig.throttle_mid);

    //activeConfig = *selectedPreset;
}

void runAutoTuning(float sp, float sr, int ats_ms) {
    if (!sysState.g_auto_tuning_enabled || tuning_completed || flight.current_throttle < 400) return;

    if (flight.throttle_armed && flight.is_flying) {
        if (tuning_start_ms == 0) tuning_start_ms = millis();

        // 依照設定，此處 ats_ms 通常傳入 10000 (10秒)
        if (millis() - tuning_start_ms < (unsigned long)ats_ms) {
            // 保險 1：只有搖桿完全放開時，才允許自動微調 Offset
            if (abs(flight.target_pitch) < 0.1f && abs(flight.target_roll) < 0.1f) {
                stable_count++;
                // [室內極速版]：加快反應速度
                float max_err = max(abs(sp), max(abs(sr), abs(flight.gz_global)));
                int tuning_threshold = (max_err > 1.5f) ? 5 : 10; 

                if (stable_count >= tuning_threshold) { 
                    // [加大步進]：確保時間內能吃掉偏差
                    float tune_step = (max_err < 2.0f) ? 0.01f : 0.02f;

                    // 1. Pitch: 負回饋修正 (僅動態累加 adj_P)
                    if (sp > 0.4f)      adj_P += tune_step; 
                    else if (sp < -0.4f) adj_P -= tune_step;

                    // 2. Roll: 負回饋修正 (僅動態累加 adj_R)
                    if (sr > 0.4f)      adj_R += tune_step; 
                    else if (sr < -0.4f) adj_R -= tune_step;

                    // 3. Yaw: 負回饋修正 (僅動態累加 adj_Y)
                    if (flight.gz_global > 0.4f)      adj_Y += tune_step; 
                    else if (flight.gz_global < -0.4f) adj_Y -= tune_step;

                    // 將即時增量同步至調優結構，供 IMU_Task 合併運算
                    tuningConfig.adjOffsets[0] = adj_P;
                    tuningConfig.adjOffsets[1] = adj_R;
                    tuningConfig.adjOffsets[2] = adj_Y;
                    // IMU_Task 運算 smooth_p_global 時，P_OFFSET 已經變了
                    P_OFFSET   = activeConfig.offsets[0] + adj_P;
                    R_OFFSET   = activeConfig.offsets[1] + adj_R;
                    YAW_OFFSET = activeConfig.offsets[2] + adj_Y;
                    stable_count = 0;
                }
            } else {
                // 手動操控時，重置計數，不允許自動干預
                stable_count = 0; 
            }
        } else {
            // 10 秒時間到，切換狀態並執行單次存檔
            tuning_completed = true; 
            //saveAutoTuningResult(); // 呼叫您定義的存檔副程式
        }
    }
}

void IMU_Task(void* arg) {
    // --- 1. 初始化計時與同步參數 ---
    TickType_t xLastWakeTime = xTaskGetTickCount();
    //const TickType_t xFrequency = pdMS_TO_TICKS(5); // Raw 模式專用 (200Hz)
    //const TickType_t xFrequency = pdMS_TO_TICKS(2); // Raw 模式專用 (500Hz)
    const TickType_t xFrequency = pdMS_TO_TICKS(1); // Raw 模式專用 (1000Hz)
    float cur_p = 0, cur_r = 0, cur_gz = 0, cur_yaw_ang = 0;
    bool data_ready = false;

    unsigned long LastSampleMicros = micros();
    static uint32_t last_report_ms = millis();
    static uint16_t imucount = 0;
    static float lockedYawAngle = 0.0f; 
    static bool isYawLocking = false;
    static float max_step=40.0f;
    static float lpf_gp = 0, lpf_gr = 0; // 陀螺儀 LPF (對抗 D 項雜訊)
    static float lpf_ax = 0, lpf_ay = 0, lpf_az = 0; // 加速度計 LPF (對抗 AzR 溢位)
    static float raw_yaw_gyro_sum = 0;
    
    // 已徹底移除自動微調相關的 last_trim_ms 與 trim_step 變數
    int16_t gyro_raw[3];
    float real_dt=0.0f;

    for (;;) {
        real_dt = 0.0f;
        if(!sysState.isRawData1000){   // DMP 200Hz
            if (MpuInterrupt) {
                MpuInterrupt = false;
                if (Mpu6050.dmpGetCurrentFIFOPacket(FifoBuffer)) {
                    unsigned long now_micros = micros();
                    real_dt = (now_micros - LastSampleMicros) / 1000000.0f;
                    LastSampleMicros = now_micros;
                    Mpu6050.dmpGetQuaternion(&Q, FifoBuffer);
                    Mpu6050.dmpGetGravity(&Gravity, &Q);
                    Mpu6050.dmpGetYawPitchRoll(Ypr, &Q, &Gravity);
                    // 讀取原始陀螺儀，右旋 gz 為負 (-)
                    Mpu6050.dmpGetGyro(gyro_raw, FifoBuffer); 
                    //cur_gz = -((float)gyro_raw[2] / 16.4f);
                    // 我們必須保留分母（Divider），不能直接使用原始的 cur_gz 值
                    // 如果取消分母（等同於分母為 1.0），為了維持同樣的穩定度，必須把 Yaw PID 的數值縮小到萬分之幾
                    // （例如 $0.0009$），這在浮點數運算中會產生更大的捨入誤差，且非常難以調校
                    cur_gz = -((float)gyro_raw[2] / 10.0f);
                    // MPU6050 DMP 的 Pitch/Roll 輸出範圍確實被限制在 ±45° 左右，這是 DMP 固件的設計限制。您的乘以 2 補償是合理的解決方案
                    cur_p = (Ypr[1] * 180.0f / M_PI) * 2.0f;
                    cur_r = (Ypr[2] * 180.0f / M_PI) * 2.0f;
                    if (cur_p > 90.0f) cur_p = 90.0f;
                    if (cur_p < -90.0f) cur_p = -90.0f;
                    if (cur_r > 90.0f) cur_r = 90.0f;
                    if (cur_r < -90.0f) cur_r = -90.0f;
                    cur_yaw_ang = Ypr[0] * 180.0f / M_PI;
                    data_ready = true;
                    dmp_success_cnt++; // 成功才加
                } else {
                    Mpu6050.resetFIFO(); // 失敗則清理 FIFO 防止阻塞
                    dmp_fail_cnt++;
                }
            }
        } else {
            // ================== [ 模式 B: 高速 RAW ] ==================
            max_step=45.0f;
            vTaskDelayUntil(&xLastWakeTime, xFrequency); // 強制 1ms 節拍
            unsigned long now = micros();
            real_dt = (now - LastSampleMicros) / 1000000.0f;
            if (real_dt > 0.002f || real_dt < 0.0005f)   // 1000Hz
                real_dt = 0.001f;
            //if (real_dt > 0.004f || real_dt < 0.001f)       // 500Hz
            //    real_dt = 0.002f;
            //if (real_dt > 0.008f || real_dt < 0.002f)       // 200Hz
            //    real_dt = 0.005f;
            LastSampleMicros = now;

            // 1. 計算基礎濾波 Alpha (由 lpf_freq 決定，這是標準低通濾波)
            float fc = activeConfig.lpf_freq;
            if (fc < 1.0f) fc = 40.0f; // 安全防護，避免頻率為 0
            float base_alpha = (2.0f * 3.14159f * fc * real_dt) / (1.0f + 2.0f * 3.14159f * fc * real_dt);
            base_alpha = constrain(base_alpha, 0.01f, 0.9f);

            int16_t ax, ay, az, gx, gy, gz;
            Mpu6050.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
            raw.ax = (float)ax;
            raw.ay = (float)ay;
            raw.az = (float)az;
            raw.gx = (float)gx;
            raw.gy = (float)gy;
            raw.gz = (float)gz;

            // 2. 加速度計一階低通濾波 (解決 7 吋機震動導致的 AzR 溢位大翻車)
            //    加速度計平滑處理 (使用 base_alpha 的 1/10，確保基礎數據平滑)
            //float alpha_acc = base_alpha * 0.1f;
            float alpha_acc = 0.02f;
            lpf_ax += (raw.ax - lpf_ax) * alpha_acc; //0.005f; //原1000Hz
            lpf_ay += (raw.ay - lpf_ay) * alpha_acc; //0.005f;
            lpf_az += (raw.az - lpf_az) * alpha_acc; //0.005f;
            // lpf_ax += ((float)ax - lpf_ax) * 0.04f;    // 500Hz
            // lpf_ay += ((float)ay - lpf_ay) * 0.04f;
            // lpf_az += ((float)az - lpf_az) * 0.04f;
            // lpf_ax += ((float)ax - lpf_ax) * 0.1f;    // 200Hz
            // lpf_ay += ((float)ay - lpf_ay) * 0.1f;
            // lpf_az += ((float)az - lpf_az) * 0.1f;

            // --- [動態 Alpha 權重邏輯 ] ---
            // 原本：alpha = is_flying ? 0.0001f : 0.01f; (太僵硬)
            // 修改：根據震動偏離 1g (4096) 的程度，自動降低校正權重
            float acc_total = sqrt(lpf_ax * lpf_ax + lpf_ay * lpf_ay + lpf_az * lpf_az);
            float acc_error = abs(acc_total - 4096.0f); 
            
            float acc_trust_weight;
            if (acc_error > 1500.0f) { 
                acc_trust_weight = 0.00005f; // 1000Hz,震動極大時（如起飛瞬間），幾乎進入純陀螺儀模式，避免被拉偏
                //alpha = 0.0002f; // 500 Hz,震動極大時（如起飛瞬間），幾乎進入純陀螺儀模式，避免被拉偏
                //alpha = 0.0005f; // 200 Hz,震動極大時（如起飛瞬間），幾乎進入純陀螺儀模式，避免被拉偏
            } else if (acc_error > 500.0f) {
                acc_trust_weight = 0.002f;  // 1000Hz,中度震動
                //alpha = 0.0005f;  // 500Hz,中度震動
                //alpha = 0.001f;  // 200Hz,中度震動
            } else {
                acc_trust_weight = base_alpha;//0.002f;   // 1000Hz,穩定狀態，適度校正水平
                //alpha = 0.001f;   // 500Hz, 穩定狀態，適度校正水平
                //alpha = 0.002f;   // 200Hz, 穩定狀態，適度校正水平
            }
            // ------------------------------------------

            // --- [強化版防禦邏輯：偵測數據凍結與異常] ---
            static float last_az_val = 0;
            static int az_freeze_cnt = 0;
            
            // 髒活 1：縮短判定時間。只要連續 5 次完全相同就視為凍結
            if (abs(lpf_az - last_az_val) < 0.0001f) 
                az_freeze_cnt++; 
            else 
                az_freeze_cnt = 0;
            last_az_val = lpf_az;

            // 髒活 2：擴大異常值判定。
            // 7 吋機在 ±8g 下，1g 是 4096。正常震盪不應低於 2500 (約 0.6g)。
            bool sensor_failed = (lpf_az < 1000.0f || az_freeze_cnt > 15);

            if (sensor_failed) {
                lpf_az = 4096.0f; // 強制拉回 1g
                
                // 關鍵動作：感測器異常時，立刻凍結所有 PID 積分，防止憋氣噴發
               // pid_pitch.integral = 0;
                //pid_roll.integral = 0;
               // pid_yaw.integral = 0;
                
                // 並且不看加速度計角度 (alpha 設為 0)
                acc_trust_weight = 0.00001f; // 極小但存在，防止數據卡死導致的角度發散 
            }
            // --------------------------

            // 2. 陀螺儀一階低通濾波 (徹底解決 D 項讀到高頻震動雜訊問題)
            // 同時根據日誌反轉 Roll 方向，解決向左翻車的正回饋問題
            float raw_gp = (float)gx / 16.4f;
            float raw_gr = (float)gy / 16.4f; // 修正方向
            // --- [飛行中自動校正陀螺儀零點偏移] ---
            // 若飛機處於飛行狀態且姿態相對穩定，緩慢學習並扣除陀螺儀漂移
            if (flight.is_flying && abs(raw_gp) < 0.5f) {
                gyro_p_bias += raw_gp * 0.0001f; // 極慢速學習，確保長期穩定
            }
            if (flight.is_flying && abs(raw_gr) < 0.5f) {
                gyro_r_bias += raw_gr * 0.0001f;
            }

            // 濾波運算時減去學習到的偏移量 (Bias)
            lpf_gp += ((raw_gp - gyro_p_bias) - lpf_gp) * base_alpha;
            lpf_gr += ((raw_gr - gyro_r_bias) - lpf_gr) * base_alpha;
            //lpf_gp += (raw_gp - lpf_gp) * base_alpha; //0.05f; // 1000Hz 截止頻率概念
            //lpf_gr += (raw_gr - lpf_gr) * base_alpha; //0.05f;
            //lpf_gp += (raw_gp - lpf_gp) * 0.08f; // 500Hz 截止頻率概念
            //lpf_gr += (raw_gr - lpf_gr) * 0.08f;
            //lpf_gp += (raw_gp - lpf_gp) * 0.2f; // 200Hz 截止頻率概念
            //lpf_gr += (raw_gr - lpf_gr) * 0.2f;

            float gyro_p_rate = lpf_gp;
            float gyro_r_rate = lpf_gr;

            static float lpf_gy = 0; // Yaw 專用 LPF 狀態變數
            float gyro_y_rate_raw = -(float)gz / 16.4f; 
            lpf_gy += (gyro_y_rate_raw - lpf_gy) * (base_alpha * 0.5f); //0.1f; // 強力過濾 Yaw 軸高頻震動
            float gyro_y_rate = lpf_gy;

            // 3. 計算加速度計角度 (使用濾波後的數據)
            float acc_p = atan2(-lpf_ax, sqrt(lpf_ay*lpf_ay + lpf_az*lpf_az)) * 57.2958f;
            float acc_r = atan2(-lpf_ay, lpf_az) * 57.2958f; // 修正方向
            
            // 4. 互補濾波 (調整權重至 0.99，兼顧平滑與即時性)
            // 將 0.008f 改為 0.001f，避免加速度計雜訊在起飛時瞬間拉偏姿態
            if (!flight.is_flying && flight.current_throttle < (START_THROTTLE + 25.0f)) {
                // 飛機在地面且未達起飛油門，強制鎖定水平
                filter_pitch = (acc_p - P_OFFSET);
                filter_roll = (acc_r - R_OFFSET);
                // 重置陀螺儀累積
                lpf_gp = 0; lpf_gr = 0;
            } else {
                filter_pitch = (1.0f - acc_trust_weight) * (filter_pitch + gyro_p_rate * real_dt) + acc_trust_weight * (acc_p - P_OFFSET);
                filter_roll  = (1.0f - acc_trust_weight) * (filter_roll  + gyro_r_rate * real_dt) + acc_trust_weight * (acc_r - R_OFFSET);
            }
            // 5. 數據對接與二次平滑 (減少相位延遲)
            cur_r = (filter_pitch); // 抬頭變正，下壓變負
            cur_p = -(filter_roll);  // 右傾變正，左傾變負

            // 極端姿態自我保護 (防止憋氣噴發)
            // 如果在還沒起飛時，角度就歪過 20 度，直接清空 PID 積分器
            if (!flight.is_flying && (abs(cur_p) > 20.0f || abs(cur_r) > 20.0f)) {
                pid_pitch.integral = 0;
                pid_roll.integral = 0;
            }
            
            //cur_gz = gyro_y_rate / 20.0f;
            cur_gz = gyro_y_rate / 10.0f;
            if (!flight.is_flying) raw_yaw_gyro_sum = 0; 
            raw_yaw_gyro_sum += gyro_y_rate * real_dt;
            cur_yaw_ang = raw_yaw_gyro_sum;

            data_ready = true;
        }
        
        // 定點模式
        //mtfData.new_pos_flag=false;
        if(sysState.isPosOn && mtfData.new_pos_flag){
            checkPositionHoldTrigger();  // 滿足定點條件? 計算補償 : -
            if(flight.pos_hold_active){
                applyPositionHold(real_dt); 
            }
        }
        
        // ================== [ 模式 A & B 共用對接邏輯 ] ==================
        if(data_ready){
            data_ready = false;
            // 遙控器右搖桿置中，檢查歸零狀態
            checkIfPitchRollStickAtCenter();

            // 將結果同步回全域觀測變數
            flight.smooth_p_global = constrain(cur_p, -90.0f, 90.0f);
            flight.smooth_r_global = constrain(cur_r, -90.0f, 90.0f);
            flight.gz_global = cur_gz;

            collisionProtection();
            if (core1_cnt % 100 == 0) {
                // 計算通用的動力補償 (平方反比，適合 Pitch/Roll 維持手感)
                getVoltageCompFactor();
                float volt_factor=1.0;
                if(sysState.Use4sBattery)
                    volt_factor = constrain((17.0f - sys.current_vbat) / (17.0f - 15.0f), 0.0f, 1.0f);
                else
                    volt_factor = constrain((12.7f - sys.current_vbat) / (12.7f - 11.2f), 0.0f, 1.0f);
                if (sysState.is7Inches)
                    dynamic_threshold = START_THROTTLE + (volt_factor * 90.0f);
                else
                    dynamic_threshold = START_THROTTLE;
                //Serial.printf("sys.vYawComp=%.1f\n",sys.vYawComp);
            }

            if (!flight.is_flying)
                updateFlyingStatus();
            
            if (flight.throttle_armed && flight.is_flying) {
                // 自動調優
                if (flight.is_flying && flight.current_throttle > 400){
                    runAutoTuning(flight.smooth_p_global, flight.smooth_r_global, 20000);
                }
                //
                if (flight.is_flying) {
                    if (abs(cur_p) > 20.0f || abs(cur_r) > 20.0f) {
                        // 觸發安全機制：清空積分防止飽和噴飛
                        pid_pitch.integral = 0;
                        pid_roll.integral = 0;
                    }
                }
                
                p_corr = update_pid(&pid_pitch, (flight.target_pitch + P_OFFSET) - flight.smooth_p_global, real_dt, flight.current_throttle, max_step) ;
                r_corr = update_pid(&pid_roll, (flight.target_roll + R_OFFSET)- flight.smooth_r_global, real_dt, flight.current_throttle, max_step);
                
                //float currentYawAngle = Ypr[0] * 180.0f / M_PI; // 取得當前航向角
                float currentYawAngle = cur_yaw_ang;
                float yawError=0.0f;
                if (abs(flight.target_yaw) < 1.0f) {
                // 進入「角度鎖定」邏輯
                    if (!isYawLocking) {
                        lockedYawAngle = currentYawAngle; // 記住鬆開搖桿瞬間的角度
                        isYawLocking = true;
                    }

                    // 計算角度誤差
                    float yawAngleError = lockedYawAngle - currentYawAngle;
                    // 處理 180/-180 度跨越問題
                    if (yawAngleError > 180.0f) yawAngleError -= 360.0f;
                    if (yawAngleError < -180.0f) yawAngleError += 360.0f;

                    // 將角度誤差轉為「修正速率」，Kp_angle 設為 2.0 試試
                    float yawRateDemand = yawAngleError * 2.0f; 
                    if (abs(yawRateDemand) < 0.5f) yawRateDemand = 0;
                    yawError = (yawRateDemand + YAW_OFFSET) - flight.gz_global;
                } else {
                    isYawLocking = false; // 只要搖桿一動，就標記「未鎖定」，下次放手才會重新抓角度
                    yawError = (flight.target_yaw * 2.5f + YAW_OFFSET) - flight.gz_global;
                }
                
                yaw_corr = update_pid(&pid_yaw, yawError, real_dt, flight.current_throttle, 30.0f);

                portENTER_CRITICAL(&myMutex);
                p_sync = p_corr; 
                r_sync = r_corr; 
                y_sync = yaw_corr; 
                portEXIT_CRITICAL(&myMutex);
            } else {
                p_corr = 0; r_corr = 0; yaw_corr = 0;
                flight.is_flying = false;
            }

            imucount++;
            if (millis() - last_report_ms >= 1000) {
                ImuHz = imucount;
                //Serial.printf("ImuHz=%d\n",imucount);
                imucount = 0;
                last_report_ms = millis();
            }
            imu_loop_count++;
            core1_cnt++;
            dmp_success_cnt++;
        }

        // 釋放 CPU，確保背景任務能執行
        if (!sysState.isRawData1000 && !MpuInterrupt) taskYIELD();
    }
}

/* ================== MOTORS Task (400Hz on Core 0) ================== */
void MOTORS_Task(void* arg) {
    // [動態頻率切換]：根據模式決定馬達更新週期
    // sysState.isRawData1000 為 false 時跑 5ms (200Hz),true 時跑 1ms (1000Hz)
    const TickType_t period = sysState.isRawData1000 ? pdMS_TO_TICKS(1) : pdMS_TO_TICKS(5);
    TickType_t xLastWakeTime = xTaskGetTickCount();
    
    // 頻率統計
    static uint16_t motor_count = 0;
    static uint32_t last_report_ms = millis();

    while (1) {
        // 緊急狀態下馬達絕對不轉
        if (emergencyStop) {
            set_motor_pwm(0, 0, 0, 0);
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        // 等待到下一個週期，這段時間 CPU 可以執行其他任務
        vTaskDelayUntil(&xLastWakeTime, period);

        // ========== 執行混控輸出（非常快，<100us）==========
        if (flight.throttle_armed && !emergency_triggered) {
            getVoltageCompFactor();

            if (flight.current_throttle < (int)dynamic_threshold) {
                //reset_pid_all();
                // 【核心修改】：低油門在地面時，只清空積分項（I），允許 P 與 D 提早介入修正姿態
                pid_pitch.integral = 0;
                pid_roll.integral = 0;
                
                portENTER_CRITICAL(&myMutex);
                p_corr = p_sync;
                r_corr = r_sync;
                yaw_corr = y_sync;
                portEXIT_CRITICAL(&myMutex);
                // 允許微弱的 P+D 修正力輸出，讓螺旋槳即時跟隨搖桿或姿態微調，消除爆衝感
                outputMotorMixing(p_corr, r_corr, yaw_corr, (float)flight.current_throttle);
            } else if (flight.is_flying) {
                portENTER_CRITICAL(&myMutex);
                p_corr = p_sync;
                r_corr = r_sync;
                yaw_corr = y_sync;
                portEXIT_CRITICAL(&myMutex);
                outputMotorMixing(p_corr, r_corr, yaw_corr, (float)flight.current_throttle);
            } else {
                outputMotorMixing(0, 0, 0, flight.current_throttle);
            }
        } else {
            set_motor_pwm(0, 0, 0, 0);
        }
        // 頻率統計
        motor_count++;
        core0_cnt++;
        if (millis() - last_report_ms >= 1000) {
            MotorHz = motor_count;   // hz/sec
            //Serial.printf("[Core 0] MOTORS_Task Freq: %.2f Hz\n", hz);
            motor_count = 0;
            last_report_ms = millis();
        }
    }
}

void saveAutoTuningResult() {
    tuningConfig.adjOffsets[0] = adj_P;
    tuningConfig.adjOffsets[1] = adj_R;
    tuningConfig.adjOffsets[2] = adj_Y;

    // 2. 開啟專屬的 Flash 空間 "drone_tuning" 並寫入
    prefs.begin("drone_tuning", false);
    prefs.putBytes("tuning", &tuningConfig, sizeof(TuningParams));
    prefs.end();
    Serial.println(">>> Auto-Tuning results saved independently to Flash.");
    // 3. 更新系統參數，確保合併後的輸出正確
    updateSystemParameters();
}

void updateFlyingStatus() {
    float totalAccel;

    if (!sysState.isRawData1000) {
        // DMP mode
        VectorInt16 aa, aaReal;
        Mpu6050.dmpGetAccel(&aa, FifoBuffer);
        Mpu6050.dmpGetLinearAccel(&aaReal, &aa, &Gravity);
        float ax = (float)aaReal.x;
        float ay = (float)aaReal.y;
        float az = (float)aaReal.z;
        totalAccel = sqrt(ax*ax + ay*ay + az*az);
    }else{
        // raw data mode
        int16_t ax, ay, az, gx, gy, gz;
        Mpu6050.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
        
        // 轉換為 G 值後計算總加速度
        float ax_g = (float)ax / 4096.0f;
        float ay_g = (float)ay / 4096.0f;
        float az_g = (float)az / 4096.0f;
        // 總加速度 (G值)，再轉回與 DMP 相近的量級
        totalAccel = sqrt(ax_g*ax_g + ay_g*ay_g + az_g*az_g) * 4096.0f;
    }
    debug_az_real = totalAccel; 

    // --- [門檻定義統一化] ---
    // canFly: 油門足夠起飛 (門檻 + 30)
    // mustStop: 油門極低，強制進入接地重置 (例如門檻 - 50 或 怠速 + 50)
    bool canFly  = (flight.throttle_armed && flight.current_throttle > (dynamic_threshold - 5));
    bool mustStop = (!flight.throttle_armed || flight.current_throttle < (dynamic_threshold - 50));

    // [防禦邏輯 1]：油門低於怠速安全值，執行徹底重置並退出
    if (mustStop) {
        //reset_pid_all();      // 徹底清除 I、D 項記憶
        // 油門低於怠速安全值，僅清除積分與信心值，不強制破壞 D 項的 prev_error 對齊
        pid_pitch.integral = 0;
        pid_roll.integral = 0;
        pid_yaw.integral = 0;
        takeoff_confidence = 0;
        flight.is_flying = false;
        return; 
    }

    // 只要能起飛 (canFly)，就強制開啟飛行標記
    // 不要再等加速度 8250 了，那是在空中才有的值。
    if (flight.is_flying == false && canFly) {
        // 只要油門推過臨界點，直接解鎖 PID
        flight.is_flying = true; 
        reset_pid_for_takeoff(); 
        Serial.println(">>> PID Active for Takeoff!");
    } 

    // 降落判定（維持原樣或簡化）
    else if (flight.is_flying && flight.current_throttle < (START_THROTTLE + 5)) {
        if (totalAccel < 8100) { // 震動消失代表接地
            flight.is_flying = false;
            reset_pid_all();
        }
    }
}

void checkPositionHoldTrigger() {
    static int16_t ctx=0;
    // 1. 搖桿中心死區判定 (維持原設定)
    bool is_stick_centered = (abs(flight.raw_pitch - 128) < 10) && (abs(flight.raw_roll - 128) < 10);
    
    // 2. 嚴謹的品質門檻 (引入遲滯效應)
    // 啟用門檻為 150，退出門檻 120，避免品質在邊緣抖動時反覆切換
    static bool is_quality_stable = false;
    if (mtfData.flow_quality >= 100)
        is_quality_stable = true;
    else if (mtfData.flow_quality < 100)
        is_quality_stable = false;
    //is_quality_stable? Serial.printf("%3d is_quality_stable true\n",mtfData.flow_quality) : Serial.printf("%3d is_quality_stable false\n",mtfData.flow_quality);
    // 3. 複合條件判定
    bool can_hold_position = is_stick_centered && 
                             mtfData.is_connected && 
                             is_quality_stable && 
                             flight.is_flying;

    // ctx++;
    // if(ctx > 100){
    //     can_hold_position? Serial,printf("can_hold_position true\n"):Serial.printf("can_hold_position false\n");
    //     ctx=0;
    // }
    
    // 4. 狀態機控制
    if (can_hold_position) {
        if (!flight.pos_hold_active) {
            flight.pos_hold_active = true;
            reset_pos_pid(); // 進入定點模式：強制清空積分，由零開始計算補償
            Serial.println(">>> [POS HOLD] Enabled");
        }
    } else {
        if (flight.pos_hold_active) {
            flight.pos_hold_active = false;
            // 退出定點模式：建議不要強制 reset PID，
            // 讓 PID 數值自然衰減，這樣手動接管的過渡感會更滑順
            Serial.println(">>> [POS HOLD] Disabled");
        }
    }
}

void setup() {
    // 強制關閉所有 PWM 輸出，確保電調在 Boot 期間收不到任何脈衝
    Serial.begin(115200);
    // --- 1. 硬體 GPIO 基礎初始化 ---
    pinMode(BATTERY_PIN, INPUT_PULLUP);     // 鋰電池電壓規格硬體狀態識別, high? 4S:3S
    
    pinMode(HEAD_LED_R, OUTPUT);
    pinMode(HEAD_LED_G, OUTPUT);
    pinMode(HEAD_LED_B, OUTPUT);
   
    // 開機立刻熄滅所有機頭燈，防止任何預設綠燈出現
    digitalWrite(HEAD_LED_R, LOW);
    digitalWrite(HEAD_LED_G, LOW);
    digitalWrite(HEAD_LED_B, LOW);
    pinMode(MOTOR1_GPIO, OUTPUT); digitalWrite(MOTOR1_GPIO, LOW);
    pinMode(MOTOR2_GPIO, OUTPUT); digitalWrite(MOTOR2_GPIO, LOW);
    pinMode(MOTOR3_GPIO, OUTPUT); digitalWrite(MOTOR3_GPIO, LOW);
    pinMode(MOTOR4_GPIO, OUTPUT); digitalWrite(MOTOR4_GPIO, LOW);
    pinMode(LED_GPIO, OUTPUT);
    pinMode(0, INPUT_PULLUP); 
    delay(1000); 
    if(!digitalRead(BATTERY_PIN)){
        Serial.println(">>> [HARDWARE ID] Pin 25 DETECTED (LOW): Configured for 3S Battery Mode.");
        sysState.Use4sBattery=false;
    } else
        Serial.println(">>> [HARDWARE ID] Pin 25 FLOATING (HIGH): Configured for 4S Battery Mode.");
    getVoltageCompFactor();
    Serial.printf("****************** drone reset ***********************\n");
    Serial.printf("sys.vComp=%.1f\n",sys.vComp);
    // 處理 PID 與 基礎 Offset (結構 A)
    if(WipedOutFLASH){
        prefs.begin("drone_cfg", false); // 以可寫入模式開啟
        prefs.clear();                   // 一鍵抹除該空間內所有的 Key-Value 資料
        prefs.end();
        Serial.println(">>>*** [FLASH CLEAR] 'drone_cfg' space has been wiped out.");
    }
    prefs.begin("drone_cfg", false);
    if (prefs.getBytesLength("config") == sizeof(FlightParams)) {
        FlightParams tempConfig;
        prefs.getBytes("config", &tempConfig, sizeof(FlightParams));
        int bits = (int)(tempConfig.sys_status + 0.2f);
        sysState.useDefaultPid = (bits & 0x0010); // 從 Flash 紀錄中提取 Bit 4 狀態
        sysState.isRawData1000 = (bits & 0x0100); // Bit 8 ? raw data 100 Hz : DMP 200Hz
        sysState.is7Inches     = (bits & 0x0200); // Bit 9 ? 7吋:5吋

        sysState.useDefaultPid? Serial.printf("-* sysState.useDefaultPid is true\n"):Serial.printf("-*sysState.useDefaultPid is false\n");
        
        if (sysState.useDefaultPid) {
            // 因為要強制使用系統預設 PID，
            // 先把帶有現役 bits 狀態的 sys_status 預先填入 activeConfig 中！
            activeConfig.sys_status = tempConfig.sys_status;
            
            // 呼叫您更新後的更新副程式，其內部會自動觸發取代鎖， bits 絕對完好如初！
            initDroneDefaultParams();
        } else {
            // 如果不使用系統預設 PID，直接以 Flash 內全套客製參數（含其 sys_status）為準
            activeConfig = tempConfig;
            Serial.println("Flash config loaded fully (Custom PIDs + Bits).");
        }

    } else {
        // 2. 存盤不存在（全空新晶片或剛被清空）：完全載入系統本身原廠預設值
        sysState.useDefaultPid = false; // 預設關閉
        Serial.printf("-* sysState.useDefaultPid is false (No Flash)\n");
        initDroneDefaultParams();
        Serial.println("No Flash config found. Initialized with factory default config.");
    }
    prefs.end();

    // 處理自動調優值 (結構 B) 
    prefs.begin("drone_tuning", false);
    if (prefs.getBytesLength("tuning") == sizeof(TuningParams)) {
        prefs.getBytes("tuning", &tuningConfig, sizeof(TuningParams));
    } else {
        // 若無資料，將 adjOffsets 歸零
        memset(&tuningConfig, 0, sizeof(TuningParams));
    }
    prefs.end();
    //合併 pid, offset 並將結果結PID共用參數
    updateSystemParameters();   
    Serial.println("\n--- [7-Inch Drone] Advanced Debug Setup ---");

    // 初始化第二組 I2C
    BmpWire.begin(BARO_SDA, BARO_SCL, 400000);

    //if (!bmp.begin(0x76)) {    // bmp280
    if (!bmp.begin_I2C(0x76, &BmpWire)) {    //bmp388
        sysState.hasBmpxxx = false;
        Serial.println(">>> Info: BMPxxx 氣壓計 not found, Alti-Hold disabled.");
    } else {
        sysState.hasBmpxxx = true;
        // bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,   /* 運作模式 */
        //             Adafruit_BMP280::SAMPLING_X2,       /* 溫度過採樣 (減少溫度漂移) */
        //             Adafruit_BMP280::SAMPLING_X8,       /* 氣壓過採樣 (提高解析度) */
        //             Adafruit_BMP280::FILTER_X16,        /* 關鍵：硬體內建 IIR 過濾器，X16 為最強平滑 */
        //             Adafruit_BMP280::STANDBY_MS_1);     /* 更新速率，1ms 夠用了 */
    
        bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
        bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
        bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
        Serial.println("✅ BMPxxx 氣壓計已啟用");
        // 預設校準氣壓為海平面或當前氣壓
        ground_pressure = bmp.readPressure() / 100.0f;
    }
    //sysState.hasBmpxxx=false;
    // --- 3. I2C 與 MPU6050 (0x69) 初始化 ---
    Wire.begin(GY91_SDA, GY91_SCK); 
    Wire.setClock(400000); 

    Mpu6050.initialize(); 
    if (Mpu6050.testConnection()) {
        Serial.println("\n================================================");
        Serial.println("✅ MPU6050 (0x69) 連線成功！");
        if (!sysState.isRawData1000){
            // ============== [ 模式 A: DMP 流程 ] ============
            uint8_t devStatus = Mpu6050.dmpInitialize();

            if (devStatus == 0) {
                // [第二步] 填入您目前已知的「身分證數據」
                // 這些數據會在 dmpInitialize 之後被寫入暫存器
                if(sysState.is7Inches){
                    Mpu6050.setXAccelOffset(-5360); Mpu6050.setYAccelOffset(-2341); Mpu6050.setZAccelOffset(3388);
                    Mpu6050.setXGyroOffset(114); Mpu6050.setYGyroOffset(-77); Mpu6050.setZGyroOffset(-42);
                } else{
                    Mpu6050.setXAccelOffset(-1008); Mpu6050.setYAccelOffset(-3243); Mpu6050.setZAccelOffset(3098);
                    Mpu6050.setXGyroOffset(130); Mpu6050.setYGyroOffset(-64); Mpu6050.setZGyroOffset(-7);
                }
                // [第三步] 執行一次性自動校準 (抓取 Gyro 數據)
                // 註：等您抄寫完串口輸出的 Gyro 數值並填入上方後，就可以刪除下面這兩行
                Serial.println(">>> 正在執行一次性自動校準，請保持飛機靜止 (10秒)...");
                Mpu6050.CalibrateAccel(6); 
                Mpu6050.CalibrateGyro(6); 
                // [第四步] 啟動 DMP 引擎
                Mpu6050.setDMPEnabled(true);
            
                // [第五步] 印出校準後的最終結果 (請抄寫下來)
                Serial.println("\n--- [校準完成！請抄寫以下數據並填入 setOffset 中固定] ---");
                Serial.printf("Final Accel Offsets: X:%d, Y:%d, Z:%d\n", Mpu6050.getXAccelOffset(), Mpu6050.getYAccelOffset(), Mpu6050.getZAccelOffset());
                Serial.printf("Final Gyro  Offsets: X:%d, Y:%d, Z:%d\n", Mpu6050.getXGyroOffset(), Mpu6050.getYGyroOffset(), Mpu6050.getZGyroOffset());
                Serial.println("---------------------------------------------------------");

                pinMode(MPU_INT_PIN, INPUT); 
                attachInterrupt(digitalPinToInterrupt(MPU_INT_PIN), DmpDataReady, RISING);
                Serial.println("✅ DMP 200Hz Engine Ready!");
            } else {
                Serial.printf("❌ DMP Init Failed (%d).", devStatus);
                while(1) delay(100); 
            }
        } else {
            // ================== [ 模式 B: 全新高速 RAW 流程 ] ==================
            Mpu6050.setDMPEnabled(false);
            if(sysState.is7Inches){
                Mpu6050.setXAccelOffset(-5362); Mpu6050.setYAccelOffset(-2337); Mpu6050.setZAccelOffset(3624);
                Mpu6050.setXGyroOffset(115); Mpu6050.setYGyroOffset(-78); Mpu6050.setZGyroOffset(-42);
            } else {
                Mpu6050.setXAccelOffset(-1040); Mpu6050.setYAccelOffset(-3197); Mpu6050.setZAccelOffset(3162);
                Mpu6050.setXGyroOffset(126); Mpu6050.setYGyroOffset(-66); Mpu6050.setZGyroOffset(-13);
            }
            Mpu6050.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
            Mpu6050.setFullScaleAccelRange(MPU6050_ACCEL_FS_8);
            Mpu6050.setDLPFMode(MPU6050_DLPF_BW_42); 
            Mpu6050.setRate(0); // 1000Hz
            Serial.println("✅ RAW 1000Hz Mode Ready!");
            Serial.println(">>> 正在執行一次性自動校準，請保持飛機靜止 (10秒)...");
            Mpu6050.CalibrateAccel(6); 
            Mpu6050.CalibrateGyro(6); 

            Serial.println("\n--- [校準完成！請抄寫以下數據並填入 setOffset 中固定] ---");
            Serial.printf("Final Accel Offsets: X:%d, Y:%d, Z:%d\n", Mpu6050.getXAccelOffset(), Mpu6050.getYAccelOffset(), Mpu6050.getZAccelOffset());
            Serial.printf("Final Gyro  Offsets: X:%d, Y:%d, Z:%d\n", Mpu6050.getXGyroOffset(), Mpu6050.getYGyroOffset(), Mpu6050.getZGyroOffset());
            Serial.println("---------------------------------------------------------");

            Serial.println(">>> Initializing complementary filter for RAW mode...");
    
            float init_pitch_sum = 0, init_roll_sum = 0;
            int init_samples = 200;
            
            for (int i = 0; i < init_samples; i++) {
                int16_t ax, ay, az, gx, gy, gz;
                Mpu6050.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
                
                // 加速度計計算角度 (與 IMU_Task 中的公式一致)
                float acc_p = atan2(-(float)ax, sqrt((float)ay*ay + (float)az*az)) * 57.2958f;
                float acc_r = atan2((float)ay, (float)az) * 57.2958f ;
                
                // 減去當前的 Offset
                init_pitch_sum += (acc_p - P_OFFSET); 
                init_roll_sum  += (acc_r - R_OFFSET);
                
                delay(3);
            }
            
            filter_pitch = init_pitch_sum / init_samples;
            filter_roll  = init_roll_sum / init_samples;
            
            Serial.printf(">>> Initial filter values -> Pitch: %.2f, Roll: %.2f\n", filter_pitch, filter_roll);
        }
    } else {
        Serial.println("❌ Mpu6050 (0x69) NOT FOUND! Check AD0.");
        while(1) delay(100);
    }
    // --- 4. 週邊配置 (ADC, PWM) ---
    analogSetAttenuation(ADC_11db);
    pinMode(VOLTAGE_PIN, INPUT); 
    //pinMode(CALIB_PIN, INPUT_PULLUP); 
    //pinMode(DEBUG_PIN, INPUT_PULLUP);

    //if (digitalRead(DEBUG_PIN) == LOW || FORCE_DEBIG) g_debug_enabled = true;

    // PWM 設置 (M1:18, M2:19, M3:4, M4:5)
    ledcSetup(0, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(1, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(2, PWM_FREQ, PWM_RESOLUTION);
    ledcSetup(3, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(MOTOR1_GPIO, 0);
    ledcAttachPin(MOTOR2_GPIO, 1);
    ledcAttachPin(MOTOR3_GPIO, 2);
    ledcAttachPin(MOTOR4_GPIO, 3);

    // 電調 (ESC) 行程校準模式偵測
    if (sysState.g_esc_calib_mode) {
        sysState.g_esc_calib_mode = false; 
    
        int bits = (int)(activeConfig.sys_status + 0.5f);
        bits &= ~0x02; // 強制將 Bit 1 (校準位元) 設為 0
        activeConfig.sys_status = (float)bits;
        prefs.begin("drone_cfg", false);
        prefs.putBytes("config", &activeConfig, sizeof(FlightParams));
        prefs.end();
        Serial.println(">>> Flash Calib-Flag Cleared for Safety.");

        if(!isVoltageDividerVerified()){
            Serial.println("*** 電調校準---- 失敗 ----，重啟系統...  ***"); 
            delay(3000); // 留時間給使用者看訊息
            ESP.restart();
        }

        is_calibrating = true;
        delay(100);
        Serial.println("\n********************************");
        Serial.println("*** 進入電調行程校準模式 (Max PWM)  ***");
        Serial.println("********************************");
     
        set_motor_pwm(1000, 1000, 1000, 1000); 
        // 等待使用者放開按鍵或按下 BOOT 鍵結束
        while (digitalRead(0) == HIGH) 
             delay(100);
        set_motor_pwm(0, 0, 0, 0);
        delay(5000); 
        is_calibrating = false; 
        Serial.println("*** 電調校準結束，重啟系統...  ***"); 
        delay(1000);
        ESP.restart(); 
    }
    
    // 5. 通訊協定 
    if (sysState.isWifiMode) {
        //WiFi.persistent(false); // 1. 關閉快取干擾
        //WiFi.disconnect(true);  
        //WiFi.mode(WIFI_OFF);    // 2. 先關閉射頻暫存器
        //delay(100);             // 3. 給予硬體 100ms 電位切換緩衝
        WiFi.mode(WIFI_AP);     // 2. 正式宣告為 AP 模式
        delay(100);
        const char* apName = "ESP32-DRONE-01";
        const char* apPass = "1234567890";

        WiFi.mode(WIFI_AP);
        delay(100);
        // 設定基地台名稱與密碼，供手機或 Wi-Fi 遙控器連線
        if(WiFi.softAP(apName, apPass, 1, false, 4)) { // 飛機熱點名稱與密碼
            Serial.println(">>> [SUCCESS] AP01 Standard configuration accepted!");
            Serial.printf(">>> Active SSID: %s | Pass: %s\n", apName, apPass);
        } else {
            Serial.println("❌ AP configuration failed.");
        }

        // 啟動 UDP 監聽
        if (udp.begin(droneRxPort)) {
            Serial.println("✅ Wi-Fi AP & UDP Server Ready.");
            Serial.print("IP Address: ");
            Serial.println(WiFi.softAPIP());
        }
    } else{
        // --- (ESP-NOW) ---
        WiFi.mode(WIFI_STA);
        delay(500);
        WiFi.disconnect();
        esp_wifi_set_promiscuous(true);
        esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
        esp_wifi_set_promiscuous(false);
        if (esp_now_init() == ESP_OK) {
            esp_now_register_recv_cb(OnDataRecv);
            Serial.println(">>> ESP-NOW Ready.");
        }
    }

    xTaskCreatePinnedToCore(Telemetry_Task, "Tele", 3072, NULL, 2, &tasks.teleTaskHandle, 0);
    // --- 6. 安全檢查與順序測試 ---
    calibrateMpuLevel(); 
    Serial.println(">>> Waiting for Safety Check...");
    while (!checkStartupSafety()) {
        flight.throttle_armed = false; 
        set_motor_pwm(0, 0, 0, 0);
        delay(100);
        if (sysState.isDevMode) return;
    }
    Serial.println("✅ Safety Passed.");

    // [功能 B] M1-M4 順序測試 (確定接線位置與旋向)
    if (sysState.g_motor_test_on){
        Serial.println("\n--- MOTOR SEQUENTIAL TEST START ---");
        int test_speed = 70; 
        int motors[4] = {MOTOR1_GPIO, MOTOR2_GPIO, MOTOR3_GPIO, MOTOR4_GPIO};
        for (int i = 0; i < 4; i++) {
            Serial.printf(">>> Testing M%d (GPIO %d) <<<\n", i + 1, motors[i]);
            if(i==0) set_motor_pwm(test_speed, 0, 0, 0);
            else if(i==1) set_motor_pwm(0, test_speed, 0, 0);
            else if(i==2) set_motor_pwm(0, 0, test_speed, 0);
            else if(i==3) set_motor_pwm(0, 0, 0, test_speed);
            delay(1000);              
            set_motor_pwm(0, 0, 0, 0); 
            delay(800);                
        }
        Serial.println("--- MOTOR SEQUENTIAL TEST DONE ---\n");
    }
    esc_arm();
    reset_pid_all();

    // --- 7. 啟動任務 ---
    // 檢查 MTF-02P 是否存在
    
    xTaskCreatePinnedToCore(IMU_Task, "IMU", 4096, NULL, 3, &tasks.imuTaskHandle, 1);
    xTaskCreatePinnedToCore(MOTORS_Task, "MOTORS", 4096, NULL, 2, &tasks.motorsTaskHandle, 0);
    xTaskCreatePinnedToCore(ThrottleSmooth_Task, "Smooth", 2048, NULL, 1, &tasks.smoothTaskHandle, 0);
    xTaskCreatePinnedToCore(SafetyCheck_Task, "Safety", 2048, NULL, 1, &tasks.safetyTaskHandle, 0);
    xTaskCreatePinnedToCore(Blackbox_Task, "Blackbox", 3072, NULL, 1, &tasks.blackboxTaskHandle, 0);
    xTaskCreatePinnedToCore(checkBootIntoOta_Task, "SysMgmt", 2048, NULL, 2, &tasks.checkBootIntoOtaHandle, 0);
    xTaskCreatePinnedToCore(LED_Task, "LED", 2048, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(Altitude_Laser_Task, "AltLaser", 4096, NULL, 5, &tasks.laserTaskHandle, 1); //最簡潔且符合嵌入式韌體架構的寫法
    if (sysState.hasBmpxxx) {
        xTaskCreatePinnedToCore(Altitude_Task, "AltTask", 4096, NULL, 1, &tasks.altitudetaskHandle, 1);
    }
    if (sysState.g_debug_enabled)
        xTaskCreatePinnedToCore(Monitor_Task, "Monitor", 4096, NULL, 1, &tasks.monitorTaskHandle, 0);
    Serial.println(">>> SYSTEM ARMED & READY <<<");
}

void Telemetry_Task(void* arg) {
    sysState.isWifiMode ? Serial.printf(">>>>> Telemetry_Task Wifi\n") : Serial.printf(">>>>> Telemetry_Task NOW\n");
    
    uint8_t packetBuffer[64];
    uint32_t last_volt_send_time = 0; // 控制 400ms 電壓狀態包發送的定時器

    while (1) {
        // ========================================================
        // 【功能 A: Wi-Fi 高速通訊接收區】(優先級 2 / 5ms 輪詢防止漏包)
        // ========================================================
        if (sysState.isWifiMode) {
            int packetSize = udp.parsePacket();
            if (packetSize > 0) {
                int len = udp.read(packetBuffer, 64);
                
                // 精準學習並記錄遙控器的 IP，完美對齊全域變數
                remoteIP = udp.remoteIP();
                
                if (!has_remote_mac) {
                    has_remote_mac = true;
                    is_link_up = true; // 實體鏈路通暢，解除安全檢查鎖
                    last_recv_time = esp_timer_get_time();
                    Serial.println(">>>> 🎯 [FLIGHT AP SUCCESS] UDP去程水管正式打通！");
                }
                
                // 刷新最後接收時間點 (微秒)，餵飽斷線保護安全任務
                last_recv_time = esp_timer_get_time(); 

                // 呼叫您原本定義的統一解碼狀態機
                unifiedPacketHandler(packetBuffer, len);
            }
        }

        // ========================================================
        // 【功能 B: 定時電壓狀態回傳區】( 400ms 節拍)
        // ========================================================
        if (millis() - last_volt_send_time >= 400) {
            last_volt_send_time = millis(); // 刷新計時時間

            // --- 讀取並計算電壓 ---
            // 為了穩定，做 10 次平均
            int adc_sum = 0;
            for(int i = 0; i < 10; i++) {
                adc_sum += analogRead(VOLTAGE_PIN);
            }
            float v_point = (adc_sum / 10.0f / 4095.0f) * 3.3f;
            sys.current_vbat = (v_point * VOLT_FACTOR) * activeConfig.adjVGain;
            
            // 保留老師原本用於硬體電壓調校的關鍵 Debug 探針註解
            // Serial.printf("adc_sum=%.1f v_point=%.1f VOLT_FACTOR=%.1f current_vbat=%.1f\n", adc_sum, v_point, VOLT_FACTOR, current_vbat);
            
            // 只有配對成功（已抓到搖桿 IP）後才執行回傳，確保 sendToRemote 安全
            if (has_remote_mac) { 
                uint8_t fb[10]; 
                fb[0] = 0xBB;                                      // Header
                fb[1] = flight.throttle_armed ? 0x01 : 0x00;              // 解鎖狀態
                fb[2] = (uint8_t)constrain(sys.current_vbat * 10, 0, 255); 
                
                // 計算與最後一次收到搖桿訊號的時間差
                uint32_t signal_gap = (uint32_t)((esp_timer_get_time() - last_recv_time) / 1000); // 毫秒
                fb[3] = (uint8_t)constrain(signal_gap / 4, 0, 255); 
                
                // 油門值分高低位 (0-1000)
                int16_t t_val = (int16_t)constrain(flight.current_throttle, 0, 1000);
                fb[4] = (uint8_t)(t_val >> 8);   // High Byte
                fb[5] = (uint8_t)(t_val & 0xFF); // Low Byte
                
                // Yaw 修正量分高低位 (用於診斷自旋)
                fb[6] = (uint8_t)((int16_t)yaw_corr >> 8);  // High Byte
                fb[7] = (uint8_t)((int16_t)yaw_corr & 0xFF); // Low Byte
                fb[8] = 0x00; // 預留空間
                
                // Checksum 累加校驗
                uint8_t checksum = 0;
                for(int i = 0; i < 9; i++) {
                    checksum += fb[i];
                }
                fb[9] = checksum; 

                // --- [顯示發送封包] ---
                if (DispCommPackets) {
                    Serial.print("TX [10 bytes]: ");
                    for (int i = 0; i < 10; i++) {
                        Serial.printf("%02X ", fb[i]);
                    }
                    Serial.println();
                }
                
                // 呼叫老師完美版本的發送副程式，射向遙控器專屬的 5432 Port
                sendToRemote(fb, 10); 
            }
        }
                                    
        // 核心升級：將原來的 400ms 卡死延遲壓縮至 5ms 節拍！
        // 釋放 CPU 讓馬達輸出順暢，同時確保 Wi-Fi 封包絕不漏抓
        vTaskDelay(pdMS_TO_TICKS(5)); 
    }
}

void ThrottleSmooth_Task(void* arg) {
    // [5吋/7吋動態自適應手感優化版] 基於 2026/5/21 邏輯精簡優化版
    const float k_start_boost = 0.88f;  // 起飛拉高區：拉高到 0.88，確保 312 離地前絕不肉腳
    const float k_hover_zone  = 0.22f;  // 懸停緩衝區：微調至 0.22，黏在空氣中的手感更細膩，完美壓制暴衝
    const float k_fall_safe   = 0.45f;  // 降落緩衝區：維持下降穩定度

    while (1) {
        if (!flight.throttle_armed) {
            filtered_thr = 0.0f;
            flight.current_throttle = 0;
        } else {
            // --- 搖桿物理還原為懸停中點油門 ---
            float hover_throttle = activeConfig.throttle_mid * 1000.0f; 
            float mid = hover_throttle; // 遙控器與馬達物理中點同步基準

            // 若 Flash 讀出異常，強制進入安全預設值
            if (hover_throttle < 100.0f || hover_throttle > 800.0f) {
                if(sysState.is7Inches){
                    hover_throttle = 510.0f; // 依據黑盒子日誌，預設改為最精確的 510 推力
                    mid = 530.0f;            // 同步將搖桿中心防護鎖定在 530
                } else {
                    hover_throttle = 312.0f; // 依據黑盒子日誌，預設改為最精確的 312 推力
                    mid = 370.0f;            // 同步將搖桿中心防護鎖定在 370
                }
            }

            // --- 分段歸一化 Expo 演算法，消除斜率不連續引起的斷層 ---
            float stick = (float)base_throttle;
            float expofactor = activeConfig.expo; 
            float target;

            // 依據搖桿實際處在懸停點上方或下方，進行「真·對稱中心」Expo 計算
            if (stick <= mid) {
                // 搖桿在懸停點以下：將輸入標準化至 -1.0 ~ 0.0
                float rin = (mid > 0.0f) ? ((stick - mid) / mid) : 0.0f;
                // 三次曲線混合計算
                float rcurve = (1.0f - expofactor) * rin + expofactor * (rin * rin * rin);
                // 重新映射回 0 ~ hover_throttle
                target = (1.0f + rcurve) * hover_throttle;
            } else {
                // 搖桿在懸停點以上：將輸入標準化至 0.0 ~ 1.0
                float rin = (mid < 1000.0f) ? ((stick - mid) / (1000.0f - mid)) : 0.0f;
                // 三次曲線混合計算
                float rcurve = (1.0f - expofactor) * rin + expofactor * (rin * rin * rin);
                // 重新映射回 hover_throttle ~ 1000
                target = hover_throttle + rcurve * (1000.0f - hover_throttle);
            }

            float current_k;

            // --- 自適應動態死區演算法（基於物理懸停點的比例分配） ---
            if (target >= filtered_thr) {
                // 【A. 正在推油門（上升或維持）】
                
                // 動態邊界：依據懸停點大小，自動抓取上下約 14.5% 的物理緩衝墊
                float hover_buffer_range = hover_throttle * 0.145f;
                float hover_low_boundary  = hover_throttle - hover_buffer_range;
                float hover_high_boundary = hover_throttle + hover_buffer_range;

                if (target >= hover_low_boundary && target <= hover_high_boundary) {
                    // 1. 精確懸停區：切換為極低增益（0.22），手指輕微不穩也絕對不會竄高
                    current_k = k_hover_zone;
                } else if (target < hover_low_boundary) {
                    // 2. 地面拉高階段：使用高響應（0.88）直通線性衝出離地，解決前半段反應慢的問題
                    current_k = k_start_boost;
                } else {
                    // 3. 高空大油門衝刺：恢復至標準手感響應
                    current_k = 0.60f;
                }
            } else {
                // 【B. 正在收油門（下降）】
                current_k = k_fall_safe;
            }

            // --- 執行濾波運算與輸出 ---
            filtered_thr = filtered_thr + (target - filtered_thr) * current_k;
            
            // 最終安全限幅，確保轉整型後不超出硬體 DShot/PWM 邊界
            if (filtered_thr > 1000.0f) filtered_thr = 1000.0f;
            if (filtered_thr < 0.0f) filtered_thr = 0.0f;
            
            flight.current_throttle = (int)filtered_thr;
        }
        vTaskDelay(pdMS_TO_TICKS(20)); // 維持 50Hz 飛控標準即時油門更新頻率
    }
}
void SafetyCheck_Task(void* arg) {
  while (1) {
        // 檢查是否超過 0.5 秒沒收到遙控器封包 (5000,000 微秒)
        if (esp_timer_get_time() - last_recv_time > 500000) {
            if (is_link_up)  
                is_link_up = false; // 倒旗：判定為斷線
         
            // ---【關鍵保護區】---
            if (flight.throttle_armed) { 
                // 1. 強制解除解鎖狀態
                flight.throttle_armed = false; 
                
                // 2. 物理歸零所有動力輸出，防止 Failsafe 期間馬達亂動
                base_throttle = 0;
                filtered_thr = 0;
                flight.current_throttle = 0;
                flight.target_pitch = 0; flight.target_roll = 0; flight.target_yaw = 0;
                // 3. 重置 PID，防止重新連線後積分殘留
                reset_pid_all();
               
                // 4. 直接對硬體下達停轉指令 (最高優先級)
                set_motor_pwm(0, 0, 0, 0); 
               
                Serial.println("!!! FAILSAFE: CONNECTION LOST - THROTTLE DISARMED !!!");
            }
        }
        // 每 100ms 檢查一次，比原本的 500ms 反應快 5 倍
        vTaskDelay(pdMS_TO_TICKS(100)); 
    }
}

/**
 * 上電安全檢查
 * return bool: true 代表安全(已連線且油門歸零), false 代表檢查中或有危險
 */
bool checkStartupSafety() {
    int64_t now = esp_timer_get_time();
    // 1. 檢查連線狀態 (0.5秒內要有封包)
    bool is_connected = (now - last_recv_time < 500000);
    // 2. 檢查油門是否歸零 (base_throttle 0~1000)
    // 這裡設 20 是為了容許一點點搖桿誤差，確保容易過關
    bool throttle_is_zero = (base_throttle < 20);

    if (is_connected && throttle_is_zero) {
        return true; // 安全，可以啟動
    }
    // --- 以下為未通過檢查時的提示邏輯 ---
    static uint32_t last_msg_time = 0;
    if (millis() - last_msg_time > 1000) {
        if (!is_connected) {
            if(sysState.isWifiMode)
                setHeadColor(0, 0, 1);
            else
                setHeadColor(1, 0, 1);
            is_link_up=false;
            Serial.println("Wait: Remote not connected...");
        } else if (!throttle_is_zero) {
            setHeadColor(1, 1, 0);
            is_link_up=false;
            Serial.printf("Wait: Throttle NOT ZERO (%d)! Please pull down.\n", base_throttle);
        }
        last_msg_time = millis();
    }
    // 未通過時讓 LED 快閃提醒
    digitalWrite(LED_GPIO, !digitalRead(LED_GPIO)); 
    return false;
}

void checkBootIntoOta_Task(void *pvParameters) {
    for (;;) {
        // --- 動態偵測 BOOT 鍵 (GPIO 0) ---
        if (digitalRead(0) == LOW) {
            Serial.println("push BOOT...");
            if (bootTimer == 0) 
                bootTimer = millis();
         
            if (millis() - bootTimer > 2000 && !sysState.isDevMode) {
                Serial.println("\n[安全切換] 準備進入開發模式...");
                enterDevMode(); 
            }
        } else {
            bootTimer = 0;
        }
        // 每 100ms 檢查一次就夠了，完全不吃 CPU
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// WebSerial 接收回呼
void recvMsg(uint8_t *data, size_t len) {
    String webMsg = "";
    for (int i = 0; i < len; i++) 
        webMsg += (char)data[i];
    handleCommand(webMsg);
}

void setHeadColor(bool r, bool g, bool b) {
    digitalWrite(HEAD_LED_R, r);
    digitalWrite(HEAD_LED_G, g);
    digitalWrite(HEAD_LED_B, b);
}

void updateSystemParameters() {
    // --- PID 對接 (新順序：P-I-D 為一組) ---
    // Pitch (Index 0, 1, 2)
    pid_pitch.kp = activeConfig.pitch[0];
    pid_pitch.ki = activeConfig.pitch[1];
    pid_pitch.kd = activeConfig.pitch[2];

    // Roll (Index 3, 4, 5)
    pid_roll.kp  = activeConfig.roll[0];
    pid_roll.ki  = activeConfig.roll[1];
    pid_roll.kd  = activeConfig.roll[2];

    // Yaw (Index 6, 7, 8)
    pid_yaw.kp   = activeConfig.yaw[0];
    pid_yaw.ki   = activeConfig.yaw[1];
    pid_yaw.kd   = activeConfig.yaw[2];

    Serial.printf(">>> throttle_mid=%.2f\n", activeConfig.throttle_mid);
   
    // 電壓增益校正 (Index 16)
    float v_gain = activeConfig.adjVGain; 
    if (v_gain < 0.5f || v_gain > 1.5f)
        v_gain = 1.0f; // 安全防護，避免數值異常
    // 系統狀態位元解碼 (Index 17)
    int bits = (int)(activeConfig.sys_status+0.2f);
    Serial.printf("**** activeConfig.sys_status=%04x ****\n",bits);
    sysState.g_auto_tuning_enabled = (bits & 0x01); // Bit 0 自動調優
    if(sysState.g_auto_tuning_enabled)
        clearAutoTuningResult();
    // --- Offsets 對接 (Index 9, 10, 11) ---
    P_OFFSET   = activeConfig.offsets[0] + tuningConfig.adjOffsets[0];
    R_OFFSET   = activeConfig.offsets[1] + tuningConfig.adjOffsets[1];
    YAW_OFFSET = activeConfig.offsets[2] + tuningConfig.adjOffsets[2];
    
    target_altitude = activeConfig.setHeight;

    Serial.printf("offsets[0]=%.1f offsets[1]=%.1f offsets[2]=%.1f\n",activeConfig.offsets[0],activeConfig.offsets[1],activeConfig.offsets[2]);
    Serial.printf("adjOffsets[0]=%.1f adjOffsets[1]=%.1f adjOffsets[2]=%.1f\n",tuningConfig.adjOffsets[0],tuningConfig.adjOffsets[1],tuningConfig.adjOffsets[2]);

    sysState.g_esc_calib_mode    = (bits & 0x02);        // Bit 1 ? 電調校正 : -
    sysState.g_debug_enabled     = (bits & 0x04);        // Bit 2 ? monitor_task on : -
    sysState.g_motor_test_on     = (bits & 0x08);        // Bit 3 ? 馬達測試 : -
    sysState.useDefaultPid       = (bits & 0x10);        // Bit 4 ? 使用系統預設PID : 使用 Flash PID 
    sysState.isRawData1000       = (bits & 0x0100);      // Bit 8 ? raw data 100 Hz : DMP 200Hz
    sysState.is7Inches           = (bits & 0x0200);      // Bit 9 ? 7吋槳 : 5吋槳
    sysState.isWifiMode          = (bits & 0x0400);      // Bit 10 ? WiFi : ESP-NOW
    sysState.isAltOn             = (bits & 0x0800);      // Bit 11 ? 定高開 : 高高關
    sysState.isPosOn             = (bits & 0x1000);      // Bit 12 ? 定點開 : 定點關

    sysState.is7Inches ? START_THROTTLE=START_THROTTLE_7inches : START_THROTTLE=START_THROTTLE_5inches;

    //sysState.g_auto_tuning_enabled=false;
    //sysState.useDefaultPid=false;
    //sysState.isWifiMode=true;

    sysState.g_esc_calib_mode? Serial.printf(">>> sysState.g_esc_calib_mode true\n"):Serial.printf(">>> sysState.g_esc_calib_mode false\n");
    sysState.g_auto_tuning_enabled? Serial.printf(">>> sysState.g_auto_tuning_enabled true\n"):Serial.printf(">>> sysState.g_auto_tuning_enabled false\n");
    sysState.g_debug_enabled? Serial.printf(">>> sysState.g_debug_enabled true\n"):Serial.printf(">>> sysState.g_debug_enabled false\n");
    sysState.g_motor_test_on? Serial.printf(">>> sysState.g_motor_test_on true\n"):Serial.printf(">>> sysState.g_motor_test_on false\n");
    sysState.useDefaultPid? Serial.printf(">>> sysState.useDefaultPid true\n"):Serial.printf(">>> sysState.useDefaultPid false\n");
    sysState.isRawData1000? Serial.printf(">>> sysState.isRawData1000 true\n"):Serial.printf(">>> sysState.isRawData1000 false\n");
    sysState.isWifiMode? Serial.printf(">>> sysState.isWifiMode true\n"):Serial.printf(">>> sysState.isWifiMode false\n");
    sysState.is7Inches? Serial.printf(">>> sysState.is7Inches true\n"):Serial.printf(">>> sysState.is7Inches false\n");
    sysState.isAltOn? Serial.printf(">>> sysState.isAltOn true\n"):Serial.printf(">>> sysState.isAltOn false\n");
    sysState.isPosOn? Serial.printf(">>> sysState.isPosOn true\n"):Serial.printf(">>> sysState.isPosOn false\n");
    Serial.printf(">>> target_altitude=%.2f\n",target_altitude);
    
    // 打印出來供人工檢查
    Serial.println("\n--- [FLASH PARAMETERS LOADED] ---");
    Serial.printf("Pitch PID: %.2f, %.3f, %.3f\n", pid_pitch.kp, pid_pitch.ki, pid_pitch.kd);
    Serial.printf("Roll  PID: %.2f, %.3f, %.3f\n", pid_roll.kp, pid_roll.ki, pid_roll.kd);
    Serial.printf("Yaw   PID: %.2f, %.3f, %.3f\n", pid_yaw.kp, pid_yaw.ki, pid_yaw.kd);
    Serial.printf("OFFSETS  : P:%.2f, R:%.2f, Y:%.2f\n", P_OFFSET, R_OFFSET, YAW_OFFSET);
    Serial.printf("FLIGHT   : LPF:%.1f, MaxAngle:%.1f, Expo:%.2f\n", 
                  activeConfig.lpf_freq, activeConfig.max_angle, activeConfig.expo);
    Serial.printf(">>> VGain:%.2f, Switches:%02X\n", v_gain, bits);
    Serial.println("---------------------------------\n");
}

void loop() {
    // 【情況 A：開發模式】
    if (sysState.isDevMode) {
        ArduinoOTA.handle();          // 這是無線燒錄能回應的靈魂！
        // 讓 loop 來負責這件苦差事
        if (g_request_dump) {
            dumpBlackVBox(); 
            g_request_dump = false; 
        }
        vTaskDelay(pdMS_TO_TICKS(1));  // 給予極短延遲，釋放一點 CPU 給 WebSerial
        return;                        // 跳過後面的邏輯，回到 loop 開頭繼續 handle
    }

    // if (isWifiMode) {
    //     int packetSize = udp.parsePacket();
    //     if (packetSize > 0) {
    //         uint8_t packetBuffer[64];
    //         int len = udp.read(packetBuffer, 64);
            
    //         // 自動學習來源 IP 與 Port
    //         remoteIP = udp.remoteIP();
    //         remotePort = udp.remotePort();
    //         has_remote_mac = true; 

    //         unifiedPacketHandler(packetBuffer, len);
    //     }
    // }

    // 我們不刪除 loop，而是讓它「進入長眠」，完全不占用 CPU
    // 這樣萬一之後切換到 isDevMode，loop 還能醒過來工作
    vTaskDelay(pdMS_TO_TICKS(10));
}