/* ESP32 DEVKIT 開發版本 V2.1.0 - 2026-04-13 統一通訊協議版 */
#include <esp_wifi.h> 
#include <Arduino.h>
#include <WiFi.h>
#include <Adafruit_GFX.h>    
#include <Adafruit_ST7735.h>
#include <esp_now.h>
#include <WiFiUdp.h>

#define USE_ST7735S 1        // 1: 新螢幕 ST7735S (128x160), 0: 舊版 ST7735 (128x128)
#define PRINT_DATA_SLOW false    // 正常false(不印data); true時vTaskDelay會加大,task會慢很多,方便看螢幕看data

#define ASR_CODE_ARMED    0x01
#define ASR_CODE_DISARMED 0x02

static int16_t drone_real_thr = 0;  // 🚀 儲存飛機端回傳的實測油門
static int16_t drone_yaw_corr = 0;  // 🚀 儲存飛機端回傳的 Yaw 修正量
static float drone_battery = 0.0f;  // 儲存無人機電壓

static bool is_autotune_on = false;     // 自動調優開關
static bool is_esc_calibrating = false; // 電調校正開關
static bool is_motor_testing = false;   // 馬達測試開關
static bool is_print_on = false;        // 參數列印開關
static bool isUseSysPid = false;        // 使用系統參數開關
static bool isWriteAutotune = false;
static bool isClearAutotune = false; 
static bool isStickWifiMode = true;       // wifi or esp-now

static bool isAltOn = false;            // 定高
static bool isPosOn = false;            // 定點
//static float altHeight = 1.1f;          // 家高高度

static bool isHz1000 = false;           // 1000Hz raw data模式 else 200Hz DMP
static bool isInches7 =false;           // 7吋槳模式 else 5吋
static bool isWifiTalkDrone = false;             // Wifi 開關 else esp-now
// ================== 請填入你四軸機 ESP32 的 MAC 地址 ==================
uint8_t droneList[6][6] = {
    {0x6C, 0xC8, 0x40, 0x8B, 0x48, 0x24}, // 第一台 (最原始第一台7吋,1對1 ESC)
    {0x38, 0x18, 0x2B, 0x99, 0x75, 0x04}, // 第二台 (改姿第二台5吋,4合1 ESC)
    {0x6C, 0xC8, 0x40, 0x8C, 0xF3, 0x10}, // 第三台 (Dji,9吋)
    {0x38, 0x18, 0x2B, 0x99, 0x7E, 0x5C},
    {0x38, 0x18, 0x2B, 0x99, 0x7E, 0x5C}, 
    {0x38, 0x18, 0x2B, 0x99, 0x7E, 0x5C}
};

// 搖桿發送給飛機的控制封包 (6 bytes)
struct __attribute__((packed)) ControlPacket {
    uint8_t  header;      // 0xAA
    uint8_t  throttle;    // 油門 (0-255)
    uint8_t  yaw;         // 偏航 (0-255, 128為中控)
    uint8_t  pitch;       // 俯仰
    uint8_t  roll;        // 橫滾
    uint8_t  checksum;    // Byte 0~4 的累加
};

// 飛機回傳給搖桿的狀態封包 (10 bytes)
struct __attribute__((packed)) StatusPacket {
    uint8_t  header;      // 0xBB
    uint8_t  armed;       // 解鎖狀態 (0x01:解鎖, 0x00:鎖定)
    uint8_t  battery;     // 電壓 (實測值 * 10)
    uint8_t  signal;      // 訊號品質 (0-255)
    int16_t  throttle;    // 飛機端實測油門 (2 bytes, 1000Hz 模式下非常重要)
    int16_t  yawCorr;     // 飛機端 Yaw 修正量 (2 bytes)
    uint8_t  reserved;    // 預留
    uint8_t  checksum;    // Byte 0~8 的累加
};

// 參數同步封包 (43 bytes)
struct __attribute__((packed)) ConfigPacket {
    uint8_t  header;      // 0xCC
    uint8_t  cmd;         // 0x6c:寫入, 0x6a:讀取
    int16_t  params[20];  // 40 bytes 的參數資料
    uint8_t  checksum;    // Byte 0~41 的累加
};

// 共用 Union (核心本體)
union DronePacket {
    uint8_t raw[43];      // 以最長的 ConfigPacket 為基準
    ControlPacket ctrl;   // 雖然搖桿不接收 0xAA，但發送時用它非常方便
    StatusPacket status;  // 用於解析飛機回傳的 0xBB
    ConfigPacket config;  // 用於解析或發送 0xCC
} unionPkg;

uint8_t droneMacAddress[6] = {0, 0, 0, 0, 0, 0}; // 儲存目前「已連上」的 MAC
bool is_paired = false; // 是否已經抓到其中一台
int connected_drone_index = 0; // <--- 初始化為 0 代表未連線
int scan_index = 0;          // 目前掃描到清單中的第幾個
uint32_t last_scan_time = 0; // 控制輪流發送的時間間隔
WiFiUDP udp;           // 修正 'udp' was not declared 的核心
const int droneUdpPort = 2345;    // 飛機接收控制的 Port
const int joystickUdpPort = 5432; // 遙控器獨立接收狀態的 Port

// 自定義顏色
#define ST77XX_DARKGREY 0x4208
#define ST77XX_CYAN     0x07FF

/* ================== 1. 飛控參數結構與通訊定義 ================== */
struct FlightParams {
    float pitch[3];      // Index 0:P, 1:I, 2:D
    float roll[3];       // Index 3:P, 4:I, 5:D
    float yaw[3];        // Index 6:P, 7:I, 8:D
    float offsets[3];    // 9:Pitch, 10:Roll, 11:Yaw
    float lpf_freq;      // 12
    float max_angle;     // 13
    float expo;          // 14
    float throttle_mid;  // 15
    float adjVGain;      // Index 16: 電壓校正增益 (預設 1.0)
    float sys_status;    // Index 17: 系統開關狀態 (Bitmask)
    float setHeight;     // Index 18: 定高設定高度(M)
    float reserved;      // Index 19: 預留
} activeConfig;

static int8_t currentParamIndex = -1; 
static bool isEditMode = false;
static bool showFullParamsMode = false; // 控制顯示哪種畫面
static uint32_t last_telemetry_rcv_time = 0; // 記錄最後一次收到四軸資料的時間

/* ================== DJI 搖桿配置與腳位 ================== */
struct DJI_Config { int min, max, mid; };
DJI_Config djiT = {400, 3567, 0};
DJI_Config djiY = {452, 3490, 1904};
DJI_Config djiP = {320, 3650, 1860};
DJI_Config djiR = {265, 3480, 1773};
#define MODE_PIN 14 
#define TFT_CS   15
#define TFT_DC   27
#define TFT_RST  4
#define LED_GPIO 2
#define THR_PIN 35          // 油門
#define YAW_PIN 34          // 偏航
#define PIT_PIN 33          // pitch(抬頭,下傾)
#define ROL_PIN 32          // 左右傾    
#define COMM_MODE_PIN 13  // 切換腳位：High=WiFi, Low=ESP-NOW

Adafruit_ST7735 tft = Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);
static int current_raw_avg = 0, last_throttle = 0;  
static bool is_emergency = false, OFFLINE_TEST_MODE = false, drone_is_armed = false; 
static uint8_t cur_yaw = 128, cur_pit = 128, cur_rol = 128;

/* ================== 🚀 ESP-NOW 接收回調 (v2.0.17 專用) ================== */
void OnDataRecv(const uint8_t *mac_addr, const uint8_t *incomingData, int len) {
    // 建立一個指向 union 的指標解釋數據
    int copyLen = (len > 43) ? 43 : len;
    memcpy(unionPkg.raw, incomingData, copyLen);
    DronePacket* pkg = &unionPkg;
    uint8_t *src_mac = (uint8_t *)mac_addr; 
    
    // 1. 自動掃描與綁定邏輯
    // 只有在 ESP-NOW 模式 (mac_addr 不為 NULL) 且尚未配對時執行
    if (!isStickWifiMode && src_mac != NULL && !is_paired) {
        for (int i = 0; i < 6; i++) {
            if (memcmp(src_mac, droneList[i], 6) == 0) {
                memcpy(droneMacAddress, src_mac, 6);
                is_paired = true;
                connected_drone_index = i + 1;
                Serial.printf("\n>>> [SUCCESS] Auto-Locked Drone #%d\n", connected_drone_index);
                // 連線成功後，立即要求無人機回傳參數
                requestParamsFromDrone();
                break; 
            }
        }
    }

    // 2. 判定通行證 (決定是否繼續處理此封包) 
    bool canProcess = false;
    if (isStickWifiMode) {
        // WiFi 模式由 UDP Task 導流，不檢查 MAC，直接通行
        canProcess = true; 
    } else if (is_paired && src_mac != NULL) {
        // ESP-NOW 模式需比對已綁定的 MAC 地址
        if (memcmp(src_mac, droneMacAddress, 6) == 0) {
            canProcess = true;
        }
    }

    // 3. 核心數據解析邏輯
    if (canProcess) {
        last_telemetry_rcv_time = millis();
    
        // 協議 A: 狀態回傳 (Header 0xBB)
        if (pkg->status.header == 0xBB && len == 10) {
            // 🚀 [統一校驗] 使用累加法取 LSB：(in[0]+in[1]+in[2]) & 0xFF
            uint8_t checksum = 0;
            for (int i = 0; i < 9; i++) {
                checksum += pkg->raw[i];
            }
            if (checksum == pkg->status.checksum) { 
                bool new_arm_state = (pkg->status.armed == 0x01);
                // 偵測狀態變化，觸發 ASR 語音
                if (new_arm_state != drone_is_armed) {
                    if (new_arm_state) 
                        send_asr_packet(ASR_CODE_ARMED); // 發送解鎖語音封包
                    else 
                        send_asr_packet(ASR_CODE_DISARMED); // 發送鎖定語音封包
                    new_arm_state? Serial.printf("send ARMED to ASR\n") : Serial.printf("send DISARMED to ASR\n");
                }
                drone_is_armed = new_arm_state;
                drone_battery = (float)pkg->status.battery / 10.0f;

                // B. 解析油門值
                drone_real_thr = pkg->status.throttle;

                // C. 解析 Yaw 修正量 (加上 int16_t 強制轉型，確保負數顯示正確)
                drone_yaw_corr = pkg->status.yawCorr;
            }
        }
        // 協議 B: 參數同步 (Header 0xCC)
        else if (pkg->config.header == 0xCC && len == 43) {
            uint8_t sum = 0;
            for (int i = 0; i < 42; i++) 
                sum += pkg->raw[i]; // 🚀 統一從 0 累加到 41
            if (sum == pkg->config.checksum) {
                float* fPtr = (float*)&activeConfig;
                for(int i=0; i<20; i++) {
                    if (i != 17)
                        fPtr[i] = (float)pkg->config.params[i] / 100.0f;
                    else {
                        int bits = pkg->config.params[17];
                        is_autotune_on     = bits & 0x0001;
                        is_esc_calibrating = bits & 0x0002;
                        is_print_on        = bits & 0x0004;
                        is_motor_testing   = bits & 0x0008;
                        isUseSysPid        = bits & 0x0010; //  同步系統預設 PID 狀態
                        isHz1000           = bits & 0x0100;
                        isInches7          = bits & 0x0200;
                        isWifiTalkDrone    = bits & 0x0400;
                        isAltOn            = bits & 0x0800;         // 定高
                        isPosOn            = bits & 0x1000;         // 定點
                    }
                }
                Serial.println(">>> Params Synced from Drone (Sum Check OK)");
            }
        }
    }
}

/* ================== 工具函式 ================== */
void printHexBuffer(const char* title, uint8_t* buf, int len) {
    Serial.printf(">>> %s [%d bytes]: ", title, len);
    for (int i = 0; i < len; i++) {
        if (buf[i] < 0x10) Serial.print("0"); // 補零
        Serial.print(buf[i], HEX);
        Serial.print(" "); 
    }
    Serial.println();
}

void packParams() {
    float* p = (float*)&activeConfig;
    for(int i=0; i<20; i++) {
        if (i == 17) { // 🚀 處理系統狀態位元
            int bits = 0;
            if (is_autotune_on)     bits |= 0x01;
            if (is_esc_calibrating) bits |= 0x02;
            if (is_print_on)        bits |= 0x04;
            if (is_motor_testing)   bits |= 0x08;
            if (isUseSysPid)        bits |= 0x10;
            if (isHz1000)           bits |= 0x0100;
            if (isInches7)          bits |= 0x0200;
            if (isWifiTalkDrone)    bits |= 0x0400;
            if (isAltOn)            bits |= 0x0800;         // 定高
            if (isPosOn)            bits |= 0x1000;         // 定點
            unionPkg.config.params[i] = (int16_t)bits;
        } else {
            unionPkg.config.params[i]= (int16_t)round(p[i] * 100.0f);
        }
    }
}

float* getParamPointer(uint8_t index) {
    if (index > 19) return nullptr;
    return ((float*)&activeConfig) + index;
}

void initDefaultParams() {
    // 預設參數載入 (僅限遙控器本地)
    activeConfig.pitch[0] = 0.80f; activeConfig.pitch[1] = 0.02f; activeConfig.pitch[2] = 0.08f;
    activeConfig.roll[0]  = 0.80f; activeConfig.roll[1]  = 0.02f; activeConfig.roll[2]  = 0.08f;
    activeConfig.yaw[0]   = 1.80f; activeConfig.yaw[1]   = 0.02f; activeConfig.yaw[2]   = 0.00f;
    for(int i=0; i<3; i++) 
        activeConfig.offsets[i] = 0.0f;
    activeConfig.lpf_freq = 10.0f; activeConfig.max_angle = 30.0f; 
    activeConfig.expo = 0.5f; activeConfig.throttle_mid = 0.35f;
    activeConfig.adjVGain = 1.0f;
    activeConfig.setHeight =1.1f;
    packParams(); 
}

// CMD 0x6c: 搖桿端 -> 無人機 (送出最新參數)
void sendParamsToDrone() {
    if (OFFLINE_TEST_MODE) return;
    packParams();
    unionPkg.config.header = 0xCC;
    unionPkg.config.cmd    = 0x6c; // 寫入指令

    // 這些是暫時性的動作，不存入 activeConfig
    if (isWriteAutotune) unionPkg.config.params[17] |= 0x40;
    if (isClearAutotune) unionPkg.config.params[17] |= 0x80;
    
    // 計算 Checksum (Byte 1 到 41)
    uint8_t sum = 0;
    for (int i = 0; i < 42; i++) 
        sum += unionPkg.raw[i];
    unionPkg.config.checksum = sum;

    Serial.println("\n--- Sending Config to Drone ---");
    
    if (isStickWifiMode) {
        udp.beginPacket("192.168.4.1", 2345);
        udp.write(unionPkg.raw, 43); // 傳送完整的 43 bytes
        udp.endPacket();
    } else {
        esp_now_send(droneMacAddress, unionPkg.raw, 43);
    }
    isWriteAutotune = false;
    isClearAutotune = false;
}

// CMD 0x6a: 搖桿端 -> 無人機 (要求回傳現有參數)
void requestParamsFromDrone() {
    if (OFFLINE_TEST_MODE) return;
    uint8_t buf[4]; 
    buf[0] = 0xCC; buf[1] = 0x6a; buf[2] = 0x00; 
    buf[3] = (buf[0] + buf[1] + buf[2]) & 0xFF; // 統一累加校驗
    if (isStickWifiMode) {
        udp.beginPacket("192.168.4.1", 2345);
        udp.write(buf, 4);
        udp.endPacket();
    } else {
        esp_now_send(droneMacAddress, buf, 4);
    }
    Serial.println(">>> Requesting Params from Drone (0x6a)");
}

// 要求四軸機黑盒子重新記錄資料
void requestBlackBoxClear() {
    if (OFFLINE_TEST_MODE) return;
    uint8_t buf[4]; 
    buf[0] = 0xCC; buf[1] = 0x69; buf[2] = 0x00; 
    buf[3] = (buf[1] + buf[2]) & 0xFF; // 統一累加校驗
    if (isStickWifiMode) {
        udp.beginPacket("192.168.4.1", 2345);
        udp.write(buf, 4);
        udp.endPacket();
    } else {
        esp_now_send(droneMacAddress, buf, 4);
    }
    Serial.println(">>> Requesting Blackbox Clear (0x69)");
}

/* ================== 顯示介面 A: 參數清單 ================== */
/* ================== 顯示介面 A: 參數清單 (含 sPid 修改顯示) ================== */
void drawParamPage() {
    tft.setCursor(0, 0);
    tft.setTextSize(1);
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK); 
    tft.println("PARTS | P  | I  | D "); 
    tft.drawFastHLine(0, 10, 128, ST77XX_WHITE);

    // 1. PID 矩陣 (Index 0-8)
    const char* p_labels[] = {"PIT", "ROL", "YAW"};
    for (int r = 0; r < 3; r++) { 
        tft.setCursor(2, 15 + r * 10);
        tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
        tft.print(p_labels[r]); 
        for (int c = 0; c < 3; c++) { 
            int idx = (r * 3) + c; 
            tft.setCursor(36 + c * 30, 15 + r * 10);
            if (idx == currentParamIndex) tft.setTextColor(ST77XX_BLACK, ST77XX_GREEN);
            else tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
            float* v = getParamPointer(idx);
            tft.printf("%.2f", v ? *v : 0.00f); 
        }
    }

    // 2. Offsets 區域 (Index 9, 10, 11)
    tft.drawFastHLine(0, 45, 128, ST77XX_DARKGREY); 
    tft.setCursor(2, 48);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.print("OFS:");
    for (int i = 0; i < 3; i++) {
        int idx = 9 + i;
        tft.setCursor(28 + i * 35, 48);
        if (idx == currentParamIndex) tft.setTextColor(ST77XX_BLACK, ST77XX_GREEN);
        else tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        // Yaw Offset 顯示一位，其餘兩位
        (i==2)? tft.printf("%.1f ", *getParamPointer(idx)):tft.printf("%.2f ", *getParamPointer(idx)); 
    }

    // 3. 其他參數區域 (Index 12-16)
    tft.drawFastHLine(0, 56, 128, ST77XX_DARKGREY);
    const char* o_labels[] = {"LPF", "ANG", "EXP", "MID"};
    int dy = 11; // 統一行距
    for (int i = 0; i < 4; i++) {
        int idx = 12 + i;
        int x = (i % 2) * 64;
        int y = 59 + (i / 2) * dy;
        tft.setCursor(x + 2, y);
        tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
        tft.print(o_labels[i]);
        tft.setCursor(x + 28, y); 
        if (idx == currentParamIndex) tft.setTextColor(ST77XX_BLACK, ST77XX_GREEN);
        else tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
        tft.printf("%.2f ", *getParamPointer(idx));
    }
    
    // VGN 電壓增益
    int y_line3 = 58 + 2 * dy; 
    tft.setCursor(2, y_line3);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.print("VGN");
    if (currentParamIndex == 16) tft.setTextColor(ST77XX_BLACK, ST77XX_GREEN);
    else tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setCursor(28, y_line3);
    tft.printf("%.2f ", activeConfig.adjVGain);

    // 定高高度
    tft.setCursor(64, y_line3);
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.print("ALT");
    if (currentParamIndex == 18) tft.setTextColor(ST77XX_BLACK, ST77XX_GREEN);
    else tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK);
    tft.setCursor(92, y_line3);
    tft.printf("%.2f ", *getParamPointer(18));

    tft.drawFastHLine(0, 90, 128, ST77XX_DARKGREY); // 橫線下移
    tft.setCursor(2, 93);
    tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
    tft.printf("AH: %s    PK: %s", isAltOn ? "ON " : "OFF", isPosOn ? "ON " : "OFF");


    // 4. 底部開關與動作狀態區 (2026-04-13 最終對齊版)
    tft.drawFastHLine(0, 102, 128, ST77XX_DARKGREY);
    
    // 第一排：電調與馬達測試
    tft.setCursor(1, 105);
    tft.setTextColor(is_esc_calibrating ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("EsCal:%s", is_esc_calibrating ? "ON " : "OFF");
    tft.setCursor(68, 105);
    tft.setTextColor(is_motor_testing ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("Mtst:%s", is_motor_testing ? "ON " : "OFF");

    // 第二排：自動調優與系統 PID 開關
    tft.setCursor(1, 115); 
    tft.setTextColor(is_autotune_on ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("ATun :%s", is_autotune_on ? "ON " : "OFF");
    tft.setCursor(68, 115);
    if (currentParamIndex == 17) tft.setTextColor(ST77XX_BLACK, ST77XX_GREEN);
    else tft.setTextColor(isUseSysPid ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("sPid:%s", isUseSysPid ? "ON " : "OFF");

    // 第三排：自動調優的動作觸發 (Write / Clear)
    tft.setCursor(1, 125);
    tft.setTextColor(isWriteAutotune ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("Writ :%s", isWriteAutotune ? "YES" : "NO ");
    tft.setCursor(68, 125);
    tft.setTextColor(isClearAutotune ? ST77XX_RED : ST77XX_RED, ST77XX_BLACK);
    tft.printf("Clea:%s", isClearAutotune ? "YES" : "NO ");

    // 第四排：參數列印開關與底部提示
    tft.setCursor(1, 135);
    tft.setTextColor(is_print_on ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("PRINT:%s", is_print_on ? "ON " : "OFF");

    tft.setCursor(68, 135); // 右側位置
    tft.setTextColor(isHz1000 ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("1000:%s", isHz1000 ? "ON " : "OFF");

    // 第五排 (原本 155 行的位置)：放 inch7 與 wifi
    tft.setCursor(1, 146);
    tft.setTextColor(isInches7 ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("Inch7:%s", isInches7 ? "ON " : "OFF");

    tft.setCursor(68, 146); // 右側位置
    tft.setTextColor(isWifiTalkDrone ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.printf("Wifi:%s", isWifiTalkDrone ? "ON " : "OFF");
    
}
/* ================== 顯示介面 B: 飛行面板 ================== */
void drawFlightPage() {
    bool is_link_up = (millis() - last_telemetry_rcv_time < 1500);
    if (OFFLINE_TEST_MODE) is_link_up = true;

    // --- 🚀 [佈局校正] ---
    int volt_x = 97; int bar_max_w = 118; int warning_w = 108; 
    static bool last_link_state = false;
    if (is_link_up && !last_link_state) tft.fillRect(0, 70, 128, 50, ST77XX_BLACK);
    last_link_state = is_link_up; 

    tft.setCursor(1, 5); tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK); 
    if (is_paired) {
        if(isStickWifiMode)
            tft.printf("ID:%d %-8s", connected_drone_index, OFFLINE_TEST_MODE ? "TEST-W" : "ONLINE-W");
        else
            tft.printf("ID:%d %-8s", connected_drone_index, OFFLINE_TEST_MODE ? "TEST-N" : "ONLINE-N");
    }else{
        if(isStickWifiMode)
            tft.print("ID:? SCANNING-W ");
        else
            tft.print("ID:? SCANNING-N ");
    }

    if (is_link_up) {
        tft.setCursor(volt_x, 5); 
        tft.setTextColor(drone_battery < 14.8f ? ST77XX_RED : ST77XX_GREEN, ST77XX_BLACK);
        tft.printf("%.1fV", drone_battery);
    }

    tft.setCursor(1, 20);
    if (!is_link_up) {
        tft.setTextColor(ST77XX_RED, ST77XX_BLACK); tft.print("LINK: DISCONNECTED!!"); 
        tft.fillRect(10, 80, warning_w, 40, ST77XX_RED); 
        tft.setCursor(20, 92); tft.setTextColor(ST77XX_WHITE); tft.setTextSize(2); tft.print("NO LINK");
        tft.setTextSize(1); 
    } else {
        tft.setTextColor(ST77XX_GREEN, ST77XX_BLACK); tft.print("LINK: CONNECTED OK   "); 
    }

    tft.setCursor(1, 35); tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK); 
    tft.printf("Y:%3d P:%3d R:%3d", cur_yaw, cur_pit, cur_rol);

    if (USE_ST7735S) {
        uint8_t tx_throttle = (uint8_t)map(last_throttle, 0, 1000, 0, 255);
        tft.setCursor(1, 50); tft.setTextColor(0xF81F, ST77XX_BLACK); 
        tft.printf("THR_TX: %3d (NEED<10)", tx_throttle);
    }

    int bar_y = 60; 
    tft.drawRect(5, bar_y, bar_max_w, 15, ST77XX_WHITE);
    int fill_w = map(last_throttle, 0, 1000, 0, bar_max_w - 4);
    tft.fillRect(7, bar_y + 2, fill_w, 11, ST77XX_CYAN);
    tft.fillRect(7 + fill_w, bar_y + 2, (bar_max_w - 4) - fill_w, 11, ST77XX_BLACK);

    if (is_link_up) {
        int text_y = 100;
        tft.setCursor(1, text_y); tft.setTextColor(ST77XX_MAGENTA, ST77XX_BLACK);
        tft.printf("TX_T: %3d%%", last_throttle / 10);
        tft.setCursor(68, text_y); tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK);
        tft.printf("DRN_T:%4d", drone_real_thr);
        tft.setCursor(1, text_y + 12); 
        tft.setTextColor(abs(drone_yaw_corr) > 50 ? ST77XX_RED : ST77XX_YELLOW, ST77XX_BLACK);
        tft.printf("YawCorr: %4d", drone_yaw_corr);
    }

    tft.setCursor(1, 125); tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.print("ATUNE: ");
    tft.setTextColor(is_autotune_on ? ST77XX_GREEN : ST77XX_RED, ST77XX_BLACK);
    tft.print(is_autotune_on ? "ON " : "OFF");

    // 🚀 顯示是否使用系統預設 PID (isUseSysPid)
    tft.setCursor(68, 125); // 移到右半邊顯示
    tft.setTextColor(ST77XX_YELLOW, ST77XX_BLACK);
    tft.print("sysPid:");
    if (isUseSysPid) {
        tft.setTextColor(ST77XX_CYAN, ST77XX_BLACK); // 預設模式用青色標示
        tft.print("ON");
    } else {
        tft.setTextColor(ST77XX_WHITE, ST77XX_BLACK); // 使用 Flash 參數用白色
        tft.print("OFF");
    }

    tft.setCursor(5, (USE_ST7735S ? 150 : 115));
    if (is_link_up) {
        tft.setTextColor(drone_is_armed ? ST77XX_RED : ST77XX_GREEN, ST77XX_BLACK);
        tft.print(drone_is_armed ? ">>> DRONE ARMED <<<" : "   DRONE LOCKED    ");
    } else {
        tft.setTextColor(ST77XX_DARKGREY, ST77XX_BLACK);
        tft.print("WAITING FOR DRONE...");
    }
}

/* ================== 任務系統 ================== */
void display_task(void* arg) {
    #if USE_ST7735S
        tft.initR(INITR_BLACKTAB); tft.setRotation(0); 
    #else
        tft.initR(INITR_144GREENTAB); tft.setRotation(1); 
    #endif
    tft.fillScreen(ST77XX_BLACK);
    bool last_mode = false;
    while (1) {
        if (showFullParamsMode != last_mode) { tft.fillScreen(ST77XX_BLACK); last_mode = showFullParamsMode; }
        if (showFullParamsMode) drawParamPage();
        else drawFlightPage();
        vTaskDelay(pdMS_TO_TICKS(100)); 
    }
}

void send_asr_packet(uint8_t trigger_code) {
    uint8_t packet[3];
    packet[0] = 0x5A; packet[1] = trigger_code; packet[2] = packet[0] ^ packet[1]; 
    Serial2.write(packet, 3);
}

void asr_task(void* arg) {
    while (1) {
        if (Serial2.available() >= 3) {
            if (Serial2.peek() != 0xAA) { Serial2.read(); continue; }
            uint8_t head =Serial2.read(); uint8_t cmd = Serial2.read(); uint8_t cs = Serial2.read();
            if (cmd == cs && !drone_is_armed) {
                if (!isEditMode) { if (cmd == 0xBF) isEditMode = true; } 
                else {
                    switch (cmd) {
                        case 0x74: is_autotune_on       = true;     break;
                        case 0x78: is_autotune_on       = false;    break;
                        case 0x75: is_esc_calibrating   = true;     break;
                        case 0x79: is_esc_calibrating   = false;    break;
                        case 0x76: is_print_on          = true;     break;
                        case 0x7A: is_print_on          = false;    break;
                        case 0x77: is_motor_testing     = true;     break;
                        case 0x7B: is_motor_testing     = false;    break;
                        case 0x81: isUseSysPid          = true;     break;
                        case 0x82: isUseSysPid          = false;    break;
                        case 0x83: isWriteAutotune      = true;     break;
                        case 0x84: isClearAutotune      = true;     break;
                        case 0x85: isWriteAutotune      = false;    break;
                        case 0x86: isClearAutotune      = false;    break;
                        case 0x87: isHz1000             = true;     break;
                        case 0x88: isInches7            = true;     break;
                        case 0x89: isWifiTalkDrone      = true;     break;
                        case 0x8A: isHz1000             = false;    break;
                        case 0x8B: isInches7            = false;    break;
                        case 0x8C: isWifiTalkDrone      = false;    break;
                        case 0x8D: isAltOn              = true;     break;
                        case 0x8E: isAltOn              = false;    break;
                        case 0x8F: isPosOn              = true;     break;
                        case 0x7F: isPosOn              = false;    break;

                        case 0x7C: if(is_esc_calibrating) last_throttle = 1000; break;
                        case 0x7D: if(is_esc_calibrating) last_throttle = 0; break;
                        case 0x7E: currentParamIndex = 16; break;
                        case 0x80: currentParamIndex = 18; break;   // 定高高度
                        case 0x72: isEditMode = false; showFullParamsMode = false; currentParamIndex = -1; break;
                        case 0x6B: showFullParamsMode = true; break; 
                        case 0x6A: requestParamsFromDrone(); showFullParamsMode = true; break;     
                        case 0x6C: sendParamsToDrone(); break;
                        case 0xBF: Serial.printf("ASR ok\n"); break;
                        default:
                            if (cmd >= 0x40 && cmd <= 0x53) 
                                currentParamIndex = cmd - 0x40;
                            else if (currentParamIndex != -1) {
                                float* pVal = getParamPointer(currentParamIndex);
                                //Serial.printf(">>> pVal=%.1f\n", *pVal);
                                if (pVal) {
                                    switch (cmd) {
                                        case 0x54: *pVal += 1.0f; break; case 0x55: *pVal -= 1.0f; break;
                                        case 0x56: *pVal += 0.5f; break; case 0x57: *pVal -= 0.5f; break;
                                        case 0x58: *pVal += 0.1f; break; case 0x59: *pVal -= 0.1f; break;
                                        case 0x5A: *pVal += 0.05f; break; case 0x5B: *pVal -= 0.05f; break;
                                        case 0x5C: *pVal += 0.01f; break; case 0x5D: *pVal -= 0.01f; break;
                                        case 0x5E: *pVal += 5.0f; break; case 0x5F: *pVal -= 5.0f; break;
                                        case 0x60: *pVal += 10.0f; break; case 0x61: *pVal -= 10.0f; break;
                                        case 0x62: *pVal += 0.02f; break; case 0x63: *pVal -= 0.02f; break;
                                        case 0x64: *pVal += 0.03f; break; case 0x65: *pVal -= 0.03f; break;
                                        case 0x66: *pVal += 0.04f; break; case 0x67: *pVal -= 0.04f; break;

                                        case 0xAC: *pVal += 0.06f; break; case 0xAD: *pVal -= 0.06f; break;
                                        case 0xAE: *pVal += 0.07f; break; case 0xAF: *pVal -= 0.07f; break;
                                        case 0xB0: *pVal += 0.08f; break; case 0xB1: *pVal -= 0.08f; break;
                                        case 0xB2: *pVal += 0.09f; break; case 0xB3: *pVal -= 0.09f; break;
                                        
                                        case 0x90: *pVal += 0.2f; break; case 0x91: *pVal -= 0.2f; break;
                                        case 0x92: *pVal += 0.3f; break; case 0x93: *pVal -= 0.3f; break;
                                        case 0x94: *pVal += 0.4f; break; case 0x95: *pVal -= 0.4f; break;
                                        case 0x96: *pVal += 0.6f; break; case 0x97: *pVal -= 0.6f; break;
                                        case 0x98: *pVal += 0.7f; break; case 0x99: *pVal -= 0.7f; break;
                                        case 0x9A: *pVal += 0.8f; break; case 0x9B: *pVal -= 0.8f; break;
                                        case 0x9C: *pVal += 0.9f; break; case 0x9D: *pVal -= 0.9f; break;
                                        case 0x9E: *pVal += 2.0f; break; case 0x9F: *pVal -= 2.0f; break;
                                        case 0xA0: *pVal += 3.0f; break; case 0xA1: *pVal -= 3.0f; break;
                                        case 0xA2: *pVal += 4.0f; break; case 0xA3: *pVal -= 4.0f; break;
                                        case 0xA4: *pVal += 6.0f; break; case 0xA5: *pVal -= 6.0f; break;
                                        case 0xA6: *pVal += 7.0f; break; case 0xA7: *pVal -= 7.0f; break;
                                        case 0xA8: *pVal += 8.0f; break; case 0xA9: *pVal -= 8.0f; break;
                                        case 0xAA: *pVal += 9.0f; break; case 0xAB: *pVal -= 9.0f; break;
                                        
                                        case 0xBA: *pVal += 50.0f; break; case 0xBB: *pVal -= 50.0f; break;

                                        case 0x68: *pVal = 0.0f; break;
                                    }
                                }
                            }
                            break;
                    }
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void joystick_task(void* arg) {
    const float alpha = 0.3;
    static float fT = 1611, fY = 1926, fP = 1926, fR = 1926;
    while(1) {
        fT = (fT * (1.0 - alpha)) + (analogRead(THR_PIN) * alpha);
        fY = (fY * (1.0 - alpha)) + (analogRead(YAW_PIN) * alpha);
        fP = (fP * (1.0 - alpha)) + (analogRead(PIT_PIN) * alpha);
        fR = (fR * (1.0 - alpha)) + (analogRead(ROL_PIN) * alpha);
        last_throttle = constrain(map((int)fT, djiT.min, djiT.max, 0, 1000), 0, 1000);
        auto proc = [](float v, DJI_Config c) {
            int o = (v <= c.mid) ? map((int)v, c.min, c.mid, 0, 128) : map((int)v, c.mid, c.max, 128, 255);
            return (uint8_t)constrain(abs(o-128)<8 ? 128 : o, 0, 255);
        };
        cur_yaw = proc(fY, djiY); cur_pit = proc(fP, djiP); cur_rol = proc(fR, djiR);

        if (!OFFLINE_TEST_MODE) {
            DronePacket txPkg;
            txPkg.ctrl.header   = 0xAA;
            txPkg.ctrl.throttle = (uint8_t)map(last_throttle, 0, 1000, 0, 255);
            txPkg.ctrl.yaw      = cur_yaw;
            txPkg.ctrl.pitch    = cur_pit;
            txPkg.ctrl.roll     = cur_rol;
            bool connection_lost = (millis() - last_telemetry_rcv_time > 1500);
            // 在無人機的架構中，遙控器絕對不能因為自己沒收到回傳數據，就主動發送油門歸零的指令。
            // 失控保護（FailSafe）必須由飛機端自主判定。
            //if (is_emergency || connection_lost) { 
            if (is_emergency) {     
                txPkg.ctrl.throttle = 0; 
                txPkg.ctrl.yaw = 128; 
                txPkg.ctrl.pitch = 128; 
                txPkg.ctrl.roll = 128; 
            }

            uint8_t sum = 0;
            for (int i = 0; i < 5; i++) 
                sum += txPkg.raw[i];
            txPkg.ctrl.checksum = sum;

            if (isStickWifiMode) {
                // --- WiFi UDP 發送 ---
                if (WiFi.status() == WL_CONNECTED) {
                    // 飛機 AP 模式預設 IP 為 192.168.4.1
                    udp.beginPacket("192.168.4.1", droneUdpPort); 
                    udp.write(txPkg.raw, 6);
                    udp.endPacket();
                }
            } else {
                if (is_paired) 
                    esp_now_send(droneMacAddress, txPkg.raw, 6);
                else if (millis() - last_scan_time > 200) {
                    scan_index = (scan_index + 1) % 6; 
                    last_scan_time = millis();
                    esp_now_send(droneList[scan_index], txPkg.raw, 6);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20)); 
    }
}

void telemetry_task(void* arg) {
    uint8_t udpBuffer[64];
    while(1) {
        if(isStickWifiMode) {
            // --- WiFi UDP 接收點 ---
            int packetSize = udp.parsePacket();
            if (packetSize > 0) {
                //Serial.printf("🎯 [UDP RECEIVED] Inside hardware! Size = %d bytes\n", packetSize);
                int len = udp.read(udpBuffer, 64);
                
                if (!is_paired) {
                    is_paired = true;
                    connected_drone_index = 99; // 99 代表 WiFi 專用代號
                    Serial.println(">>> [WiFi SUCCESS] Connected via UDP");
                    
                    // 🚀【重要補強】：Wi-Fi 連線成功的第一微秒，主動要求飛機同步 PID 參數！
                    requestParamsFromDrone(); 
                }
                
                // 🔍 檢查狀態包
                //Serial.printf("Header Byte: 0x%02X\n", udpBuffer[0]);
                
                // 手動呼叫，MAC 傳入 NULL
                OnDataRecv(NULL, udpBuffer, len); 
                last_telemetry_rcv_time = millis(); // 🌍 實時刷新全域時間
            }
        }
        if (!OFFLINE_TEST_MODE && (millis() - last_telemetry_rcv_time > 1500)) {
            if (drone_is_armed) drone_is_armed = false; 
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void led_task(void* arg) {
    pinMode(LED_GPIO, OUTPUT);
    while(1) { digitalWrite(LED_GPIO, !digitalRead(LED_GPIO)); vTaskDelay(pdMS_TO_TICKS(500)); }
}

void setup() {
    Serial.begin(115200); 
    Serial2.begin(9600, SERIAL_8N1, 16, 17);
    pinMode(COMM_MODE_PIN, INPUT_PULLUP); // 預設為 high(wifi mode)

    initDefaultParams(); pinMode(MODE_PIN, INPUT_PULLUP);
    delay(100); // 等待電位穩定
    isStickWifiMode = (digitalRead(COMM_MODE_PIN) == HIGH);

    if (digitalRead(MODE_PIN) == LOW) OFFLINE_TEST_MODE = true;
    analogReadResolution(12);
    if (!OFFLINE_TEST_MODE) {
        if (isStickWifiMode) {
            // ================== [ 模式 A: WiFi 模式 ] ==================
            // 對應飛機端的 AP 模式，遙控器作為 Station 連接
            WiFi.mode(WIFI_STA);
            WiFi.begin("ESP32-DRONE-01", "1234567890"); // 對應飛機端的 SSID 與 密碼

            int timeoutCounter = 0;
            while (WiFi.status() != WL_CONNECTED) {
                delay(500);
                Serial.print(".");
                timeoutCounter++;
                
                // 防禦機制：萬一 8 秒內沒連上，強制重新發起 begin 握手
                if (timeoutCounter > 16) { 
                    Serial.println("\n⚠️ Connection timeout, re-initiating WiFi.begin()...");
                    WiFi.begin("ESP32-DRONE-01", "1234567890");
                    timeoutCounter = 0;
                }
            }

            Serial.println("\n✅ [SUCCESS] Connected to Drone AP!");
            Serial.print(">>> Joystick Local IP: ");
            Serial.println(WiFi.localIP()); // 🌍 這裡必須印出 192.168.4.X 的實體 IP

            udp.begin(joystickUdpPort); // 搖桿端也要 begin 才能收封包
            Serial.println(">>> [WiFi Mode] SYSTEM ONLINE. UDP Listener Active on Port 5432.");
        } else {
            WiFi.mode(WIFI_STA); 
            WiFi.disconnect();
            esp_now_init();
            esp_now_register_recv_cb(OnDataRecv);
            for (int i = 0; i < 6; i++) {
                esp_now_peer_info_t peerInfo; 
                memset(&peerInfo, 0, sizeof(peerInfo));
                memcpy(peerInfo.peer_addr, droneList[i], 6);
                peerInfo.channel = 1; 
                peerInfo.encrypt = false;
                esp_now_add_peer(&peerInfo);
            }
            Serial.println(">>> [ESP-NOW Mode] Initialized.");
        }
    }
    xTaskCreatePinnedToCore(display_task, "Display", 4096, NULL, 1, NULL, 1);
    xTaskCreate(led_task, "LED", 2048, NULL, 1, NULL);
    xTaskCreate(joystick_task, "Joy", 4096, NULL, 5, NULL);
    xTaskCreate(telemetry_task, "Tele", 3072, NULL, 4, NULL);
    xTaskCreate(asr_task, "ASR", 3072, NULL, 3, NULL);
}

void loop() { delay(1000); }