/* 2026-05-12 通訊協定、系統維護與 LED 燈效模組 */
#include "DroneConfig.h"

/**
 * 統一發送接口：sendToRemote
 * 用途：自動根據當前模式 (ESP-NOW 或 WiFi) 將封包傳回控制端
 */
void sendToRemote(uint8_t *data, int len) {
    if (!has_remote_mac) return; // 尚未建立連線前不發送

    if (sysState.isWifiMode) {
        // --- Wi-Fi 模式發送 ---
        udp.beginPacket(remoteIP, joystickRxPort);
        udp.write(data, len);
        udp.endPacket();
    } else {
        // --- ESP-NOW 模式發送 ---
        esp_now_send(remote_mac, data, len);
    }
}

void unifiedPacketHandler(const uint8_t *incomingData, int len, const uint8_t *mac) {
    static int16_t ctx=0;
    if (emergencyStop) return;

    // 建立 DronePacket 物件並將接收到的原始資料拷貝進去
    DronePacket packet;
    // 確保不會拷貝超過 union 的大小 (43 bytes)
    memcpy(packet.raw, incomingData, len > 43 ? 43 : len);

    last_recv_time = esp_timer_get_time();
    is_link_up = true;  // 只要有封包進來，就代表連線中

    // ========================================================
    // A. 搖桿封包 (0xAA) 核心解碼與非線性手感映射
    // ========================================================
    if (len == 6 &&  packet.ctrl.header == 0xAA) {
        // 想要飛機提早起飛、前半段反應變靈敏 ➔ 要把 expo 調高（拉直曲線）。
        // 想要飛機延後起飛、前半段溫柔消抖 ➔ 要把 expo 調低（下凹曲線）。
        uint8_t checksum = (packet.ctrl.header + packet.ctrl.throttle + 
                            packet.ctrl.yaw + packet.ctrl.pitch + packet.ctrl.roll) & 0xFF;
        if (checksum == packet.ctrl.checksum) {
            // 使用系統當前微秒時間
            int64_t now = esp_timer_get_time();
            
            // --- 1. 遙控器油門標準化 (0.0 ~ 1.0) ---
            float thr_raw = (float)packet.ctrl.throttle / 255.0f; 
            // 【連動 Expo 參數】將原本鎖死的 0.7f 替換為 activeConfig.expo，讓操作曲線可動態調校
            //float thr_expo = (activeConfig.expo * thr_raw) + ((1.0f - activeConfig.expo) * thr_raw * thr_raw * thr_raw);
            base_throttle = (int)(thr_raw * 1000.0f);

            flight.raw_pitch = (float)packet.ctrl.pitch; 
            flight.raw_roll  = (float)packet.ctrl.roll;
            // ctx++;
            // if(ctx > 50){
            //     //is_stick_centered? Serial,printf("true "):Serial.printf("false ");
            //     Serial.printf("pitch= %.1f  roll= %.1f\n",flight.raw_pitch,flight.raw_roll);
            //     ctx=0;
            // }


            // --- 2. Yaw 軸非線性解碼 ---
            float raw_yaw_stick = (float)((int)packet.ctrl.yaw - 128) / 128.0f;
            flight.target_yaw = (raw_yaw_stick * raw_yaw_stick * raw_yaw_stick) * 50.0f;

            // --- 3. Pitch 軸非線性解碼（真正連動 activeConfig.max_angle 與 expo） ---
            // raw_pitch_stick 負值(最小為-1)為上推,正值為下拉(最大為1)
            float raw_pitch_stick = -(float)((int)packet.ctrl.pitch - 128) / 128.0f;
            float pitch_curve = (activeConfig.expo * raw_pitch_stick) + ((1.0f - activeConfig.expo) * raw_pitch_stick * raw_pitch_stick * raw_pitch_stick); 
            
            static float last_target_pitch = 0;
            // current_target  負值代表 pitch 下傾
            // pos_hold_pitch 為定點的補償值, 當飛機向前移時, 代表補償要拉起機頭,pos_hold_pitch 應為 "+"
            float current_target = (pitch_curve * activeConfig.max_angle) + flight.pos_hold_pitch;

            // 限制每週期只能變化 0.5 度 (避免跳變)
            flight.target_pitch = constrain(current_target, last_target_pitch - 0.5f, last_target_pitch + 0.5f);
            last_target_pitch = flight.target_pitch;

            // --- 4. Roll 軸非線性解碼（真正連動 activeConfig.max_angle 與 expo） ---
            float raw_roll_stick = (float)((int)packet.ctrl.roll - 128) / 128.0f;
            float roll_curve = (activeConfig.expo * raw_roll_stick) + ((1.0f - activeConfig.expo) * raw_roll_stick * raw_roll_stick * raw_roll_stick);
            
            // 為定點的補償值,如果飛機往右滑時,代表右傾,所以要左傾力量拉回(pos_hold_roll要為"-"值)
            flight.target_roll = (roll_curve * activeConfig.max_angle) + flight.pos_hold_roll;

            // 內八解鎖動作判斷
            bool gesture = (packet.ctrl.throttle < 50 && packet.ctrl.yaw > 200 && 
                            packet.ctrl.pitch < 50 && packet.ctrl.roll < 50);
            static int64_t arming_start_time = 0;
            if (gesture) {
                if (arming_start_time == 0) {
                    arming_start_time = now;
                }
                if (now - arming_start_time > 800000) {
                    if (base_throttle < 60) {
                        flight.throttle_armed = !flight.throttle_armed; // 切換解鎖狀態

                        uint8_t status_packet[4];
                        status_packet[0] = 0xBB;
                        status_packet[1] = flight.throttle_armed ? 0x01 : 0x00;
                        status_packet[2] = (uint8_t)constrain(sys.current_vbat * 10, 0, 255);
                        status_packet[3] = (status_packet[0] + status_packet[1] + status_packet[2]) & 0xFF;

                        esp_now_send(remote_mac, status_packet, 4);
                        
                        if (DispCommPackets) {
                            Serial.print("TX Ack [4 bytes]: ");
                            for (int i = 0; i < 4; i++) Serial.printf("%02X ", status_packet[i]);
                            Serial.println();
                        }

                        if (flight.throttle_armed) {
                            //ground_pressure = background_pressure; 
                            //filtered_altitude=0.0f;
                            reset_pid_all(); 
                            Serial.println(">>> ARMED (Altitude Snapshotted) <<<");
                        } else {
                            Serial.println(">>> DISARMED <<<");
                        }

                        arming_start_time = now + 1000000; 
                    }
                }
            } else {
                arming_start_time = 0;
            }
        }
    }
    // ========================================================
    // B. 參數封包 (0xCC) - 接收遙控器參數並調校寫入 Flash
    // ========================================================
    else if (len == 43 && packet.config.header == 0xCC && packet.config.cmd == 0x6c) {
        Serial.printf("\n>>> [Drone Rcv 0x6C] Len:%d | Data: ", len);
        for (int i = 0; i < len; i++)
            Serial.printf("%02x ", packet.raw[i]);
        Serial.println();

        if (!flight.throttle_armed) {
            uint8_t sum = 0;
            for (int i = 0; i < 42; i++) 
                sum += packet.raw[i];

            if (sum == packet.config.checksum) {

                int old_bits = (int)activeConfig.sys_status;
                int new_bits = packet.config.params[17];
                Serial.println("\n--- [Debug: Incoming Config Params Array] ---");
                Serial.printf("Params[0-2]  (Pitch PID) : %d, %d, %d\n", packet.config.params[0], packet.config.params[1], packet.config.params[2]);
                Serial.printf("Params[3-5]  (Roll PID)  : %d, %d, %d\n", packet.config.params[3], packet.config.params[4], packet.config.params[5]);
                Serial.printf("Params[9-11] (Offsets)   : %d, %d, %d\n", packet.config.params[9], packet.config.params[10], packet.config.params[11]);
                Serial.printf("Params[17]   (sys_status): 0x%04X\n", new_bits);
                Serial.printf("setHeight : %.2f(M)\n", packet.config.params[18]);
                Serial.println("----------------------------------------------");

                // 【安全指標對齊陣列】嚴格還原並精準映射您 FlightParams 的 20 個實體成員地址
                float* param_ptrs[20] = {
                    &activeConfig.pitch[0], &activeConfig.pitch[1], &activeConfig.pitch[2],  // 0, 1, 2
                    &activeConfig.roll[0],  &activeConfig.roll[1],  &activeConfig.roll[2],   // 3, 4, 5
                    &activeConfig.yaw[0],   &activeConfig.yaw[1],   &activeConfig.yaw[2],    // 6, 7, 8
                    &activeConfig.offsets[0],&activeConfig.offsets[1],&activeConfig.offsets[2],// 9, 10, 11
                    &activeConfig.lpf_freq, &activeConfig.max_angle, &activeConfig.expo,     // 12, 13, 14
                    &activeConfig.throttle_mid, &activeConfig.adjVGain,                      // 15, 16
                    &activeConfig.sys_status,                                                // 17
                    &activeConfig.setHeight,                                                 // 18
                    &activeConfig.reserved                                                   // 19
                };

                for(int i = 0; i < 20; i++) {
                    if (i == 17){
                        if (packet.config.params[i] & 0x40) { // Bit 6: 寫入自動調優
                            saveAutoTuningResult();
                            Serial.println(">>> Bit 6 Triggered: Auto-Tuning SAVED.");
                        }

                        if (packet.config.params[i] & 0x80) { // Bit 7: 清空自動調優
                            clearAutoTuningResult();
                            Serial.println(">>> Bit 7 Triggered: Auto-Tuning CLEARED.");
                        }
                        // 清洗位元：保留 Bit 0~5 (含 Bit 4 預設模式)，抹除 6, 7 不進入 Flash
                        *param_ptrs[i] = (float)(packet.config.params[i] & 0xff3f);
                    }
                    else {
                        *param_ptrs[i] = (float)packet.config.params[i] / 100.0f;
                    }
                }

                Serial.println("\n=== [Debug: ActiveConfig Before Flash Write] ===");
                Serial.printf("Pitch PID : %.2f, %.2f, %.2f\n", activeConfig.pitch[0], activeConfig.pitch[1], activeConfig.pitch[2]);
                Serial.printf("Roll PID  : %.2f, %.2f, %.2f\n", activeConfig.roll[0], activeConfig.roll[1], activeConfig.roll[2]);
                Serial.printf("Offsets   : P:%.2f, R:%.2f, Y:%.2f\n", activeConfig.offsets[0], activeConfig.offsets[1], activeConfig.offsets[2]);
                Serial.printf("SysStatus : 0x%04X (Raw Float: %.2f)\n", (int)activeConfig.sys_status, activeConfig.sys_status);
                Serial.printf("Struct Size: %d Bytes\n", sizeof(FlightParams));
                Serial.println("================================================");

                prefs.begin("drone_cfg", false);
                prefs.putBytes("config", &activeConfig, sizeof(FlightParams));
                prefs.end();

                FlightParams verifyConfig;
                prefs.begin("drone_cfg", true);
                if (prefs.getBytesLength("config") == sizeof(FlightParams)) {
                    prefs.getBytes("config", &verifyConfig, sizeof(FlightParams));
                    Serial.println(">>> [Flash IO] Verification read successful.");
                    Serial.printf("    Verified Pitch[0]: %.2f | Verified SysStatus: 0x%04X\n", verifyConfig.pitch[0], (int)verifyConfig.sys_status);
                } else {
                    Serial.println("❌ [Flash IO ALERT] Flash data size mismatch immediately after write!");
                }
                prefs.end();

                updateSystemParameters();

                uint8_t ack[4];
                ack[0] = 0xBB;
                ack[1] = 0x00; 
                ack[2] = (uint8_t)constrain(sys.current_vbat * 10, 0, 255);
                ack[3] = (ack[0] + ack[1] + ack[2]) & 0xFF;

                if (DispCommPackets) {
                    Serial.print("TX ParamAck [4 bytes]: ");
                    for (int i = 0; i < 4; i++) Serial.printf("%02X ", ack[i]);
                    Serial.println();
                }

                sendToRemote(ack, 4);

                if ((new_bits & 0x02) != (old_bits & 0x02) || // Bit 1: 電調校正模式變更
                    (new_bits & 0x08) != (old_bits & 0x08)) { // Bit 3: 馬達測試模式變更
                    Serial.println(">>> Mode Change Detected: Restarting for Safety...");
                    delay(1000);
                    ESP.restart();
                } else {
                    reset_pid_all();
                    clearBlackBox();
                    logMsg(">>> Parameters/Tuning Updated (Live)");
                }
            } else {
                reset_pid_all();
                Serial.printf(">>> Param Checksum Error! (Calc:%02X, Recv:%02X)\n", sum, incomingData[42]);
            }
        }
    }
    // ========================================================
    // C. 參數封包 (0xCC) - 接收讀取請求，回傳四軸參數給遙控器, 43 byte
    // ========================================================
    else if (len == 4 && packet.raw[0] == 0xCC && packet.raw[1] == 0x6a) {
        DronePacket tx_packet;

        tx_packet.config.header = 0xCC;
        tx_packet.config.cmd = 0x6c;
        
        int current_bits = 0;
        if (sysState.g_auto_tuning_enabled) current_bits |= 0x01;
        if (sysState.g_esc_calib_mode)      current_bits |= 0x02;
        if (sysState.g_debug_enabled)       current_bits |= 0x04;
        if (sysState.g_motor_test_on)       current_bits |= 0x08;
        if (sysState.useDefaultPid)         current_bits |= 0x10; // 回傳 Bit 4 狀態給搖桿

        if (sysState.isRawData1000)         current_bits |= 0x0100;
        if (sysState.is7Inches)             current_bits |= 0x0200;
        if (sysState.isWifiMode)            current_bits |= 0x0400;
        if (sysState.isAltOn)               current_bits |= 0x0800;
        if (sysState.isPosOn)               current_bits |= 0x1000;

        activeConfig.sys_status = (float)current_bits;

        // 【安全指標對齊陣列】同步修正發送端，保障取值絕對不踩 Padding 邊界
        float* param_ptrs[20] = {
            &activeConfig.pitch[0],     &activeConfig.pitch[1],     &activeConfig.pitch[2],
            &activeConfig.roll[0],      &activeConfig.roll[1],      &activeConfig.roll[2],
            &activeConfig.yaw[0],       &activeConfig.yaw[1],       &activeConfig.yaw[2],
            &activeConfig.offsets[0],   &activeConfig.offsets[1],   &activeConfig.offsets[2],
            &activeConfig.lpf_freq,     &activeConfig.max_angle,    &activeConfig.expo,
            &activeConfig.throttle_mid, &activeConfig.adjVGain,     &activeConfig.sys_status, 
            &activeConfig.setHeight,    &activeConfig.reserved
        };
        //Serial.printf(">>> ********************* activeConfig.sys_status=%d, activeConfig.setHeight=%.1f\n",(int)(activeConfig.sys_status+0.1f), activeConfig.setHeight);
        for(int i = 0; i < 20; i++) {
            if (i == 17) {
                tx_packet.config.params[i] = (int16_t)(*param_ptrs[i] + 0.1f);
            } else {
                tx_packet.config.params[i] = (int16_t)round((*param_ptrs[i]) * 100.0f);
            }
        }

        uint8_t sum = 0; 
        for(int i = 0; i < 42; i++) 
            sum += tx_packet.raw[i];
        tx_packet.config.checksum = sum;

        Serial.println("\n--- [Drone Reply 0x6A] Parameters To Remote ---");
        Serial.printf("Parsed Status Bit: %04x | Checksum: %02X\n", tx_packet.config.params[17], sum);

        static uint32_t last_0x6A_reply_ms = 0;
        if(has_remote_mac) {
            if(millis() - last_0x6A_reply_ms > 1000) {
                Serial.print("TX ParamData [43 bytes]: ");
                for (int i = 0; i < 43; i++) {
                    Serial.printf("%02X ", tx_packet.raw[i]);
                    if ((i + 1) % 10 == 0) Serial.print(" "); 
                }
                Serial.println();
                sendToRemote(tx_packet.raw, 43);
                last_0x6A_reply_ms = millis();
                Serial.println(">>> Drone Reply 0x6A Sent OK.");
            }
        } else {
            Serial.println(">>> [Wait] No Remote MAC learned yet.");
        }
    }
    else if (len == 4 && packet.raw[0] == 0xCC && packet.raw[1] == 0x69) {
        clearBlackBox();
        g_led_blink_count = 6;
        Serial.println("ASR Command: Blackbox Cleared!");
    }
}

/* ================== [關鍵修正] ESP-NOW 接收回調 ================== */
// 使用 v3.0+ 的新語法：esp_now_recv_info_t
//void OnDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *incomingData, int len) {
void OnDataRecv(const uint8_t *mac, const uint8_t *incomingData, int len) {
    //if (emergencyStop) return;

    // --- [顯示接收封包] ---
    if (DispCommPackets) {
        Serial.print("RX [");
        Serial.print(len);
        Serial.print(" bytes]: ");
        for (int i = 0; i < len; i++) {
            Serial.printf("%02X ", incomingData[i]); // 使用 %02X 顯示
        }
        Serial.println();
    }
    
    // 自動學習遙控器的 MAC 地址，以便回傳數據
    if (!has_remote_mac) {
        memcpy(remote_mac, mac, 6);
        esp_now_peer_info_t peerInfo = {};
        memcpy(peerInfo.peer_addr, remote_mac, 6);
        peerInfo.channel = 0;
        peerInfo.encrypt = false;
        if (esp_now_add_peer(&peerInfo) == ESP_OK) 
            has_remote_mac = true;
    }
    unifiedPacketHandler(incomingData, len, mac);
}

void LED_Task(void* arg) {
    // 1. 初始化腳位
    pinMode(LED_GPIO, OUTPUT);
    pinMode(HEAD_LED_R, OUTPUT);
    pinMode(HEAD_LED_G, OUTPUT);
    pinMode(HEAD_LED_B, OUTPUT);

    // 小技巧：定義一個內部的顏色控制 Lambda 函式，簡化程式碼
    auto setHeadColor = [](bool r, bool g, bool b) {
        digitalWrite(HEAD_LED_R, r);
        digitalWrite(HEAD_LED_G, g);
        digitalWrite(HEAD_LED_B, b);
    };

    while (1) {
        // --- [優先級 1：電調行程校準] ---
        // 動作：紅藍警車燈極快交替閃爍 (Alarm 感覺)
        if (is_calibrating) {
            digitalWrite(LED_GPIO, HIGH);
            setHeadColor(1, 0, 0); vTaskDelay(pdMS_TO_TICKS(80));
            setHeadColor(0, 0, 1); vTaskDelay(pdMS_TO_TICKS(80));
            continue; 
        }

        // --- [優先級 2：低電壓警報] ---
        // 動作：黃色 (紅+綠) 快速閃爍
        // 判定：電壓低於 14.5V 且排除 USB 供電的 0V 情況
        if(sysState.Use4sBattery){
            if (sys.current_vbat < LowVoltThreshold && sys.current_vbat > 5.0f) {
                digitalWrite(LED_GPIO, HIGH);
                setHeadColor(1, 1, 0); vTaskDelay(pdMS_TO_TICKS(150));
                setHeadColor(0, 0, 0); vTaskDelay(pdMS_TO_TICKS(150));
                continue;
            } 
        } else if (sys.current_vbat < (LowVoltThreshold-3.7) && sys.current_vbat > 5.0f){
            digitalWrite(LED_GPIO, HIGH);
            setHeadColor(1, 1, 0); vTaskDelay(pdMS_TO_TICKS(150));
            setHeadColor(0, 0, 0); vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }

        // --- [優先級 3：ASR 指令回饋] ---
        // 動作：紫色 (紅+藍) 快閃
        if (g_led_blink_count > 0) {
            digitalWrite(LED_GPIO, !digitalRead(LED_GPIO));
            setHeadColor(1, 0, 1); vTaskDelay(pdMS_TO_TICKS(100));
            setHeadColor(0, 0, 0); vTaskDelay(pdMS_TO_TICKS(100));
            g_led_blink_count--;
            continue;
        }
        // --- [優先級 4：開發模式 (OTA)] ---
        if (sysState.isDevMode) {
            digitalWrite(LED_GPIO, HIGH);
            setHeadColor(1, 1, 1); vTaskDelay(pdMS_TO_TICKS(200));
            digitalWrite(LED_GPIO, LOW);
            setHeadColor(0, 0, 0); vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }

        // --- [優先級 5：正常連線與飛行狀態] ---
        // 🚀 修改點：直接觀測連線旗標 is_link_up (主動監測)
        if (is_link_up && has_remote_mac) {
            if (flight.throttle_armed) {
                // 解鎖 (Armed)：機頭燈實色紅燈，板載燈心跳閃爍
                setHeadColor(1, 0, 0);
                digitalWrite(LED_GPIO, HIGH); vTaskDelay(pdMS_TO_TICKS(100));
                digitalWrite(LED_GPIO, LOW);  vTaskDelay(pdMS_TO_TICKS(400));
            } else {
                // 上鎖 (Disarmed/Safe)：機頭燈實色綠燈，板載燈慢閃
                setHeadColor(0, 1, 0);
                digitalWrite(LED_GPIO, HIGH); vTaskDelay(pdMS_TO_TICKS(100));
                digitalWrite(LED_GPIO, LOW);  vTaskDelay(pdMS_TO_TICKS(2900));
            }
        } else {
            // 連線斷開 (Failsafe) 或開機未連線：機頭燈藍色慢閃，板載燈同步閃爍
            digitalWrite(LED_GPIO, HIGH); setHeadColor(0, 0, 1); vTaskDelay(pdMS_TO_TICKS(200));
            digitalWrite(LED_GPIO, LOW);  setHeadColor(0, 0, 0); vTaskDelay(pdMS_TO_TICKS(200));
            digitalWrite(LED_GPIO, HIGH); setHeadColor(0, 0, 1); vTaskDelay(pdMS_TO_TICKS(200));
            digitalWrite(LED_GPIO, LOW);  setHeadColor(0, 0, 0); vTaskDelay(pdMS_TO_TICKS(2400)); 
        }
        vTaskDelay(pdMS_TO_TICKS(10)); // 防止 Task 佔用過多 CPU
    }
}

// OTA 開發模式進入邏輯 (包含殺掉任務、釋放資源的完整步驟)
void enterDevMode() {
    if (sysState.isDevMode) return;
    // 1. 先「封口」：停止 ESP-NOW 回呼
    esp_now_unregister_recv_cb(); 
  
    sysState.isDevMode = true;
    flight.throttle_armed = false;
    set_motor_pwm(0, 0, 0, 0);
   
    Serial.println("\n[OTA模式] 正在釋放資源並啟動 WiFi...");

    // 2. 徹底清場：關閉通訊引擎並刪除飛行任務
    delay(100);
    esp_now_deinit();

    // 記錄被殺掉的時間點
    task_stopped_ms = millis();

    // 殺掉所有可能競爭 CPU 的任務，騰出記憶體給 59% 大小的 Sketch
    // 殺掉所有可能競爭 CPU 的任務，騰出記憶體給 59% 大小的 Sketch
if (tasks.blackboxTaskHandle != NULL) { vTaskDelete(tasks.blackboxTaskHandle); tasks.blackboxTaskHandle = NULL; }
if (tasks.imuTaskHandle != NULL)      { vTaskDelete(tasks.imuTaskHandle);      tasks.imuTaskHandle = NULL;      }
if (tasks.smoothTaskHandle != NULL)   { vTaskDelete(tasks.smoothTaskHandle);   tasks.smoothTaskHandle = NULL;   }
if (tasks.teleTaskHandle != NULL)     { vTaskDelete(tasks.teleTaskHandle);     tasks.teleTaskHandle = NULL;     }
if (tasks.safetyTaskHandle != NULL)   { vTaskDelete(tasks.safetyTaskHandle);   tasks.safetyTaskHandle = NULL;   }
if (tasks.monitorTaskHandle != NULL)  { vTaskDelete(tasks.monitorTaskHandle);  tasks.monitorTaskHandle = NULL;  }
if (tasks.motorsTaskHandle != NULL)   { vTaskDelete(tasks.motorsTaskHandle);   tasks.motorsTaskHandle = NULL;   }
if (tasks.altitudetaskHandle != NULL) { vTaskDelete(tasks.altitudetaskHandle); tasks.altitudetaskHandle = NULL; }
if (tasks.laserTaskHandle != NULL) { vTaskDelete(tasks.laserTaskHandle); tasks.laserTaskHandle = NULL; }
  
    // 3. 啟動網路連線
    WiFi.disconnect(true);
    WiFi.mode(WIFI_STA);

    // --- 新增固定 IP 設定區段 ---
    IPAddress Local_IP(192, 168, 137, 123);
    IPAddress Gateway(192, 168, 137, 1);
    IPAddress Subnet(255, 255, 255, 0);

    if (!WiFi.config(Local_IP, Gateway, Subnet)) {
        Serial.println("❌ Static IP Configuration Failed");
    }

    WiFi.begin(ssid, password);
  
    int retry = 0;
    while (WiFi.status() != WL_CONNECTED && retry < 25) { // 稍微放寬等待時間
        delay(500);
        Serial.print(".");
        retry++;
    }

    if (WiFi.status() == WL_CONNECTED) {
        // 4. 啟動 WebServer 與 WebSerial
        server.begin(); 
        WebSerial.begin(&server);
        WebSerial.onMessage(recvMsg);

        // 5. [關鍵修復] 配置 OTA
        ArduinoOTA.setHostname("Drone-ESP32");
       
        // --- 補上這行，確保燒錄成功後自動重啟 ---
        ArduinoOTA.setRebootOnSuccess(true); 
       
        // 如果之前有設定密碼失敗，請務必確認這行已被註釋或刪除
        // ArduinoOTA.setPassword("123"); 
        
        ArduinoOTA.begin();
        
        Serial.println("\n✅ 無線燒錄環境已就緒！");
        Serial.print("IP: ");
        Serial.println(WiFi.localIP());
       
        digitalWrite(LED_GPIO, HIGH); // 成功進入後藍燈長亮
    } else {
        Serial.println("\n❌ WiFi 連線失敗，系統重啟回歸飛行模式...");
        delay(2000);
        ESP.restart();
    }
}
