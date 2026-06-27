/* 2026-05-12 感測器讀取與姿態解算模組 */
#include "DroneConfig.h"

// 1. MPU 中斷服務程式
void IRAM_ATTR DmpDataReady() {
    MpuInterrupt = true;
}

// 2. 靜態水平校準
/**
 * @brief 執行靜態水平校準，計算姿態與陀螺儀的初始偏移 (Offset)
 * 警告：執行時 4S 電池必須接上，且飛機必須絕對靜止放置於水平面
 */
void calibrateMpuLevel() {
    Serial.println(">>> 請確保電力已接通，且飛機靜止 3 秒...");
    delay(2000); 

    float p_sum = 0, r_sum = 0, gx_sum = 0, gy_sum = 0, gz_sum = 0;
    int samples = 500;
    int success_samples = 0;

    for (int i = 0; i < samples; i++) {
        Wire.beginTransmission(MPU_ADDR);
        Wire.write(0x3B); 
        Wire.endTransmission(false);
        Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14);

        if (Wire.available() == 14) {
            int16_t ax_raw = (int16_t)(Wire.read() << 8 | Wire.read());
            int16_t ay_raw = (int16_t)(Wire.read() << 8 | Wire.read());
            int16_t az_raw = (int16_t)(Wire.read() << 8 | Wire.read());
            float ax = ax_raw / 4096.0f;
            float ay = ay_raw / 4096.0f;
            float az = az_raw / 4096.0f;

            p_sum += atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958f;
            r_sum += atan2(ay, az) * 57.2958f;

            Wire.read(); Wire.read(); // 跳過溫度
            gx_sum += (int16_t)(Wire.read() << 8 | Wire.read());
            gy_sum += (int16_t)(Wire.read() << 8 | Wire.read());
            gz_sum += (int16_t)(Wire.read() << 8 | Wire.read());
            success_samples++;
        }
        delay(3);
    }

    if (success_samples > 0) {
        float avg_p = p_sum / success_samples;
        float avg_r = r_sum / success_samples;
       
        // 更新全域 Offset (這些會被存入 Flash 或用於運算)
        // 注意：這裡算出的 P/R 是水平偏差，GYRO 是零位偏差
        Serial.println("\n✅ 校準完成！偵測數據如下：");
        Serial.printf("📍 水平角度偏差 >> Pitch: %.2f | Roll: %.2f\n", avg_p, avg_r);
        Serial.printf("📍 陀螺儀零點 (Raw) >> X: %.1f | Y: %.1f | Z: %.1f\n", 
                      gx_sum/success_samples, gy_sum/success_samples, gz_sum/success_samples);
       
        Serial.println("--------------------------------------\n");
    } else {
        Serial.println("❌ 校準失敗：找不到感測器數據！");
    }
}

// 在控制 PID 的地方或是 Altitude_Task 中
float get_final_altitude() {
    bool has_bmp = sysState.hasBmpxxx;
    // 使用全域變數 mtfData，並檢查連線與範圍
    bool has_laser = mtfData.is_connected && mtfData.distance < 10000;

    // 情況 1：兩者皆無 (完全無高度資訊)
    if (!has_bmp && !has_laser) {
        return -1.0f; // 回傳負值代表「高度資訊不可用」
    }

    // 情況 2：只有氣壓計
    if (has_bmp && !has_laser) {
        return bmpData.filtered_alt;
    }

    // 情況 3：只有雷射
    if (!has_bmp && has_laser) {
        return mtfData.distance / 1000.0f;
    }

    // 情況 4：兩者皆有 (執行融合)
    float laser_alt_m = mtfData.distance / 1000.0f; 

    // 【新增】針對雷射數據的 EMA 濾波器，減少姿態抖動對距離讀數的影響
    static float smoothedLaserAlt = 0.0f;
    if (smoothedLaserAlt == 0.0f) smoothedLaserAlt = laser_alt_m; // 初始化
    
    // alpha 設為 0.6，平滑且不犧牲即時反應
    smoothedLaserAlt = (0.6f * laser_alt_m) + (0.4f * smoothedLaserAlt);

    // 在 8~10 米之間做一個線性融合
    if (mtfData.distance > 8000) {
        float weight = (mtfData.distance - 8000) / 2000.0f; // 權重 0~1
        return (bmpData.filtered_alt * weight) + (smoothedLaserAlt * (1.0f - weight));
    } else {
        // 8 米以下完全信任經平滑處理的雷射數據
        return smoothedLaserAlt;
    }
}

bool micolink_parse_char(struct MICOLINK_MSG* msg, uint8_t data) {
    static uint8_t state = 0;
    static uint8_t payload_index = 0;
    static uint8_t checksum = 0;

    // --- 【關鍵修正】強制同步：任何時候收到 Header 都強制重置 ---
    if (data == 0xEF) {
        state = 0;
        payload_index = 0;
        checksum = 0;
    }

    switch (state) {
        case 0: // 等待 Head
            msg->head = data;
            checksum += data;
            state = 1;
            break;
        case 1: msg->dev_id = data; checksum += data; state = 2; break;
        case 2: msg->sys_id = data; checksum += data; state = 3; break;
        case 3: msg->msg_id = data; checksum += data; state = 4; break;
        case 4: msg->seq    = data; checksum += data; state = 5; break;
        case 5: 
            msg->len = data; 
            checksum += data; 
            payload_index = 0;
            state = (msg->len > 0) ? 6 : 7; 
            break;
        case 6: // 讀取 Payload
            msg->payload[payload_index++] = data;
            checksum += data;
            if (payload_index >= msg->len) state = 7;
            break;
        case 7: // 驗證 Checksum
            state = 0; 
            return (checksum == data); 
    }
    return false;
}

uint32_t getVerticalDistanceMm(uint32_t measureDistanceMm){
    
    // 將度數轉為弧度
    float p_rad = flight.smooth_p_global * 0.0174533f; // 抬頭/點頭
    float r_rad = flight.smooth_r_global * 0.0174533f; // 左右傾斜

    // 計算補償係數 (cos(pitch) * cos(roll))
    // 當機身水平時，cos(0) = 1，係數為 1 (無影響)
    // 當傾斜時，cos值小於1，這會自動補償雷射讀到的斜邊距離
    float cos_p = cosf(p_rad);
    float cos_r = cosf(r_rad);
    float altitude_compensation = cos_p * cos_r;

    return ((uint32_t)(float)measureDistanceMm * altitude_compensation);
}

void parseMtfData() {
    static int16_t ctx = 0; // 用於控制列印頻率
    static uint32_t LastReportMs = millis();
    static int16_t MTF02P_count = 0;
    while (Serial2.available() > 0) {
        if (micolink_parse_char(&globalMsg, Serial2.read())) {
            if (globalMsg.msg_id == 0x51) {
                auto* sensorData = (MICOLINK_PAYLOAD_RANGE_SENSOR*)globalMsg.payload;

                // 應用死區 (Deadband) 與平滑濾波
                int16_t raw_vx = (abs(sensorData->flow_vel_x) < 15) ? 0 : sensorData->flow_vel_x;
                int16_t raw_vy = (abs(sensorData->flow_vel_y) < 15) ? 0 : sensorData->flow_vel_y;

                mtfData.flow_vel_x = (int16_t)((0.85f * (float)mtfData.flow_vel_x) + (0.15f * (float)raw_vx));
                mtfData.flow_vel_y = (int16_t)((0.85f * (float)mtfData.flow_vel_y) + (0.15f * (float)raw_vy));

                //mtfData.distance     = sensorData->distance;
                mtfData.distance     = getVerticalDistanceMm(sensorData->distance);
                mtfData.flow_quality = sensorData->flow_quality;
                mtfData.last_update_ms = millis();
                mtfData.is_connected = true;
                mtfData.new_pos_flag = true;
                mtfData.new_alt_flag = true;

                
                // --- 新增：每 200ms 透過 WebSerial 印出一次數據 ---
                //ctx++;
                //if (ctx>10) {
                //     // 請根據你使用的輸出方式調整，若使用 WebSerial:
                //       Serial.printf("Raw: %d mm | Vertical: %d mm | Pitch: %.1f | Roll: %.1f\n",sensorData->distance, mtfData.distance, flight.smooth_p_global, flight.smooth_r_global);
                //     Serial.printf("MTF Distance: %d mm, Qual: %d\n", mtfData.distance, mtfData.flow_quality);
                //     ctx=0;
                //}

                MTF02P_count++;
                if (millis() - LastReportMs >= 1000) {
                    MTF02PHz = MTF02P_count; 
                    MTF02P_count = 0;
                    LastReportMs = millis();
                }
            }
        }
    }
}

void Altitude_Laser_Task(void *pvParameters) {
    Serial2.begin(115200, SERIAL_8N1, MTF_RX_PIN, MTF_TX_PIN);
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xDelay = pdMS_TO_TICKS(20); 
    Serial.printf(">>>>>>>> MTF-02P task active.\n");
    while(1) {
        // 持續解析 Serial2 資料
        parseMtfData();
        
        // 斷線檢查
        if (millis() - mtfData.last_update_ms > 500) {
            mtfData.is_connected = false;
            mtfData.new_pos_flag=false;
            mtfData.new_alt_flag=false;
        } 
        //mtfData.new_pos_flag?  Serial.printf(">>> MTF-02P true.\n") : Serial.printf(">>> MTF-02P false.\n");
        vTaskDelayUntil(&xLastWakeTime, xDelay);
    }
}

// 3. 氣壓計任務 BMP388(Altitude_Task)
void Altitude_Task(void* arg) {
    const TickType_t xDelay = pdMS_TO_TICKS(20); 
    static uint32_t LastReportMs = millis();
    static float last_alt = 0.0f;
    bool ground_ref_locked = false; 
    static int16_t alt_count = 0;      // 用於統計高度計執行次數
    
    // 初始化地面氣壓基準 (BMP388 使用 performReading 來更新數據)
    if (bmp.performReading()) {
        ground_pressure = bmp.pressure / 100.0f; // BMP388 預設單位為 Pa，需轉為 hPa (與您原邏輯一致)
    } else {
        ground_pressure = 1013.25f;
    }

    while (1) {
        // BMP388 必須執行 performReading 才能獲取最新壓力值
        if (bmp.performReading()) {
            float p_now = bmp.pressure / 100.0f;
            
            if (!flight.throttle_armed) {
                if (!ground_ref_locked) {
                    ground_ref_locked = true;
                    ground_pressure = (p_now * 0.05f) + (ground_pressure * 0.95f);
                }
                bmpData.filtered_alt = 0.0f;
                last_alt = 0.0f;
                bmpData.velocity = 0.0f;
            } else {
                float ratio = constrain(p_now / ground_pressure, 0.001f, 1.0f);
                float raw_alt = 44330.0f * (1.0f - pow(ratio, 0.190295f));
                bmpData.filtered_alt = (raw_alt * 0.1) + (bmpData.filtered_alt * 0.9f);
                
                float raw_vel = (bmpData.filtered_alt - last_alt) * 100.0f; 
                bmpData.velocity = (raw_vel * 0.1f) + (bmpData.velocity * 0.9f); 
                last_alt = bmpData.filtered_alt;
            }
            isAltChange = true;
        }

        alt_count++;
        if (millis() - LastReportMs >= 1000) {
            AltHz = alt_count; 
            alt_count = 0;
            LastReportMs = millis();
        }
        vTaskDelay(xDelay); 
    }
}

// 4. 碰撞偵測保護
void collisionProtection(){
    if (flight.current_throttle < 300) return;
    // 碰撞保護：傾角超過 60 度立即停機，必須按 Reset 才能恢復
    if (!emergencyStop && (abs(flight.smooth_p_global) > 50.0f || abs(flight.smooth_r_global) > 50.0f)) {
        emergencyStop = true;
        flight.throttle_armed = false;
        set_motor_pwm(0, 0, 0, 0);
        
        Serial.println("\n!!! CRASH DETECTED - PRESS RESET BUTTON !!!");
        
        // 紅燈快閃，直到重置
        while(1) {
            digitalWrite(HEAD_LED_R, HIGH);
            digitalWrite(LED_GPIO, HIGH);
            delay(200);
            digitalWrite(HEAD_LED_R, LOW);
            digitalWrite(LED_GPIO, LOW);
            delay(200);
        }
    }
}