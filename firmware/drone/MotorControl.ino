/* 2026-05-12 馬達控制與混控模組 */
#include "DroneConfig.h"

// 1. 馬達混控輸出：根據四軸定義分配動力
// M1 (左前): CCW, M2 (右前): CW, M3 (右後): CCW, M4 (左後): CW
void outputMotorMixing(float p, float r, float y, float thr) {
    int idle = 150;
    int final_limit = SAFETY_MODE ? SAFETY_Mx_VAL : MAX_THROTTLE;

    // 取得定高補償
    if(sysState.isAltOn && mtfData.is_connected){
        alt_compensate = calculateAltCompensate(thr);
        // static float smoothed_alt_comp = 0.0f;
        // // 0.05f 的濾波係數意味著補償值會在約 20ms 內平滑達到目標值
        // // 這剛好完美對應了 50Hz 的更新週期
        // // 如果計算出的目標補償是負值 (代表正在煞車)，則緊急取消平滑，直接使用該數值
        // if (alt_compensate < 0) {
        //     smoothed_alt_comp = alt_compensate; // 立即反應，取消延遲
        // } else {
        //     // 如果是正值 (爬升補償)，才使用平滑處理
        //     smoothed_alt_comp += (alt_compensate - smoothed_alt_comp) * 0.05f;
        // }
        // alt_compensate=smoothed_alt_comp;
    } else
        alt_compensate=0.0f;

    // 限制 PID 原始輸出量，防止單軸過補償導致失控
    y = constrain(y, -150.0f, 150.0f); 
    p = constrain(p, -200.0f, 200.0f);
    r = constrain(r, -200.0f, 200.0f);

    // 套用動力補償 (根據電壓進行物理放大)
    thr = thr * sys.vComp; 
    p = p * sys.vComp;    
    r = r * sys.vComp;    
    y = y * sys.vYawComp; 

    float final_thr = thr + alt_compensate;

    // 核心混控邏輯 (依據您的馬達定義)
    // 抬頭為正(+)P，右傾為正(+)R，右旋為正(+)Y
    flight.m1_val = constrain((int)(final_thr + p + r + y), idle, final_limit); // M1 左前
    flight.m2_val = constrain((int)(final_thr + p - r - y), idle, final_limit); // M2 右前
    flight.m3_val = constrain((int)(final_thr - p - r + y), idle, final_limit); // M3 右後
    flight.m4_val = constrain((int)(final_thr - p + r - y), idle, final_limit); // M4 左後

    set_motor_pwm(flight.m1_val, flight.m2_val, flight.m3_val, flight.m4_val);
}
float calculateAltCompensate(float thr) {
    static float last_output = 0.0f;
    static float last_altitude = 0.0f;
    static float last_vertical_velocity = 0.0f;
    static float last_braking_force = 0.0f;
    static float filtered_d = 0.0f; // 【優化】D項濾波器，消除數據抖動
    static uint32_t LastReportMs = millis();
    static int16_t calculateAltCt = 0;
    static float shift_altitude = 0.0f;
    static float current_raw_v = 0.0f, vertical_velocity = 0.0f;
    float pid_dt = 0.0212f;

    // 1. 硬體防呆
    if (!sysState.hasBmpxxx && !mtfData.is_connected) return last_output;

    filtered_altitude = get_final_altitude();
    if (filtered_altitude < 0) return last_output;

    // 頻率監測
    calculateAltCt++;
    if (millis() - LastReportMs >= 1000) {
        CalculateAltHz = calculateAltCt;
        calculateAltCt = 0;
        LastReportMs = millis();
    }
    
    if (thr > (START_THROTTLE - 30)) altOn = 1;
    
    if (altOn == 1) {
        if (filtered_altitude < 0.2f) {
            altI = 0.0f; last_output = 0.0f; last_braking_force = 0.0f; filtered_d = 0.0f;
            last_altitude = filtered_altitude;
            return 0.0f;
        }

        if (thr < (START_THROTTLE - 30)) {
            last_output *= 0.5f;
            if (abs(last_output) < 0.5f) { altOn = 0; altI = 0.0f; last_braking_force = 0.0f; }
        } else {
            if (mtfData.new_alt_flag) {
                mtfData.new_alt_flag = false;
                shift_altitude = (shift_altitude * 0.5f) + (filtered_altitude * 0.5f);
                current_raw_v = (filtered_altitude - last_altitude) / pid_dt;
                vertical_velocity = (0.7f * current_raw_v) + (0.3f * last_vertical_velocity);
                last_vertical_velocity = vertical_velocity;
                mtfData.vertical_velocity = vertical_velocity;
                last_altitude = filtered_altitude;
            } else {
                shift_altitude += vertical_velocity * 0.001;
            }
            float altError = target_altitude - shift_altitude;
            
            // --- 積分學習邏輯 ---
            altI += altError * alt_ki;
            // 【優化】擴大限制，給予更強的負向修正能力，解決懸停偏高問題
            altI = constrain(altI, -60.0f, 60.0f); 

            // --- 強化剎車與 D 項濾波 ---
            // vertical_velocity 為"+" 代表上升中, 產生一個"-"項剎車
            float raw_d = -vertical_velocity * alt_kd;
            // 平滑 D 項，解決雜訊導致的數據抖動
            filtered_d = (filtered_d * 0.8f) + (raw_d * 0.2f);
            
            float penalty_brake = (shift_altitude > target_altitude) ? (shift_altitude - target_altitude) * 85.0f : 0.0f;
            float total_brake = filtered_d - penalty_brake;

            float current_braking_force;
            if (shift_altitude > target_altitude && vertical_velocity > 0.05f) {
                current_braking_force = min(total_brake, last_braking_force);
            } else {
                current_braking_force = total_brake * 0.3f;
            }
            last_braking_force = current_braking_force;

            // --- 總輸出計算 ---
            altP = altError * alt_kp;
            altD = constrain(current_braking_force, -20.0f, 20.0f);
            
            // 基礎油門偏置：如果懸停還是偏高，可以把 -15.0f 改大 (如 -20.0f)
            float hover_bias = 0.0f; 
            
            float pid_output = altP + altI + altD + hover_bias;
            last_output = constrain(pid_output, -70.0f, 70.0f);
        }
    } else {
        altI = 0.0f; last_braking_force = 0.0f; filtered_d = 0.0f;
    }
    return last_output;
}
// 2. 底層 PWM 寫入
void set_motor_pwm(int m1, int m2, int m3, int m4) {
    ledcWrite(M1_CH, throttle_to_duty(constrain(m1, 0, 1000)));
    ledcWrite(M2_CH, throttle_to_duty(constrain(m2, 0, 1000)));
    ledcWrite(M3_CH, throttle_to_duty(constrain(m3, 0, 1000)));
    ledcWrite(M4_CH, throttle_to_duty(constrain(m4, 0, 1000)));
}

// 3. 油門值轉 PWM 佔空比
uint32_t throttle_to_duty(int throttle_val) {
    uint32_t safe_thr = (uint32_t)constrain(throttle_val, 0, MAX_THROTTLE);
    return PWM_MIN_DUTY + (safe_thr * (PWM_MAX_DUTY - PWM_MIN_DUTY) / MAX_THROTTLE);
}

// 4. 電調解鎖訊號 (Arming)
void esc_arm() {
    uint32_t stop_duty = PWM_MIN_DUTY; 
    ledcWrite(0, stop_duty);
    ledcWrite(1, stop_duty);
    ledcWrite(2, stop_duty);
    ledcWrite(3, stop_duty);

    Serial.println(">>> Standard PWM 400Hz Sending 1.0ms Arm Signal...");
    delay(2000); 
}