/* 2026-05-13 PID 核心運算與狀態重置模組 */
#include "DroneConfig.h"

static bool pos_state_reset_req = false;

// 專為定點 (Position Hold) 設計的 PID 計算函式 (修正版)
float update_pos_pid(PID* pid, float error, float dt) {
    // 1. 積分計算 (Anti-Windup)
    // 積分項限幅需適中，避免在風力干擾下積分過飽和導致修正過頭
    if(abs(error) > 0.05f)
        pid->integral += error * dt;
    // 增加積分衰減，防止長距離偏移後的「慣性殘留」
    pid->integral *= 0.99f;
    pid->integral = constrain(pid->integral, -3.0f, 3.0f); 
    
    // 2. 微分計算 + 強力低通濾波
    // 光流數據雜訊大，濾波係數 0.8 代表取 20% 新數據，80% 舊數據
    float derivative = (error - pid->prev_error) / dt;
    float alpha = (mtfData.flow_quality < 100) ? 0.9f : 0.7f;
    pid->filtered_derivative = (alpha * pid->filtered_derivative) + ((1.0f - alpha) * derivative);
    pid->prev_error = error;
    
    // 3. PID 輸出計算
    float output = (error * pid->kp) + (pid->integral * pid->ki) + (pid->filtered_derivative * pid->kd);
    
    // 4. 重要：輸出限幅
    // 補償角度限制在 -5度 到 5度之間，防止 PID 輸出瞬間蓋過姿態環目標導致翻機
    return constrain(output, -5.0f, 5.0f); 
}

// 專門用於定點的 PID 重置
void reset_pos_pid() {
    pid_pos_roll.integral = 0;
    pid_pos_pitch.integral = 0;
    pid_pos_roll.prev_error = 0;
    pid_pos_pitch.prev_error = 0;
    pid_pos_roll.filtered_derivative = 0;
    pid_pos_pitch.filtered_derivative = 0;
    pos_state_reset_req = true;
}

// ==========================================
// 定點功能核心：計算補償角度
// ==========================================
void applyPositionHold(float dt) {
    if (mtfData.flow_quality < 100) {
        flight.pos_hold_pitch = 0.0f;
        flight.pos_hold_roll = 0.0f;
        return;
    }
    static float current_pos_x = 0.0f;
    static float current_pos_y = 0.0f;
    static uint32_t last_mtf_ms = 0;

    // 1. 搖桿中心死區判定 (假設歸零值為 128)
    bool is_stick_idle = (abs(flight.raw_pitch - 128) < 10) && (abs(flight.raw_roll - 128) < 10);

    if (pos_state_reset_req || is_stick_idle) {
        current_pos_x = 0.0f;
        current_pos_y = 0.0f;
        last_mtf_ms = 0;
        pos_state_reset_req = false;
        // 當搖桿回中時，同時重置位置 PID 的積分項，防止殘留力量導致緩慢飄移
        pid_pos_pitch.integral = 0.0f; 
        pid_pos_roll.integral = 0.0f;
    }

    // MTF-02P 光流速度單位為 cm/s@1m，實際速度 = flow_vel * 高度(m)
    // cm/s@1m: 飛機在 1 公尺高，飛機實際每秒移動 50 公分，感測器就會輸出 50
    uint32_t now_ms = mtfData.last_update_ms;
    float mtf_dt = (last_mtf_ms > 0) ? (now_ms - last_mtf_ms) / 1000.0f : 0.02f;
    if (mtf_dt <= 0.001f || mtf_dt > 0.15f) mtf_dt = 0.02f;
    last_mtf_ms = now_ms;

    float height_m = mtfData.distance / 1000.0f;
    if (height_m < 0.3f) height_m = 0.3f;
    if (height_m > 6.0f) height_m = 6.0f;

    float vel_x_cms = (float)mtfData.flow_vel_x * height_m;
    float vel_y_cms = (float)mtfData.flow_vel_y * height_m;
    // 累計位移cm
    current_pos_x += vel_x_cms * mtf_dt;
    current_pos_y += vel_y_cms * mtf_dt;
    // 反向補償位移
    float error_x = -current_pos_x;
    float error_y = -current_pos_y;
    // error_x 已經是反相補償值cm
    float corr_pitch = update_pos_pid(&pid_pos_pitch, error_x, mtf_dt);
    float corr_roll  = update_pos_pid(&pid_pos_roll,  error_y, mtf_dt);

    flight.pos_hold_pitch = corr_pitch;
    flight.pos_hold_roll  = -corr_roll;

    // if(abs(corr_pitch)> 0.0001f || abs(corr_roll)>0.0001f)
    //     Serial.printf("P:%.2f, X:%.2f, VelX:%.2f, I:%.2f | R:%.2f, Y:%.2f, VelY:%.2f, I:%.2f\n", 
    //           flight.pos_hold_pitch, error_x, vel_x_cms, pid_pos_pitch.integral, 
    //           flight.pos_hold_roll,  error_y, vel_y_cms, pid_pos_roll.integral);

    mtfData.new_pos_flag = false;
}

/**
 * 核心 PID 運算函式
 * 1. DMP(20Hz) 與 Raw(1000Hz) 不同的微分低通濾波係數。
 * 2. 針對 Pitch/Roll 與 Yaw 不同的積分限幅 (i_out_limit)。
 * 3. 輸出斜率限制 (max_step)，防止大槳馬達瞬間爆衝。
 */

float update_pid(PID* pid, float error, float dt, float throttle, float max_step) {
    if (dt <= 0.0001f) return 0.0f; 

    // --- 【新增：起飛前防護邏輯】 ---
    // 如果油門低於起飛門檻 (約 180)，強制重置積分並跳過 PID 運算
    // 這樣可以防止機體在地面時因為摩擦力導致 I 項累積過大
    if (throttle < (START_THROTTLE-10.0f) && !sysState.is7Inches) { 
        pid->integral = 0;
        pid->prev_error = error; // 對齊誤差防止 D 項突變
        pid->last_total_out = 0; // 重置輸出基準
        return 0.0f;             // 地面不輸出 PID 修正力
    }

    // 1️⃣--- 1. P 項計算 ---
    float p_out = pid->kp * error;

    // 2️⃣--- 2. D 項計算 (動態 LPF) ---
    // 徹底移除 if(!sysState.isRawData1000) 判斷，改用動態 Alpha
    float fc = activeConfig.lpf_freq;
    if (fc < 1.0f) fc = 40.0f; // 安全預設值
    
    // 計算該時刻的 Alpha (使用傳入的 dt，確保與迴圈頻率同步)
    float alpha = (2.0f * 3.14159f * fc * dt) / (1.0f + 2.0f * 3.14159f * fc * dt);
    alpha = constrain(alpha, 0.01f, 0.8f); // D 項濾波通常建議範圍 0.01-0.8

    // 2️⃣--- 2. D 項計算 (含低通濾波與限幅) ---
    float derivative = (error - pid->prev_error) / dt;
    // 動態套用濾波
    pid->d_lpf = (derivative * alpha) + (pid->d_lpf * (1.0f - alpha));
    // // 微分低通濾波 (約 20Hz)：過濾馬達震動造成的雜訊噴發
    // if(!sysState.isRawData1000){
    //     // 係數 0.2 代表取 20% 新數據 + 80% 舊濾波值
    //     pid->d_lpf = (derivative * 0.2f) + (pid->d_lpf * 0.8f);
    // } else {
    //     // 係數從 0.2 降到 0.05，這在 1000Hz 下能過濾掉大部分的高頻雜訊
    //     pid->d_lpf = (derivative * 0.05f) + (pid->d_lpf * 0.95f);
    // }
    float d_out = pid->kd * pid->d_lpf;
    d_out = constrain(d_out, -100.0f, 100.0f);

    // 3️⃣--- 3. I 項計算 ---
    float i_out_limit =0.0f;
    if(sysState.is7Inches)
        i_out_limit = (pid == &pid_yaw) ? 180.0f : 120.0f;  // 7吋
    else
        i_out_limit = (pid == &pid_yaw) ? 20.0f : 30.0f;  // 5吋

    // 如果還沒真正離地（油門還在爬升區），或是傾角過大，強行限制 I 項累積速度
    float i_multiplier = 1.0f;
    //if (throttle < 550 && sysState.isRawData1000) i_multiplier = 0.3f; // 起飛初期只允許 30% 的積分速度，防止憋氣
    
    // Yaw 軸：解鎖就開始累積（不需要等油門高）
    // Pitch/Roll：只有在飛行中或油門夠高才累積
    if (pid == &pid_yaw) {
        // Yaw 軸：只要解鎖就累積（維持航向穩定）
        if (flight.throttle_armed && !sysState.g_auto_tuning_enabled) { 
            pid->integral += error * dt * i_multiplier;
        } else {
            pid->integral = 0;
        }
    } else {
        //  5吋,7吋機型油門門檻分流
        // bool allow_integral = false;
        // if (sysState.is7Inches) {
        //     // 7 吋大飛機：維持原本高度安全的憋氣防禦，超過門檻 50 點才開啟積分
        //     allow_integral = (throttle > (dynamic_threshold + 50.0f));
        // } else {
        //     // 5 吋小飛機：一過起飛油門線立刻解鎖積分，全力阻止橫移左偏
        //     allow_integral = (throttle >= dynamic_threshold);
        // }
        bool allow_integral = false;
        if(sysState.is7Inches)
            allow_integral = (throttle >= (dynamic_threshold + 40.0f)); // 提高門檻，給姿態穩定時間
        else
            allow_integral = (throttle >= (START_THROTTLE + 25));
        if (allow_integral && !sysState.g_auto_tuning_enabled) { 
            // 只有在姿勢誤差很小的時候才允許積分 (例如 < 10 度)，避免飛機還在翻滾時就把錯誤累積進去
            if (abs(error) < 10.0f) { 
                pid->integral += error * dt * i_multiplier;
            }
        } else {
            pid->integral = 0; // 不滿足條件強制歸零
        }

        // // Pitch/Roll：只有飛行中才累積
        // if (allow_integral && !sysState.g_auto_tuning_enabled && flight.is_flying) { 
        //     pid->integral += error * dt * i_multiplier;
        // } else {
        //     pid->integral = 0;
        // }
    }

    // 計算 I 項輸出並進行限制 (這才是有感的限制)
    float i_out = pid->ki * pid->integral;
    if(pid->ki>0){
        // i_out = constrain(i_out, -i_out_limit, i_out_limit);
        // // 反向更新 pid->integral (Anti-Windup)，防止積分無限膨脹
        // pid->integral = i_out / pid->ki; 
        float max_integral = i_out_limit / pid->ki * 1.5f;  // 放寬 50%
        pid->integral = constrain(pid->integral, -max_integral, max_integral);
    } else
        pid->integral = 0;
    // 更新誤差記錄
    pid->prev_error = error;

    // 4️⃣--- 4. 總輸出計算與「跳變防護」 ---
    float total_output = p_out + i_out + d_out;
    total_output = constrain(total_output, -250.0f, 250.0f);
    // 輸出斜率限制
    // 目的：即使 PID 算出來要 -142，如果上一次是 0，這一次強迫只能變動一小步 (例如 40)
    // 這能防止 7 吋大槳馬達瞬間爆衝造成的空中翻扣
    // const float MAX_STEP = 40.0f; // 每一次 (5ms) 允許的最大變化量
    float delta = total_output - pid->last_total_out;
    // 如果變化量太大，則進行限制
    total_output = pid->last_total_out + constrain(delta, -max_step, max_step);
    // 輸出防暴衝保護 (加在 update_pid 的 return 之前)
    if (!flight.is_flying) {
        total_output = constrain(total_output, -50.0f, 50.0f); // 離地前，PID 輸出只能微調
    }

    // 儲存本次輸出供下一拍使用
    pid->last_total_out = total_output;
    return total_output;
}

void reset_pid_all() {
    // 1. 積分項 (I) 歸零
    pid_pitch.integral = 0;  pid_roll.integral = 0;   pid_yaw.integral = 0;   

    // 2. 微分項 (D) 保護：將「上一次誤差」對齊「當前誤差」
    // 這樣在 reset 後的第一次計算：(error - prev_error) 會剛好等於 0，不會產生噴發
    pid_pitch.prev_error = flight.target_pitch - flight.smooth_p_global; 
    pid_roll.prev_error  = flight.target_roll - flight.smooth_r_global;
    pid_yaw.prev_error   = flight.target_yaw - flight.gz_global;

    // 3. 重置濾波器，讓 D 項從乾淨的角度變化開始算
    //    同步重置斜率限制的基準點, 確保起飛第一拍的輸出能直接從當前推力感出發，不被地面的舊輸出限制住
    pid_pitch.d_lpf = 0; pid_pitch.last_total_out = 0;
    pid_roll.d_lpf = 0;  pid_roll.last_total_out = 0;
    pid_yaw.d_lpf = 0;   pid_yaw.last_total_out = 0;

    // 4. 輸出歸零
    p_corr = 0; r_corr = 0; yaw_corr = 0;
}

void reset_pid_for_takeoff() {
    // 1. 積分項 (I) 歸零
    pid_pitch.integral = 0;  pid_roll.integral = 0;   pid_yaw.integral = 0;   

    // 2. 微分項 (D) 保護：將「上一次誤差」對齊「當前誤差」
    // 這樣在 reset 後的第一次計算：(error - prev_error) 會剛好等於 0，不會產生噴發
    pid_pitch.prev_error = flight.target_pitch - flight.smooth_p_global; 
    pid_roll.prev_error  = flight.target_roll - flight.smooth_r_global;
    pid_yaw.prev_error   = flight.target_yaw - flight.gz_global;

    // 3. 重置濾波器，讓 D 項從乾淨的角度變化開始算
    //    同步重置斜率限制的基準點, 確保起飛第一拍的輸出能直接從當前推力感出發，不被地面的舊輸出限制住
    pid_pitch.d_lpf = 0; pid_pitch.last_total_out = 0;
    pid_roll.d_lpf = 0;  pid_roll.last_total_out = 0;
    pid_yaw.d_lpf = 0;   pid_yaw.last_total_out = 0;
}

void checkIfPitchRollStickAtCenter(){
    static bool was_idle = true;
    // 假設 128 為中心點，根據您的 CommSystem 設定，這裡檢查 raw_pitch/roll
    bool is_pitch_idle = (abs(flight.raw_pitch - 128) < 10);
    bool is_roll_idle  = (abs(flight.raw_roll - 128) < 10);

    // 2. 執行局部重置 (只重置 Pitch/Roll，保留 Yaw)
    if (is_pitch_idle && !was_idle) {
        pid_pitch.integral = 0;
        pid_pitch.prev_error = 0; // 防止 D 項噴發
    }
    if (is_roll_idle && !was_idle) {
        pid_roll.integral = 0;
        pid_roll.prev_error = 0;
    }
}


