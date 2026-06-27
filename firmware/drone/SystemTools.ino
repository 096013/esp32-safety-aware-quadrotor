/* 2026-05-13 系統診斷、黑盒子、電力補償與自動調優工具模組 */
#include "DroneConfig.h"

void getVoltageCompFactor() {
    float base_v, min_v;

    if (sysState.Use4sBattery) {
        // --- 5, 7 吋機 (4S 專屬動力學參數) ---
        base_v = 16.2f; 
        min_v  = 13.5f; 
    } else {
        // --- 5 吋機 (3S 專屬動力學參數) ---
        base_v = 12.2f; // 基於黑盒子日誌動態調降基準點，平緩中段斜率
        min_v  = 9.8f;
    }

    if (sys.current_vbat < min_v){
        sys.vComp = 1.0f;
        sys.vYawComp = 1.0f;
        return; 
    } 
   
    // 1. 計算 Pitch/Roll 的非線性電壓補償
    float v_ratio = base_v / sys.current_vbat;
    float comp;

    if (sysState.Use4sBattery) {
        // 5,7 吋機維持原本的「二次方暴力補償」，確保大槳在低電壓時仍有力道(目前都用這)
        comp = v_ratio * v_ratio; 
        float max_limit_4s = 1.45f;
        sys.vComp = constrain(comp, 0.85f, max_limit_4s);
    } else {
        // 5 吋機改用「平方根（開根號）平滑補償」，徹底消除中段暴衝與冰面飄移感
        comp = sqrtf(v_ratio); 
        float max_limit_3s = 1.12f; // 嚴格限幅，高推重比機型增益絕不溢出
        sys.vComp = constrain(comp, 0.90f, max_limit_3s);
    }

    // 2. 計算 Yaw 的線性補償 (依據兩台飛機的轉動慣量，分流權重)
    if (sysState.Use4sBattery) {
        // 7 吋機需要較強的 Yaw 補償鎖定航向
        sys.vYawComp = 1.0f + (base_v - sys.current_vbat) * 0.05f;
        sys.vYawComp = constrain(sys.vYawComp, 1.0f, 1.25f);
    } else {
        // 5 吋機慣性小，收斂 Yaw 補償權重（由 0.05 降至 0.035），防範低電壓時的 Yaw 軸過補震盪
        sys.vYawComp = 1.0f + (base_v - sys.current_vbat) * 0.035f;
        sys.vYawComp = constrain(sys.vYawComp, 1.0f, 1.15f);
    }
    //Serial.printf("vcmp=%.2f %.2f\n", sys.vComp ,sys.vYawComp);
}

/**
 * 電調校準安全門禁系統
 * 核心目標：絕對禁止 4S 電池插電時進行電調校正，同時確保分壓電阻已正確焊接。
 * 通行憑證：偵測到穩定的 USB 倒灌電壓 (Mean 150~950) 且無動力電池高壓。
 * return bool: true 代表安全(電池已拔且線路正常), false 代表危險或未就緒
 */
bool isVoltageDividerVerified() {
    float currentMean = 0;
    float currentVar = 0;
    const int samples = 150; // 增加樣本數以確保統計數據極其穩定
    float sum = 0, sumSq = 0;

    // 1. 執行高速統計採樣
    for (int i = 0; i < samples; i++) {
        float raw = (float)analogRead(VOLTAGE_PIN);
        sum += raw;
        sumSq += raw * raw;
        delayMicroseconds(400); // 總採樣時間約 60ms，反應迅速
    }

    currentMean = sum / samples;
    currentVar = (sumSq / samples) - (currentMean * currentMean);

    // --- [ 三道絕對防線判定 ] ---
    // 🛑 第一道防線：穩定度攔截 (判定線路是否懸空)
    // 只要有接上分壓電阻，Variance(方差) 實測應在 100 以內。
    // 若方差過大，代表腳位正在接收環境雜訊，極可能為虛焊或未接線。
    if (currentVar > 100.0f) {
        Serial.printf("\n[❌ 安全攔截] 線路訊號不穩 (Var: %.2f)！請檢查分壓電阻焊接狀態。\n", currentVar);
        return false;
    }
    // 🛑 第二道防線：動力電絕對攔截 (防止電池誤插)
    // 您的實測 4S 電池讀值為 2655。我們將 1000 定義為「動力電死線」。
    // 只要 Mean > 1000，代表外接電池可能存在，絕對禁止發送 1000us 訊號。
    if (currentMean > 1000.0f) {
        Serial.println("\n**************************************************");
        Serial.printf("[🚨 極度危險] 偵測到強大外部電力 (Mean: %.1f)！\n", currentMean);
        Serial.println(">>> 警告：偵測到電池未拔！為了安全，系統已鎖死校準功能。");
        Serial.println(">>> 請先拔除 4S 動力電池，僅使用 USB 供電進行校準！");
        Serial.println("**************************************************");
        return false;
    }
    // ✅ 第三道防線：USB 倒灌特徵通行 (確認安全環境)
    // 您的實測 USB 倒灌值為 552。我們設定 150 ~ 950 為「安全校準視窗」。
    // 這個區間既能容忍 USB 電壓波動，又能確保「分壓電阻確實存在」。
    if (currentMean > 150.0f && currentMean < 950.0f) {
        Serial.printf("\n[✅ 安全通過] 偵測到 USB 倒灌特徵 (Mean: %.1f)。\n", currentMean);
        Serial.println(">>> 判定動力電池已拔除，分壓線路正常，准許執行電調校準。");
        return true;
    }
    // 🛑 第四道防線：零電位攔截 (防止安全機制失效)
    // 如果讀值接近零 (<150)，代表分壓電阻沒接，安全機制無法判斷電壓，必須攔截。
    if (currentMean <= 150.0f) {
        Serial.println("\n[❌ 安全攔截] 讀值接近零。分壓線路未連接，安全檢查無法執行，禁止校準。");
        return false;
    }
    // 其他未知異常一律不予通行
    Serial.printf("\n[❌ 安全攔截] 未知讀值範圍 (Mean: %.1f)，為了安全已拒絕請求。\n", currentMean);
    return false;
}

void printSystemStatus() {
    String out = "\n>>> 系統狀態 <<<\n";
    char buf[128];
   
    // --- [精準雙核心頻率計算邏輯] ---
    //static uint32_t last_core1_count = 0;
    //static uint32_t last_core0_count = 0;
    //static uint32_t last_ms = 0;
    //uint32_t now = millis();
    //float delta_time = (now - last_ms) / 1000.0f;
   
    // float pid_hz = 0.0f;
    // float motor_hz = 0.0f;

    // if (delta_time > 0.1f) {
    //     // 計算 PID 頻率 (Core 1)
    //     uint32_t delta_core1 = core1_cnt - last_core1_count;
    //     pid_hz = delta_core1 / delta_time;

    //     // 計算馬達頻率 (Core 0)
    //     uint32_t delta_core0 = core0_cnt - last_core0_count;
    //     motor_hz = delta_core0 / delta_time;

    //     // 更新計數器供下次計算
    //     last_core1_count = core1_cnt;
    //     last_core0_count = core0_cnt;
    //     last_ms = now;
    // }

    // 1. 電池與動力補償
    getVoltageCompFactor();
    int battery=sysState.Use4sBattery ? 4:3;
    int inches=sysState.is7Inches ? 7:5;
    // 1. 電池
    sprintf(buf, "Battery(%1dS %d吋): %.2fV | sys.vComp: %.2fx\n", battery,inches,sys.current_vbat, sys.vComp);
    out += buf;

     // 2. 起始油門
    sprintf(buf, "START_THROTTLE: %.1f, throttle_mid= %.2f\n",START_THROTTLE, activeConfig.throttle_mid);
    out += buf;
   
    // 3. 當前 Offset
    sprintf(buf, "Offsets(Pitch,Roll,Yaw): %.2f, %.2f, %.2f\n", P_OFFSET, R_OFFSET, YAW_OFFSET);
    out += buf;
    
    //4. 定高,定點 是否開啟; 定高pid及高度
    sprintf(buf, "isAltOn(定高): %d, isPosOn(定點): %d, altHeight(高度米)=%.2f, altKp=%.2f, altKi=%.2f, altKd=%.2f\n",
            sysState.isAltOn, sysState.isPosOn, target_altitude, alt_kp, alt_ki, alt_kd);
    out += buf;
   
    // 5. 核心頻率診斷 (這裡最重要！)
    // 🌟 同時印出 PID 腦袋與 Motor 肌肉的即時頻率
    bool last_armed_state = blackbox_1[logIndex_1 - 1].isArmed; 
    sprintf(buf, "Status: %s (From Box)\n", last_armed_state ? "ARMED" : "DISARMED");
    out += buf;
    if (logIndex_1 > 0)
        sprintf(buf, "RealLoop (PID): %d Hz | Motor: %d Hz | BMP338: %d Hz | MTF02P: %d Hz | CalcuateAlt: %d Hz\n", TotalImuHz/logIndex_1, TotalMotorHz/logIndex_1, TotalAltitudeHz/logIndex_1, TotalMTF02PHz/logIndex_1, TotalCalcuateAltHz/logIndex_1);
    else
        sprintf(buf, "RealLoop (PID): 0.0 Hz | Motor: 0.0 Hz\n");
    out += buf;
   
    sprintf(buf, "Total Cycles (Core1-IMU, Core0-Motor): %u, %u\n", core1_cnt, core0_cnt);
    out += buf;

    // 4. 自動調優狀態
    sprintf(buf, "Auto-Tuning: %s\n", sysState.g_auto_tuning_enabled ? "ENABLED (Learning)" : "LOCKED");
    out += buf;

    // --- 5. 黑盒子效能診斷 ---
    out += "---- [BLACKBOX DIAGNOSIS] ----\n";
    uint32_t total_dmp = dmp_success_cnt + dmp_fail_cnt;
    float dmp_rate = (total_dmp > 0) ? (dmp_success_cnt * 100.0f / total_dmp) : 0.0f;
    sprintf(buf, "Success: %.1f%% (Fails: %u)\n", dmp_rate, dmp_fail_cnt);
    out += buf;

    if (logIndex_1 > 0) {
        float avg_us = (float)g_total_bb_micros / logIndex_1;
        sprintf(buf, "Avg Write: %.2f us | Total: %u us\n", avg_us, g_total_bb_micros);
        out += buf;
    }

    sprintf(buf, "Entries: %d / %d (%d)\n", logIndex_1, MAX_LOG_1, (logIndex_1 * 100 / MAX_LOG_1));
    out += buf;
    out += "=====================================\n";
    logMsg(out);
}

void printCurrentPID() {
    String output = "--- [CURRENT FLIGHT PID PARAMETERS] ---\n";
    char buf[128];
   
    // PID 部分
    sprintf(buf, "Pitch PID: %.2f, %.3f, %.3f\n", pid_pitch.kp, pid_pitch.ki, pid_pitch.kd);
    output += buf;
    sprintf(buf, "Roll  PID: %.2f, %.3f, %.3f\n", pid_roll.kp, pid_roll.ki, pid_roll.kd);
    output += buf;
    sprintf(buf, "Yaw   PID: %.2f, %.3f, %.3f\n", pid_yaw.kp, pid_yaw.ki, pid_yaw.kd);
    output += buf;
   
    // Offsets 部分 (包含基礎 Offset 與自動調優 Adj 修正值)
    sprintf(buf, "OFFSETS  : P:%.2f (Adj:%.2f flash:%.2f), R:%.2f (Adj:%.2f flash:%.2f), Y:%.2f (Adj:%.2f flash:%.2f)\n", 
            P_OFFSET, adj_P, tuningConfig.adjOffsets[0], 
            R_OFFSET, adj_R, tuningConfig.adjOffsets[1], 
            YAW_OFFSET, adj_Y, tuningConfig.adjOffsets[2]);
    output += buf;
   
    // 飛行狀態與電壓補償
    getVoltageCompFactor();
    sprintf(buf, "Voltage  : %.2fV (sys.vComp: %.2fx)\n", sys.current_vbat, sys.vComp);
    output += buf;
    
    // 設定參數
    sprintf(buf, "FLIGHT   : LPF:%.1f, MaxAngle:%.1f, Expo:%.2f\n",
             activeConfig.lpf_freq, activeConfig.max_angle, activeConfig.expo);
    output +=buf;
    output += "-----------------------------------\n";
    logMsg(output); 
}

void dumpBlackVBox(){
    char buf[148];
    logMsg("FixT:last_output(定高油門補償)，Heigh:filtered_altitude(高度-米)，pH:pos_hold_active(定點模式)");
    logMsg("VeVl:vertical_velocity，F2:is_flying，altOn:Height-keep in operation，posH:pos_hold_active，posP:pos_hold_pitch， posR:pos_hold_roll\n");
        
    logMsg("Inx- Thr- FixT Heigh, P_Corr R_Corr Y_Corr, M1-- M2-- M3-- M4--, GZ--- AngP- AngR- | AzR--, altP- altI- altD-, VeVl altOn-F2 pH posP posR");
    vTaskDelay(pdMS_TO_TICKS(100));
   
    for (int i = 0; i < logIndex_1; i++) {
        snprintf(buf, sizeof(buf), 
            "%04d %04d %04d %05.2f, %06.2f %06.2f %06.2f, %04d %04d %04d %04d, %05.1f %05.1f %05.1f | %05d, %05.1f %05.1f %05.1f, %5.2f %02d %05d %02d %05.1f %05.1f",
            i, (int)blackbox_1[i].thr, (int)blackbox_1[i].fxH, (float)blackbox_1[i].erH/100.0f, 
            (float)blackbox_1[i].p / 10.0f, (float)blackbox_1[i].r / 10.0f, (float)blackbox_1[i].y / 10.0f,
            (int)blackbox_1[i].m1, (int)blackbox_1[i].m2, (int)blackbox_1[i].m3, (int)blackbox_1[i].m4,
            (float)blackbox_1[i].gz / 10.0f, (float)blackbox_1[i].ap / 10.0f, (float)blackbox_1[i].ar / 10.0f,
            blackbox_1[i].azR, 
            (float)blackbox_1[i].altP/100.0f, (float)blackbox_1[i].altI/100.0f, (float)blackbox_1[i].altD/100.0f, 
            (float)blackbox_1[i].vertical_velocity / 100.0f, blackbox_1[i].altOn,blackbox_1[i].f2, 
            blackbox_1[i].pos_hold_active, (float)blackbox_1[i].pos_hold_pitch/100.0f, (float)blackbox_1[i].pos_hold_roll/100.0f); // 輸出 F2 狀態
        logMsg(buf);
        vTaskDelay(pdMS_TO_TICKS(25));
        if(i % 100 == 0) yield(); // 每 100 行稍微餵一下狗（保險起見）
    }

    logMsg("--- END ---");

    
    // 連續發送幾個空行，強迫 WebSocket 把前面的 "--- END ---" 送到網頁端
    for(int j=0; j<4; j++) {
        logMsg(" "); 
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

void clearBlackBox(){
    logIndex_1 = 0; //logIndex_2 = 0;
    TotalImuHz=0;
    TotalMotorHz=0;
    TotalAltitudeHz=0;
    TotalMTF02PHz=0;
    logFull_1 = false; //logFull_2 = false;
    // 加上這兩行清空內容
    memset(blackbox_1, 0, sizeof(blackbox_1));
    //memset(blackbox_2, 0, sizeof(blackbox_2));
    reset_pid_all(); 
    Serial.printf("clear blackbox.\n");
    logMsg("Blackbox Cleared.");
}

// 清空自動調優結果：歸零動態變數與獨立 Flash 區塊
void clearAutoTuningResult() {
    // 1. 將記憶體中的即時調優變數歸零
    adj_P = 0.0f;
    adj_R = 0.0f;
    adj_Y = 0.0f;

    // 2. 將獨立結構 TuningParams 內的所有補償值歸零
    memset(&tuningConfig, 0, sizeof(TuningParams));

    // 3. 儲存空的結構到專屬的 Flash 空間 "drone_tuning"
    prefs.begin("drone_tuning", false);
    prefs.putBytes("tuning", &tuningConfig, sizeof(TuningParams));
    prefs.end();

    // 4. 重置調優狀態旗標，允許重新開始 10 秒流程
    tuning_completed = false;
    tuning_start_ms = 0;
    stable_count = 0;

    P_OFFSET   = activeConfig.offsets[0];
    R_OFFSET   = activeConfig.offsets[1];
    YAW_OFFSET = activeConfig.offsets[2];
    Serial.println(">>> Auto-Tuning Cleared (Dynamic variables & Flash reset).");
}

void logMsg(String msg) {
  if (sysState.isDevMode) {
      WebSerial.println(msg);
  }
  else{
    Serial.println(msg);
  }
}

void handleCommand(String cmd) {
    cmd.trim();
    if (cmd == "dump"){
        
        // 1. 先輸出系統運行參數 (Battery, vComp, Hz, learned offset...)
        printSystemStatus(); 
        vTaskDelay(pdMS_TO_TICKS(50)); // 給予短暫延遲確保緩衝區順暢
      
        // 2. 接著輸出 PID 與 飛行參數
        printCurrentPID();
        vTaskDelay(pdMS_TO_TICKS(50));
      
        // 3. 最後請求輸出黑盒子數據 (這部分會由 loop 觸發 dumpBlackVBox)
        g_request_dump = true; 
        return;
    }
      
    if(cmd == "clear") {
        clearBlackBox();
        return;
    }

    if (cmd == "syspar") {
        Serial.printf("syspar on\n");
        printSystemStatus();
        return;
    }
       
    if (cmd == "pid"){
        printCurrentPID();
    }
}

void Monitor_Task(void* arg) {
    while (1) {
        if(sysState.g_debug_enabled){
            // 🚀 加入 P, R, Y 的即時角度觀測
            // 注意：我們直接印出 smooth_p_global 等全域變數，方便觀察正負號
            Serial.printf("Hz:%d | P:%.1f R:%.1f Y_gz:%.1f | pC:%.1f rC:%.1f yC:%.1f | Thr:%d | M:[%d,%d,%d,%d] | %s\n", 
                imu_loop_count * 2,
                flight.smooth_p_global,     // 觀測 Pitch：抬頭應為正
                flight.smooth_r_global,     // 觀測 Roll：右傾應為正
                flight.gz_global,           // 觀測 Yaw 旋轉速率：右旋應為正
                p_corr, r_corr, yaw_corr, 
                (int)flight.current_throttle, 
                (int)flight.m1_val, (int)flight.m2_val, (int)flight.m3_val, (int)flight.m4_val, 
                flight.throttle_armed ? "ARM" : "LOCK");
        }
        imu_loop_count = 0;
        // ... 剩下的 Serial 指令處理保持不變 ...
        if (Serial.available() > 0) {
            String cmd = Serial.readStringUntil('\n');
            cmd.trim();
            if (cmd == "dump") dumpBlackVBox();
            else if (cmd == "clear") clearBlackBox();
        }
        vTaskDelay(pdMS_TO_TICKS(500)); 
    }
}

// 黑盒子採樣記錄 (143 Hz)
void Blackbox_Task(void* arg) {
    static int recordThr=245;
    if(sysState.is7Inches)
        recordThr=500;
    while (1) {
        if (flight.throttle_armed && (flight.current_throttle > recordThr) && !logFull_1) {    
            uint32_t start_us = esp_timer_get_time(); // 記錄開始時間

            // --- [精簡記錄邏輯] ---
            FlightLog *log = &blackbox_1[logIndex_1];
            log->thr = (int16_t)flight.current_throttle;
            log->fxH = (int16_t)alt_compensate;
            log->erH = (int16_t)(filtered_altitude*100); 
            log->p = (int16_t)(p_corr * 10.0f);
            log->r = (int16_t)(r_corr * 10.0f);
            log->y = (int16_t)(yaw_corr * 10.0f);
            log->m1 = (int16_t)flight.m1_val; log->m2 = (int16_t)flight.m2_val;
            log->m3 = (int16_t)flight.m3_val; log->m4 = (int16_t)flight.m4_val;

            // 🚀 [新增記錄項]：存入當前姿態與 Yaw 速率
            log->gz = (int16_t)(flight.gz_global * 10.0f);       // 放大 10 倍存入
            log->ap = (int16_t)(flight.smooth_p_global * 10.0f); // 放大 10 倍存入
            log->ar = (int16_t)(flight.smooth_r_global * 10.0f); // 放大 10 倍存入
            // 🚀 [新增記錄實作]
            log->altP = (int16_t)(altP * 100.0f);  // 定高油門補償P
            log->altI = (int16_t)(altI * 100.0f);  // 定高油門補償I
            log->altD = (int16_t)(altD * 100.0f);    // 定高油門補償D
            log->kp = (int16_t)(pid_pitch.kp * 1000.0f);

            log->azR  = (int16_t)debug_az_real;      // 直接存入真實加速度
            log->conf = (int16_t)takeoff_confidence; // 存入信心計數值
            log->altOn= altOn;
            log->f2   = (int16_t)(flight.is_flying ? 1 : 0);
            log->isArmed = flight.throttle_armed;
            log->pos_hold_active = flight.pos_hold_active;
            //log->flow_quality = mtfData.flow_quality;
            log->pos_hold_pitch = (int16_t) (flight.pos_hold_pitch * 100.0f);
            log->pos_hold_roll  = (int16_t) (flight.pos_hold_roll * 100.0f);
            log->vertical_velocity = (int16_t) (mtfData.vertical_velocity * 100.0f);

            TotalImuHz += ImuHz;
            TotalMotorHz += MotorHz;
            TotalAltitudeHz += AltHz;
            TotalMTF02PHz += MTF02PHz;
            TotalCalcuateAltHz += CalculateAltHz;
            logIndex_1++;

            // 累加總耗時：第一筆到現在的總微秒數
            g_total_bb_micros += (esp_timer_get_time() - start_us);

            if (logIndex_1 >= MAX_LOG_1) {
                logFull_1 = true;
                Serial.println(">>> Blackbox FULL <<<");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(11)); // 每秒 90 次
    }
}