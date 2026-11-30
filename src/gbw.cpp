// Grind by weight (BLE scale). The stop decision is made by gbw::Model (gbw_model.h): predicted
// final weight = last scale weight + what the burrs ground since (lag compensated, from torque).
#include "gbw.h"
#include "gbw_model.h"
#include "main.h"
#include "io.h"
#include "pdata.h"
#include "display.h"
#include "drive/drive.h"

// Shared between tasks
volatile int32_t currentWeight = 0;
volatile SCALE_STATUS scaleStatus = SCALE_DISCONNECTED;
volatile uint32_t weightSeq = 0;      // +1 per scale reading (scale task writes, main loop reads)

SemaphoreHandle_t scaleMutex;
String scale_connect_mac = "";
String scale_connect_name = "";
String scale_mac = "";
String scale_name = "";

BLEScale scale(DEBUG_SCALE);

namespace {
constexpr uint32_t RECORD_AFTER_STOP_MS = 1000;
// Out of beans mid-shot: burrs empty (torque at idle) this long, or nothing new on the scale this long
constexpr uint32_t EMPTY_TORQUE_MS = 1500;
constexpr uint32_t EMPTY_SCALE_MS = 4000;
constexpr uint32_t EMPTY_SCALE_RESUMED_MS = 3000;   // top-up that finds no beans: as "no output after 3 s"
constexpr int32_t EMPTY_RISE_MG = 100;           // "something new on the scale"
constexpr int32_t EMPTY_CLOSE_MG = 300;          // ran out this close to the target: just finish
// After running out: START with the same cup on the scale grinds the rest (no tare). The message
// (error 108) stays up while that is possible; clearing it (encoder click) cancels it.
constexpr uint32_t RESUME_MS = 10UL * 60 * 1000;
constexpr int32_t RESUME_TOLERANCE_MG = 1000;
int32_t learnLastError = 0;   // learning memory between shots (RAM, see gbw::applyLearning)
int8_t learnLastKOff = 0;

// Scale task only
bool bleReady = false;
bool connect = false;
bool maintain = true;
String mac_local = "";

// Main loop only
gbw::Model model;
unsigned long startOfShot = 0;
unsigned long shotStopped = 0;   // millis() of the stop
bool slow_phase = false;
bool grindingComplete = false;
bool gbw_started = false;
uint32_t lastSeq = 0;
bool resumedShot = false;        // this shot continues one that ran out of beans: learn nothing
int32_t resumeMg = 0;            // weight left on the scale by a shot that ran out (0 = none)
unsigned long resumeAt = 0;
int32_t riseMg = 0;              // highest weight so far (+ EMPTY_RISE_MG steps) ...
unsigned long riseAt = 0;        // ... reached at

int16_t clamp_gbw_rpm(int16_t rpm) {
    if(rpm < 0) return 0;
    if(rpm > Menu4[SETMAX].value) return Menu4[SETMAX].value;
    return rpm;
}

int16_t clamp_entry(const menuEntry& e, float v) {
    const long r = lroundf(v);
    if(r < e.minValue) return e.minValue;
    if(r > e.maxValue) return e.maxValue;
    return (int16_t)r;
}

void startShot(bool resumed = false) {
    startOfShot = millis();
    gbw_started = true;
    grindingComplete = false;
    slow_phase = false;
    shotStopped = 0;
    lastSeq = weightSeq;
    resumedShot = resumed;
    riseMg = abs(currentWeight);
    riseAt = startOfShot;

    gbw::Params p{};
    p.tauMs = Menu3[GBW_OFFSET].value;
    p.kPrior = pdata_gbw_k();
    p.mgPerRev = Menu3[GBW_SPEEDMOD].value / 10.0f;   // stored as g/rev x 10000
    p.torqueAllowed = pdata_calibration_valid();
    // "Really grinding" = above the purge empty level (at sensitivity 5): same idea, same margins
    float noise = 0;
    const float idle = idle_torque_at(clamp_gbw_rpm(Menu3[GBW_RPM_SET].value), &noise);
    p.minExcess = max(max(PURGE_EMPTY_K * noise, idle * PURGE_EMPTY_PCT / 100.0f),
                      PURGE_EMPTY_MIN * drive_torque_units_per_percent());
    p.settleTolPct = PURGE_RPM_TOL_PCT;
    p.settleTolMin = PURGE_RPM_TOL_MIN;
    model.reset(startOfShot, p);
#ifdef GBW_LOG
    Serial.printf("gbw start: target %lu mg, lag %.0f ms, k %.2f, mg/rev %.0f, torque %d, rpm %d/%d, slow %d mg%s\n",
                  (unsigned long)setWeight, p.tauMs, p.kPrior, p.mgPerRev, p.torqueAllowed, Menu3[GBW_RPM_SET].value,
                  Menu3[GBW_SLOW_RPM].value, Menu3[GBW_SLOW_MG].value, resumed ? ", resumed (no tare)" : "");
    Serial.println("gbw,t_ms,scale_mg,rpm,torque,energy,k,use_torque,predicted_mg,idle,anchor_n");
#endif
}

void stopShot() {
    grindingComplete = true;
    motor_setRPM = 0;
    shotStopped = millis();
    model.markStop(shotStopped);
    disp_updateRequired = true;
}

void gbw_learn() {
    const int32_t finalMg = abs(currentWeight);
    const int32_t error = finalMg - (int32_t)setWeight;
    const gbw::Learned L = model.learn(finalMg);

    // Only called for shots stopped by the prediction (not the backstop). The rule itself, with its
    // protection against single odd shots, is gbw::applyLearning (shared with the simulator).
    gbw::LearnState s{(float)Menu3[GBW_OFFSET].value, pdata_gbw_k(), Menu3[GBW_SPEEDMOD].value / 10.0f,
                      learnLastError, learnLastKOff};
    const gbw::LearnResult r = gbw::applyLearning(s, L, error);
    learnLastError = s.lastErrorMg;
    learnLastKOff = s.lastKOff;
    if(r.lag) Menu3[GBW_OFFSET].value = clamp_entry(Menu3[GBW_OFFSET], s.lagMs);
    if(r.k) pdata_set_gbw_k(s.k);
    if(r.mgPerRev) Menu3[GBW_SPEEDMOD].value = clamp_entry(Menu3[GBW_SPEEDMOD], 10.0f * s.mgPerRev);
    pdata_write(4);

#ifdef GBW_LOG
    Serial.printf("gbw learn: final %ld mg (%+ld), torque %d, lag seen %.0f (ok %d) -> %d ms, k %.2f (ok %d, used %d) -> %.2f, "
                  "mg/rev %.0f (ok %d) -> %d, biggest jump after stop %ld mg%s\n", (long)finalMg, (long)error, L.usedTorque,
                  L.tauObs, L.tauOk, Menu3[GBW_OFFSET].value, L.k, L.kOk, r.k, pdata_gbw_k(), L.mgPerRev, L.mgPerRevOk,
                  Menu3[GBW_SPEEDMOD].value / 10, (long)L.chunkMg, L.chunk ? " = chute dump, lag not learned" : "");
#endif
}
}   // namespace

bool gbw_resume_pending() {
    return resumeMg > 0 && millis() - resumeAt < RESUME_MS;
}

// Starting values for the grinder the selected drive is used on (first boot, drive type change).
// Everything here is learned from the first shots; this only makes those first shots closer.
void gbw_apply_drive_defaults() {
    const DriveBackend& d = drive_backend((DriveType)Menu4[SETDRIVETYPE].value);
    Menu3[GBW_SPEEDMOD].value = clamp_entry(Menu3[GBW_SPEEDMOD], d.gbwMgPerRev * 10.0f);   // stored as g/rev x 10000
    Menu3[GBW_OFFSET].value = default_gbw_lag;
    Menu3[GBW_SLOW_MG].value = d.gbwSlowMg;
    pdata_write(9);
}

// ---------------- scale task ----------------

void scales_init() {
    if(xSemaphoreTake(scaleMutex, portMAX_DELAY)) {
        mac_local = scale_connect_mac;
        xSemaphoreGive(scaleMutex);
    }
}

void gbwVitals() {
    static SCALE_STATUS prevScaleStatus = INVALID_SCALE_STATUS;
    static int32_t prevWeight = 0;
    static unsigned long lastCheck = 0;
    const States s = state;
    const bool gbwMode = s == IDLE_GBW || s == GRINDING_GBW;

    // BLE is only started the first time GbW mode is used
    if(!bleReady) {
        if(!gbwMode) return;
        NimBLEDevice::init("GbWService");
        bleReady = true;
    }

    if(scale.manage(connect, maintain, mac_local)) {
        if(xSemaphoreTake(scaleMutex, portMAX_DELAY)) {
            scale_mac = scale.connected_mac;
            scale_name = scale.connected_name;
            xSemaphoreGive(scaleMutex);
        }
    }

    if(scale.isConnected()) scaleStatus = scale.msSinceWeight() > GBW_WEIGHT_STALE_MS ? SCALE_LOST : SCALE_CONNECTED;
    else if(scale.isConnecting()) scaleStatus = SCALE_CONNECTING;
    else {
        scaleStatus = SCALE_DISCONNECTED;
        currentWeight = 0;
    }

    if(millis() - lastCheck > 5000) {
        lastCheck = millis();
        if(xSemaphoreTake(scaleMutex, portMAX_DELAY)) {
            mac_local = scale_connect_mac;
            xSemaphoreGive(scaleMutex);
        }
    }

    // newWeightAvailable() must be called to receive the datapoint, otherwise getWeight() is stale
    if(scale.newWeightAvailable()) {
        currentWeight = scale.getWeight() * 1000;   // mg
        weightSeq = weightSeq + 1;                  // every reading counts, also an unchanged weight
    }

    // Connect in GbW mode, keep the connection through the menus
    if(gbwMode) {
        connect = true;
        maintain = true;
    } else {
        if(s == IDLE || s == GRINDING || s == SLEEPING) maintain = false;
        connect = false;
    }

    if(scaleStatus != prevScaleStatus || currentWeight != prevWeight) {
        prevScaleStatus = scaleStatus;
        prevWeight = currentWeight;
        disp_updateRequired = true;
    }
}

// Main loop: the scale task does the actual disconnect; wait briefly so it is done before sleep
void gbw_disconnect_for_sleep() {
    maintain = false;
    connect = false;
    if(!bleReady) return;
    scale.requestDisconnect();
    const unsigned long t0 = millis();
    while((scale.isConnected() || scale.isConnecting()) && millis() - t0 < 500) delay(10);
}

// ---------------- main loop ----------------

void do_gbw() {
    static unsigned long lastCall = 0;
    static unsigned long tareTime = 0;
    static bool properShot = false;
    static bool learned = false;

    if(commStatus != COMM_CONNECTED) {   // checked before anything else (also before taring)
        motorOff();
        state = IDLE_GBW;
        error = 101;   // "No drive connection" on the main screen
        disp_updateRequired = true;
        return;
    }

    // Start (first call in a while)
    if(millis() - lastCall > 1000) {
        motor_setRPM = 0;
        gbw_started = false;
        grindingComplete = false;
        slow_phase = false;
        shotStopped = 0;
        properShot = false;
        learned = false;

        if(scaleStatus != SCALE_CONNECTED) {
            state = IDLE_GBW;
            error = 106;
            disp_updateRequired = true;
            return;
        }

        tareTime = millis();
        const int32_t w = abs(currentWeight);
        const bool resume = gbw_resume_pending() && error == 108 && abs(w - resumeMg) < RESUME_TOLERANCE_MG &&
                            w < (int32_t)setWeight;
        resumeMg = 0;
        if(resume) {   // same cup back after running out of beans: grind the rest, no tare
            if(error == 108) error = 0;
            startShot(true);
            disp_updateRequired = true;
        } else if(w > 100) scale.requestTare();   // 100 mg deviation is normal; tare by the scale task
        else {
            startShot();
            disp_updateRequired = true;
        }
    }
    lastCall = millis();

    // Tare route
    if(!gbw_started && millis() - tareTime > 2000) {
        if(abs(currentWeight) < 200) {
            startShot();
            disp_updateRequired = true;
        } else {
            scale.requestTare();   // carried out by the scale task
            tareTime = millis();
        }
    }

    // Feed the model: motor every pass, every scale reading (also after the stop, for learning)
    const unsigned long now = millis();
    const bool recording = gbw_started && (!grindingComplete || now - shotStopped < RECORD_AFTER_STOP_MS);
    if(recording) {
        model.motorSample(now, motor_setRPM, abs(motor_currentRPM), abs(motor_currentTorque),
                          motor_setRPM > 0 ? idle_torque_at(motor_setRPM) : 0.0f);
        const uint32_t seq = weightSeq;
        if(seq != lastSeq) {
            lastSeq = seq;
            model.scaleSample(now, abs(currentWeight));
#ifdef GBW_LOG
            Serial.printf("gbw,%lu,%ld,%d,%d,%.1f,%.2f,%d,%.0f,%.1f,%d\n", now - startOfShot, (long)abs(currentWeight),
                          motor_currentRPM, motor_currentTorque, model.energy(), model.k(), model.usingTorque(),
                          model.predictFinal(now), motor_setRPM > 0 ? idle_torque_at(motor_setRPM) : 0.0f,
                          model.anchorCount(now));
#endif
        }
    }

    // Grinding (after the start delay)
    if(gbw_started && !grindingComplete && !slow_phase &&
       now - startOfShot > (unsigned long)Menu3[GBW_BUTTON_DELAY].value) {
        motor_setRPM = clamp_gbw_rpm(Menu3[GBW_RPM_SET].value);
    }

    const float predicted = gbw_started && !grindingComplete ? model.predictFinal(now) : 0;

    // Slow phase: the last "Slow mg" of the predicted final weight
    if(Menu3[GBW_SLOW_MG].value > 0 && !slow_phase && !grindingComplete && gbw_started &&
       predicted >= (float)setWeight - Menu3[GBW_SLOW_MG].value) {
        motor_setRPM = clamp_gbw_rpm(min(Menu3[GBW_SLOW_RPM].value, Menu3[GBW_RPM_SET].value));
        slow_phase = true;
#ifdef GBW_LOG
        Serial.printf("gbw slow at %lu ms: scale %ld mg, predicted %.0f mg\n", now - startOfShot,
                      (long)abs(currentWeight), predicted);
#endif
    }

    // Completion: everything still on its way will make the target
    if(gbw_started && !grindingComplete && motor_setRPM > 0 && predicted >= (float)setWeight) {
        stopShot();
        properShot = true;
#ifdef GBW_LOG
        Serial.printf("gbw stop at %lu ms: scale %ld mg, predicted %.0f mg, torque %d\n", now - startOfShot,
                      (long)abs(currentWeight), predicted, model.usingTorque());
#endif
    }

    // Backup completion
    if(abs(currentWeight) > (int32_t)setWeight + 1000 && motor_setRPM > 0 && gbw_started && !grindingComplete) {
        stopShot();
        properShot = false;
    }

    // Out of beans mid-shot (the start is covered by "no output after 3 s" below)
    if(gbw_started && !grindingComplete && motor_setRPM > 0) {
        const int32_t w = abs(currentWeight);
        if(w >= riseMg + EMPTY_RISE_MG) { riseMg = w; riseAt = now; }
        const bool burrsEmpty = model.torqueUsable() && model.emptyForMs(now) >= EMPTY_TORQUE_MS;
        const bool scaleStuck = now - riseAt >= (resumedShot ? EMPTY_SCALE_RESUMED_MS : EMPTY_SCALE_MS);
        if(w >= 200 && (burrsEmpty || scaleStuck)) {
#ifdef GBW_LOG
            Serial.printf("gbw out of beans at %lu ms: scale %ld mg, predicted %.0f mg (%s)\n", now - startOfShot, (long)w,
                          predicted, burrsEmpty ? "torque at idle" : "scale not rising");
#endif
            stopShot();
            properShot = false;   // nothing to learn from
            if(predicted < (float)setWeight - EMPTY_CLOSE_MG) {
                // Too far from the target: say so, and let START (same cup) grind the rest after a refill
                resumeMg = max<int32_t>(w, 1);
                resumeAt = now;
                motor_setRPM = 0;
                gbw_started = false;
                slow_phase = false;
                state = IDLE_GBW;
                error = 108;
            }
        }
    }

    // Scale lost: link down, or no weights for GBW_WEIGHT_TIMEOUT_MS (the link itself may take
    // longer to time out - grinding on without weights means overshooting)
    if((!scale.isConnected() || scale.msSinceWeight() > GBW_WEIGHT_TIMEOUT_MS) && !grindingComplete) {
        motor_setRPM = 0;
        grindingComplete = true;
        gbw_started = false;
        properShot = false;
        state = IDLE_GBW;
        error = 104;
        disp_updateRequired = true;
    }

    // No grounds after 3 s: out of beans?
    if(gbw_started && !grindingComplete && now - startOfShot > 3000 && abs(currentWeight) < 200) {
        motor_setRPM = 0;
        gbw_started = false;
        slow_phase = false;
        properShot = false;
        state = IDLE_GBW;
        error = 105;
        disp_updateRequired = true;
    }

    // Learn (the scale has settled)
    if(grindingComplete && !learned && gbw_started && millis() - shotStopped > 1000) {
        scale.requestBeep();   // carried out by the scale task
        if(motor_setRPM != 0) motorOff();
        if(properShot && !resumedShot) gbw_learn();
        learned = true;
        markActivity("grind by weight finished");
    }

    // Done
    if(grindingComplete && millis() - shotStopped > 2000) {
        state = IDLE_GBW;
        disp_updateRequired = true;
        grindingComplete = false;
        gbw_started = false;
        tareTime = 0;
        slow_phase = false;
        properShot = false;
    }

    // LED
    if(!gbw_started) ledAction(0);
    if(gbw_started && !grindingComplete)   // 100..200 = 0..100 %: 50 % at the target (weight may be < 0 after a tare)
        ledAction((uint8_t)constrain(100.f + 50.f * (float(currentWeight) / float(setWeight)), 100.f, 200.f));
    else if(grindingComplete) ledAction(1);
}
