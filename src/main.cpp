// The One SG Drive - grinder controller firmware
// SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE). Distributed WITHOUT ANY WARRANTY.
//
// Loop: comm -> buttons/encoder -> sleep check -> display -> state actions.
// The BLE scale runs in its own task on core 0 (gbw.cpp).
#include <driver/rtc_io.h>
#include "main.h"
#include "boards/board.h"
#include "drive/drive.h"
#include "drive/drive_recovery.h"
#include "display.h"
#include "gbw.h"
#include "io.h"
#include "pdata.h"
#if BOARD_SELFTEST
#include "selftest.h"
#endif

// ---- option labels for list-type menu items ----
static const char* const OPT_ONOFF[] = {"Disabled", "Enabled"};
static const char* const OPT_SAVE[] = {"Don't save", "Save"};
static const char* const OPT_RESET[] = {"Back", "RESET"};
static const char* const OPT_RECOVERY[] = {"Back", "Start"};
static const char* const OPT_DRIVE_RESET[] = {"Back", "Reset"};
static const char* const OPT_DRIVE[] = {"TSE", "JMC", "RT"};   // order = DriveType
static const char* const OPT_DIRECTION[] = {"Normal", "Reversed"};
static const char* const OPT_TSE_RAMP[] = {"Soft 150 ms", "Normal 100 ms", "Firm 80 ms", "Strong 65 ms", "Fast 50 ms"};
static const char* const OPT_ACCEL[] = {"Slowest", "Slower", "Slow", "Normal", "Fast"};   // RT_ACCEL_LEVELS
#if BOARD_SELFTEST
static const char* const OPT_ABOUT[] = {"Back", "Re-run self-test"};
#else
static const char* const OPT_ABOUT[] = {"Back"};
#endif
static const char* const OPT_THEME[THEME_COUNT] = {"Green", "Blue", "Cyan", "Amber", "Rose", "Violet", "White"};   // order = display.cpp THEMES

volatile States state = IDLE;
States calPromptReturn = IDLE;
int8_t menu1Selected = EXITMENU;
int8_t menu2Selected = RETURN_FROM_PURGE;
int8_t menu3Selected = RETURN_FROM_GBW;
int8_t menu4Selected = RETURN_FROM_ADV;
bool enterMenu = false;
bool firstBootFlag = false;

static const char* const OPT_BOOT[] = {"Duerlis", "Classic", "Off"};
menuEntry Menu1[NUM_MENU1_ITEMS] = {
    // name                 value                     min  max   step  NVS key       unit   options
    {"EXIT MENU",           0,                        0,   0,    0,    "EXITMENU",   "",    nullptr},
    {"Auto purge",          default_autoPurgeEnabled, 0,   1,    1,    "AUTOPURGE",  "",    OPT_ONOFF},
    {"Purge settings",      0,                        0,   0,    0,    "PURGESETT",  "",    nullptr},
    {"GbW settings",        0,                        0,   0,    0,    "GBWSETT",    "",    nullptr},
    {"Sleep time",          default_sleepTime,        0,   300,  5,    "SLEEPT",     "min", nullptr},
    {"Brightness",          default_brightness,       1,   BRIGHTNESS_LEVELS, 1, "BRIGHTLVL", "", nullptr},
    {"Theme",               0,                        0,   THEME_COUNT - 1, 1, "THEME", "", OPT_THEME},
    {"LED max brightness",  default_led_brightness,   0,   BRIGHTNESS_LEVELS, 1, "LEDLVL", "", nullptr},   // 0 = off
    {"Invert scrolling",    0,                        0,   1,    1,    "SCROLL",     "",    OPT_ONOFF},
    {"Calibrate",           0,                        0,   0,    0,    "CALIBRATE",  "",    nullptr},
    {"Manual",              0,                        0,   0,    0,    "MANUAL",     "",    nullptr},
    {"About",               0,                        0,   BOARD_SELFTEST, 1, "ABOUT",   "",    OPT_ABOUT},   // 1 = re-run self-test
    {"Advanced",            0,                        0,   0,    0,    "ADVSETT",    "",    nullptr},
    {"Startup",             0,                        0,   2,    1,    "BOOTANIM",   "",    OPT_BOOT},
    {"Games",               0,                        0,   0,    0,    "GAMES",      "",    nullptr},
};

menuEntry Menu2[NUM_MENU2_ITEMS] = {
    {"BACK",                0,                        0,   0,    0,    "RETURN2",    "",    nullptr},
    {"Purge sensitivity",   default_purgeSensitivity, 1,   10,   1,    "PURGESENS",  "",    nullptr},
    {"Purge /w button",     default_buttonPurge,      0,   1,    1,    "PURGEBTN",   "",    OPT_ONOFF},
    {"Purge RPM",           default_purgeForwardRPM,  absolute_min_rpm, ABS_MAX_RPM, rpm_scalar, "PURGEFWRPM", "rpm", nullptr},
    {"Reverse RPM",         default_reverseRotation,  absolute_min_rpm, ABS_MAX_RPM, rpm_scalar, "RVRSRPM", "rpm", nullptr},
    {"Purge delay",         default_purgeDelay,       100, 10000, 50,  "PURGEDEL",   "ms",  nullptr},
    {"Purge duration",      default_purgeDuration,    500, 5000, 100,  "PURGEDUR",   "ms",  nullptr},
    {"Purge 0rpm time",     default_purge_off_time,   0,   5000, 10,   "PURGEOFFT",  "ms",  nullptr},
    {"Auto off time",       default_auto_off_time,    0,   300,  10,   "OFFTIME",    "s",   nullptr},
};

menuEntry Menu3[NUM_MENU3_ITEMS] = {
    {"BACK",                0,                        0,   0,    0,    "RETURN3",    "",    nullptr},
    {"GbW RPM",             default_GBWRPM,           200, 1500, rpm_scalar, "GBWRPMSET", "rpm", nullptr},
    {"GbW Slow RPM",        default_slow_rpm,         rpm_scalar, 500, rpm_scalar, "GBWSLOWRPM", "rpm", nullptr},
    {"GbW Slow mg",         default_slow_mg,          0,   6000, 100,  "GBWSLOWT",   "mg",  nullptr},
    {"Start delay",         default_start_delay,      0,   1000, 50,   "GBWSTARTDEL", "ms", nullptr},
    {"SpeedModifier",       default_speedModifier,    1,   32767, 100, "GBWSPEEDMOD", "",   nullptr},
    {"Lag time",            default_gbw_lag,          50,  1500, 10,   "GBWLAG",     "ms",  nullptr},
    {"Save scale",          0,                        0,   1,    1,    "SCALESTORED", "",   OPT_SAVE},
};

menuEntry Menu4[NUM_MENU4_ITEMS] = {   // Advanced
    {"BACK",                0,                        0,   0,    0,    "RETURN4",    "",    nullptr},
    {"Max RPM",             default_maxRPM,           absolute_min_rpm, ABS_MAX_RPM, rpm_scalar, "MAXRPM", "rpm", nullptr},
    {"Min RPM",             default_minRPM,           absolute_min_rpm, 500, rpm_scalar, "MINRPM", "rpm", nullptr},
    {"Motor torque",        default_motor_torque,     1,   300,  1,    "MOTORTORQ",  "%",   nullptr},
    {"Motor ramp",          default_motor_ramp,       0,   12,   1,    "MOTORRMP",   "lvl", nullptr},
    {"Motor acceleration",  default_rt_accel,         1,   RT_ACCEL_LEVELS, 1, "MOTORACCEL", "", OPT_ACCEL},
    {"Acceleration",        2,                        0,   4,    1,    "TSEACCEL",   "",    OPT_TSE_RAMP},
    {"Deceleration",        2,                        0,   4,    1,    "TSEDECEL",   "",    OPT_TSE_RAMP},
    {"Motor direction",     default_motor_direction,  0,   1,    1,    "MOTORDIR",   "",    OPT_DIRECTION},
    {"Drive type",          default_drive_type,       0,   DRIVE_TYPE_COUNT - 1, 1, "DRIVETYPE", "", OPT_DRIVE},
    {"Drive recovery",      0,                        0,   1,    1,    "DRVRECOVER", "",    OPT_RECOVERY},
    {"Drive reset",         0,                        0,   1,    1,    "DRVRESET",   "",    OPT_DRIVE_RESET},
    {"Reset default",       0,                        0,   1,    1,    "RSTALL",     "",    OPT_RESET},
};

volatile bool newData = true;
volatile uint8_t error = 0;
int16_t setRPM = default_setRPM;
uint32_t setWeight = default_setWeight;
unsigned long lastActivity = 0;
bool ready_purge = false;

RTC_DATA_ATTR uint8_t rtc_bootFlag1 = 0;

static void checkPurge();
static void do_purge();
static void sleepTimeCheck();
static void calibrationPromptCheck();
static void sleep_release();

// ---- menu helpers ----
menuEntry* menu_by_num(int menuNum) {
    switch(menuNum) {
        case 1: return Menu1;
        case 2: return Menu2;
        case 3: return Menu3;
        case 4: return Menu4;
        default: return nullptr;
    }
}

int menu_size(int menuNum) {
    switch(menuNum) {
        case 1: return NUM_MENU1_ITEMS;
        case 2: return NUM_MENU2_ITEMS;
        case 3: return NUM_MENU3_ITEMS;
        case 4: return NUM_MENU4_ITEMS;
        default: return 0;
    }
}

bool menu_item_visible(int menuNum, int idx) {
    if(menuNum == 1 && idx == STARTUP_ANIM) return BOARD_BOOT_ANIMATION;
    if(menuNum == 4 && idx == SETMOTORRAMP) return drive().supportsRamp;
    if(menuNum == 4 && (idx == SETTSEACCEL || idx == SETDECEL)) return drive_type() == DRIVE_TSE;
    if(menuNum == 4 && idx == SETMOTORACCEL) return drive().supportsAccel;
    if(menuNum == 4 && idx == DRIVE_RECOVERY) return drive_recovery_supported(drive_type());
    if(menuNum == 4 && idx == DRIVE_RESET) return drive_reset_supported(drive_type());
    return true;
}

int menu_step(int menuNum, int idx, int steps) {
    const int n = menu_size(menuNum);
    if(n == 0) return 0;
    const int dir = steps > 0 ? 1 : -1;
    for(int s = abs(steps); s > 0; s--) {
        do { idx = (idx + dir + n) % n; } while(!menu_item_visible(menuNum, idx));
    }
    return idx;
}

bool isMenuState(States s) {
    return s == MENU1 || s == MENU2 || s == MENU3 || s == MENU4;
}

void abort_run(uint8_t err) {
    motor_setRPM = 0;
    if(state == GRINDING || state == PURGING) state = IDLE;
    else if(state == GRINDING_GBW) state = IDLE_GBW;
    else if(state == CALIBRATING) { state = IDLE; enterMenu = false; }
    if(err) error = err;
    disp_updateRequired = true;
}

// ---- BLE scale task (core 0) ----
static void scaleTask(void*) {
    scales_init();
    for(;;) {
        gbwVitals();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void setup() {
    Serial.begin(115200);
#ifdef DEBUG
    delay(1500);
#endif
    DBG("The One SG Drive - %s\n", BOARD_NAME);

#ifdef DEBUG
    {
        // Why did it start: a wake-up from deep sleep (and which pin), or a reset/power-on
        const esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
        DBG("boot: reset reason %d, wake cause %d", (int)esp_reset_reason(), (int)cause);
        if(cause == ESP_SLEEP_WAKEUP_EXT1) DBG(" (pins 0x%llx)", (unsigned long long)esp_sleep_get_ext1_wakeup_status());
        DBG(", slept before: %s\n", rtc_bootFlag1 ? "yes" : "no");
    }
#endif
    if(rtc_bootFlag1) sleep_release();

    // New/unverified PCB: factory self-test first (one NVS read once it has passed)
#if BOARD_SELFTEST
    if(selftest_required()) selftest_run();   // restarts when done
#endif

    scaleMutex = xSemaphoreCreateMutex();

    pdata_init();   // sets firstBootFlag
    if(firstBootFlag) {
        pdata_write(0);
        gbw_apply_drive_defaults();   // board's default drive type
    } else pdata_read();

    // Drive-specific limits before clamping the stored settings
    const DriveType type = (DriveType)Menu4[SETDRIVETYPE].value;
    Menu4[SETMAX].maxValue = drive_backend(type).maxRpm;
    pdata_normalize();

    display_init();
    io_init();
    motor_init(type);

    xTaskCreatePinnedToCore(scaleTask, "ScaleTask", 8192, nullptr, 1, nullptr, 0);

    enableLoopWDT();
    markActivity("start-up");
}

#ifdef DEBUG
// Debug build: test the scale without a drive (grind-by-weight needs one before it tares).
// Serial monitor: t = tare, b = beep.
static void debugScaleCommands() {
    while(Serial.available()) {
        const char c = Serial.read();
        if(c == 't') { scale.requestTare(); Serial.println("debug: tare requested"); }
        if(c == 'b') { scale.requestBeep(); Serial.println("debug: beep requested"); }
    }
}
#endif

void loop() {
    feedLoopWDT();
#ifdef DEBUG
    debugScaleCommands();
#endif
    do_comm();
    do_io();
    sleepTimeCheck();
    calibrationPromptCheck();
    update_display();

    switch(state) {
        case SLEEPING:
            disableLoopWDT();
            ledAction(0);
            motorOff();
            display_off();
            motorSleep();
            gbw_disconnect_for_sleep();
            sleep_init();   // does not return
            break;
        case IDLE:
        case IDLE_GBW:
        case MENU1:
        case MENU2:
        case MENU3:
        case MENU4:
        case CAL_PROMPT:
            motor_setRPM = 0;   // everything else handled in do_io
            break;
        case GRINDING:
            checkPurge();
            break;
        case PURGING:
            ledAction(1);
            do_purge();
            break;
        case GRINDING_GBW:
            do_gbw();
            markActivity("grinding by weight");
            break;
        case CALIBRATING:
            ledAction(1);
            Calibrate();
            markActivity("calibrating");
            break;
    }
}

// Grinding / empty detection, based on the calibration table (idle torque + noise per 100 rpm).
//  - torque is low-pass filtered and only judged PURGE_SPINUP_MS after the set rpm is first reached
//    (run start and every rpm change; an rpm change also clears a detected grind)
//  - grinding: filtered torque above the GRINDING level for PURGE_GRIND_CONFIRM_MS
//  - empty: below the (lower) EMPTY level for "Purge delay" -> purge. In between keeps the
//    current state, so the last few beans don't end the grind early (hysteresis).
//  - idle drift (warm-up): every empty stretch before a purge or auto-off is an idle measurement;
//    a share of its deviation from the calibration goes into idleDrift (RAM only, x calibrated idle).
static float idleDrift = 1.0f;

struct PurgeLevels { float idle, grind, empty; };

static PurgeLevels purgeLevels(int16_t rpm) {
    float noise;
    const float idle = cal_idle_at(rpm, &noise) * idleDrift;
    const float unit = drive_torque_units_per_percent();
    // Sensitivity 5 = the PURGE_* margins as defined; each level up makes them 1/2^(1/3) smaller
    // (3 levels = half), each level down larger: 1 = x2.5 .. 10 = x0.31.
    const float m = powf(2.0f, (5 - Menu2[SETPURGESENS].value) / 3.0f);
    PurgeLevels l;
    l.idle = idle;
    l.grind = idle + m * max(max(PURGE_GRIND_K * noise, idle * PURGE_GRIND_PCT / 100.0f), PURGE_GRIND_MIN * unit);
    l.empty = idle + m * max(max(PURGE_EMPTY_K * noise, idle * PURGE_EMPTY_PCT / 100.0f), PURGE_EMPTY_MIN * unit);
    return l;
}

float idle_torque_at(int16_t rpm, float* noise) {
    return cal_idle_at(rpm, noise) * idleDrift;
}

static void checkPurge() {
    static int16_t last_setRPM = 0;
    static unsigned long startTime = 0;      // run start / last rpm change (auto off)
    static unsigned long lastCall = 0;
    static unsigned long lastSample = 0;
    static unsigned long spunUpAt = 0;       // 0 = set rpm not reached yet this run / since the last rpm change
    static unsigned long aboveSince = 0;     // 0 = not above the grinding level
    static float filtered = 0;
    static float idleSum = 0;                // empty-running samples for the drift correction
    static uint16_t idleCount = 0;
    static unsigned long idleSince = 0;

    // Feed the empty stretch just measured into the drift correction
    auto learnIdle = [&]() {
        if(idleCount > 0 && idleSince && millis() - idleSince >= PURGE_DRIFT_SAMPLE_MS) {
            const float calIdle = cal_idle_at(setRPM, nullptr);
            if(calIdle > 0.5f) {
                const float ratio = (idleSum / idleCount) / calIdle;
                idleDrift = constrain(idleDrift + PURGE_DRIFT_GAIN * (ratio - idleDrift), PURGE_DRIFT_MIN, PURGE_DRIFT_MAX);
                DBG("idle drift %.2f\n", idleDrift);
            }
        }
        idleSum = 0;
        idleCount = 0;
        idleSince = 0;
    };

    if(millis() - lastCall > 500) {   // first call in a while: new run
        startTime = millis();
        ready_purge = false;
        aboveSince = spunUpAt = 0;
        filtered = abs(motor_currentTorque);
        lastSample = millis();
        idleSum = 0;
        idleCount = 0;
        idleSince = 0;
    }
    lastCall = millis();

    if(commStatus != COMM_CONNECTED) {
        state = IDLE;
        motor_setRPM = 0;
        error = 101;   // "No drive connection" on the main screen
        disp_updateRequired = true;
        return;
    }
    motor_setRPM = setRPM;

    // RPM changed: the torque shifts while it gets there, so start detecting from scratch. This also
    // clears "Imminent!", which lets the user cancel a coming purge by turning the knob.
    if(setRPM != last_setRPM) {
        last_setRPM = setRPM;
        startTime = millis();
        if(ready_purge) {
            ready_purge = false;
            disp_updateRequired = true;
        }
        aboveSince = spunUpAt = 0;
        idleSum = 0;
        idleCount = 0;
        idleSince = 0;
    }

    // Auto off after X s without grinding detected
    if(Menu2[AUTO_OFF_TIME].value > 0 && !ready_purge &&
       millis() - startTime > (unsigned long)Menu2[AUTO_OFF_TIME].value * 1000UL) {
        learnIdle();   // the whole run was empty running
        motor_setRPM = 0;
        state = IDLE;
        markActivity("auto off");
        return;
    }

    if(!Menu1[AUTO_PURGE_ENABLED].value || !pdata_calibration_valid() || !newData) return;

    // Low-pass filter (time based: poll rates differ per drive)
    const unsigned long now = millis();
    const float dt = now - lastSample;
    lastSample = now;
    filtered += (abs(motor_currentTorque) - filtered) * (dt / (PURGE_FILTER_MS + dt));

    // Spin-up: the torque stays raised for a while after the set rpm is first reached. Latch the
    // moment it gets within PURGE_SPINUP_TOL_PCT once, and judge nothing until PURGE_SPINUP_MS later.
    if(spunUpAt == 0) {
        const int16_t spinTol = max<int16_t>(setRPM * PURGE_SPINUP_TOL_PCT / 100, PURGE_RPM_TOL_MIN);
        if(abs(abs(motor_currentRPM) - setRPM) > spinTol) return;
        spunUpAt = now;
        DBG("spin-up to %d rpm: %lu ms\n", setRPM, now - startTime);
    }
    if(now - spunUpAt < PURGE_SPINUP_MS) return;

    // From here on only the torque is judged; an rpm dip under load shows up as high torque anyway
    const PurgeLevels l = purgeLevels(setRPM);
#ifdef DEBUG_CALIB
    Serial.printf("torque %.2f  idle %.2f  empty %.2f  grind %.2f\n", filtered, l.idle, l.empty, l.grind);
#endif

    // Grinding: above the grinding level long enough
    if(filtered > l.grind) {
        if(aboveSince == 0) aboveSince = now;
        if(now - aboveSince >= PURGE_GRIND_CONFIRM_MS && !ready_purge) {
            ready_purge = true;
            disp_updateRequired = true;
        }
    } else {
        aboveSince = 0;
    }

    // Empty-running samples (for the drift correction)
    if(filtered <= l.empty) {
        if(idleSince == 0) idleSince = now;
        idleSum += filtered;
        idleCount++;
    } else {
        idleSum = 0;
        idleCount = 0;
        idleSince = 0;
    }

    if(!ready_purge) return;
    if(filtered > l.empty) lastActivity = now;   // still beans (hysteresis band counts as grinding)

    // Empty for "purge delay": purge
    if(now - lastActivity > (unsigned long)Menu2[SETPURGEDELAY].value) {
        learnIdle();
        disp_updateRequired = true;
        ready_purge = false;
        aboveSince = 0;
        state = PURGING;
    }
}

// Purge: pause, forward burst, (pause, reverse burst), done.
static void do_purge() {
    static unsigned long lastCall = 0;
    static unsigned long startTime = 0;
    static uint8_t lastPhase = 0xFF;
    const unsigned long pause = Menu2[SETPURGEOFFTIME].value;
    const unsigned long duration = Menu2[SETPURGETIME].value;
    const int16_t maxRpm = Menu4[SETMAX].value;
    uint8_t phase = 0;

    // As grinding / GbW / calibration: no drive, no purge (a reconnect mid-purge must not spin up)
    if(commStatus != COMM_CONNECTED) {
        motor_setRPM = 0;
        state = IDLE;
        error = 101;   // "No drive connection" on the main screen
        disp_updateRequired = true;
        return;
    }

    if(millis() - lastCall > 500) {   // first call in a while
        startTime = millis();
        lastPhase = 0xFF;
        DBG("purge\n");
        if(Menu2[SETPURGERPM].value == 0 && Menu2[SETPURGEREVERSE].value == 0) state = IDLE;
    }
    lastCall = millis();
    const unsigned long t = millis() - startTime;

    if(t < pause) {
        if(pause > 0) motor_setRPM = 0;
        phase = 1;
    } else if(t < pause + duration) {
        motor_setRPM = min(Menu2[SETPURGERPM].value, maxRpm);
        phase = 2;
    } else if(Menu2[SETPURGEREVERSE].value == 0) {
        motor_setRPM = 0;
        state = IDLE;
        phase = 5;
    } else if(t < 2 * pause + duration) {
        motor_setRPM = 0;
        phase = 3;
    } else if(t < 2 * pause + 2 * duration) {
        motor_setRPM = -min(Menu2[SETPURGEREVERSE].value, maxRpm);
        phase = 4;
    } else {
        motor_setRPM = 0;
        state = IDLE;
        phase = 5;
    }

    if(phase != lastPhase) {
        disp_updateRequired = true;
        lastPhase = phase;
    }
}

// First connection to a drive without a calibration for it: ask once per boot.
static void calibrationPromptCheck() {
    static bool asked = false;
    static unsigned long readySince = 0;
    if(asked || (state != IDLE && state != IDLE_GBW)) return;
    if(commStatus != COMM_CONNECTED || currentStatus != MOTOR_READY) {
        readySince = 0;
        return;
    }
    if(readySince == 0) readySince = millis();
    if(millis() - readySince < 2000) return;   // connected and stable for 2 s
    asked = true;
    if(pdata_calibration_valid()) return;
    calPromptReturn = state;
    state = CAL_PROMPT;
    markActivity("calibration prompt");
    disp_updateRequired = true;
}

// Something happened: restart the sleep (and dim) timer. Debug builds log what it was, so a
// timer that never runs out shows its cause on the serial monitor.
void markActivity(const char* why) {
    lastActivity = millis();
#ifdef DEBUG
    static const char* lastWhy = nullptr;
    static unsigned long lastLog = 0;
    if(why != lastWhy || millis() - lastLog > 5000) {   // repeats (e.g. while grinding) every 5 s
        DBG("activity: %s\n", why);
        lastWhy = why;
        lastLog = millis();
    }
#endif
}

static void sleepTimeCheck() {
    if(Menu1[SETSLEEP].value == 0) return;
    if(state == GRINDING || state == GRINDING_GBW || state == PURGING || state == CALIBRATING) return;
    const unsigned long sleepAfter = (unsigned long)Menu1[SETSLEEP].value * 60000UL;
#ifdef DEBUG
    static unsigned long lastLog = 0;
    if(millis() - lastLog > 30000) {
        lastLog = millis();
        const unsigned long idle = millis() - lastActivity;
        DBG("sleep timer: idle %lu s of %lu s (state %d)\n", idle / 1000, sleepAfter / 1000, (int)state);
    }
#endif
    if(millis() - lastActivity > sleepAfter) {
        state = SLEEPING;
        DBG("sleep: %lu min without activity\n", (unsigned long)Menu1[SETSLEEP].value);
    }
}

// Deep sleep until the start button or the encoder button is pressed. Wake-up = normal boot.
#if BOARD_WAKE_ENC_BTN
static constexpr uint64_t WAKE_PIN_MASK = (1ULL << PIN_BTN) | (1ULL << PIN_ENC_BTN);
#else
static constexpr uint64_t WAKE_PIN_MASK = 1ULL << PIN_BTN;   // encoder button is not an RTC IO
#endif

void sleep_init() {
    delay(100);
    modbus_end();                      // UART off, transceiver parked in receive (DE low)
    ledcDetach(PIN_LCD_BL);
    pinMode(PIN_LCD_BL, OUTPUT);
    digitalWrite(PIN_LCD_BL, LOW);

    rtc_bootFlag1 = true;
    rtc_gpio_hold_en((gpio_num_t)PIN_RS485_DE);
#if PIN_RS485_RE >= 0
    rtc_gpio_hold_en((gpio_num_t)PIN_RS485_RE);
#endif
    rtc_gpio_hold_en((gpio_num_t)PIN_LCD_BL);

    // The wake buttons have external pull-ups and RC debounce on the board. EXT1 makes the pins
    // RTC inputs, but leaves the RTC pad's own pull resistors as they are - and the internal
    // pull-down (~45k) can be on. V1's START pull-up is weak (51k + 10k in series): against that
    // pull-down the pin sits around 1.4 V, reads as pressed and wakes the controller at once
    // (it slept and restarted within a second). V2's stiff 10k pull-up overpowered it. So: both
    // internal pulls off on every wake pin, explicitly.
    for(uint8_t pin = 0; pin < 64; pin++) {
        if(!(WAKE_PIN_MASK & (1ULL << pin))) continue;
        rtc_gpio_pulldown_dis((gpio_num_t)pin);
        rtc_gpio_pullup_dis((gpio_num_t)pin);
    }

    // A wake pin that is low now wakes the controller straight away (it restarts at once).
    // Read before EXT1 takes the pins over as RTC inputs.
    DBG("sleep: entering deep sleep, START pin %d", digitalRead(PIN_BTN));
#if BOARD_WAKE_ENC_BTN
    DBG(", knob button pin %d", digitalRead(PIN_ENC_BTN));
#endif
    DBG(" (1 = released; 0 wakes it at once)\n");

    esp_sleep_enable_ext1_wakeup(WAKE_PIN_MASK, ESP_EXT1_WAKEUP_ANY_LOW);   // wake on press

    Serial.flush();
    esp_deep_sleep_start();
}

static void sleep_release() {
    rtc_gpio_hold_dis((gpio_num_t)PIN_RS485_DE);
#if PIN_RS485_RE >= 0
    rtc_gpio_hold_dis((gpio_num_t)PIN_RS485_RE);
#endif
    rtc_gpio_hold_dis((gpio_num_t)PIN_LCD_BL);
    // Wake-up pins come back as RTC IO: hand them back to the digital GPIO matrix
    rtc_gpio_deinit((gpio_num_t)PIN_BTN);
#if BOARD_WAKE_ENC_BTN
    rtc_gpio_deinit((gpio_num_t)PIN_ENC_BTN);
#endif
    rtc_bootFlag1 = false;
}
