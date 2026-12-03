// TOOL - JMC auto-tuner (env: tool-jmc-tune-v1, SG PCB V1). Separate firmware, never part of the
// grinder build. Guide for users: docs/jmc-guide/4-tuner.md (developer notes: docs/JMC_TUNE.md)
//
// Goal: steadier rpm and torque on the original SG98 JMC drive, and a controlled acceleration ramp.
// Speed mode with a torque limit: the drive runs a real speed loop, ramps with its own P04-14/15,
// and P05-10/11 cap the torque (P05-05 = 0, the default: internal torque limit in every mode).
// The JMC accepts parameter writes it doesn't let us read back, so the tuner starts from the
// BASELINE below (read off the drive's panel by hand) and from then on only writes values it knows.
//
// How it works (motor running unloaded, no beans):
//   1. One-time setup, stored, needs a drive restart: speed mode (P01-01 = 1), manual gains
//      (P01-02 = 0), speed from P04-02 (P04-00 = 1), and a gentle stored ramp (P04-14/15).
//   2. Each candidate gain set is judged on the running motor:
//        - steady: rpm and torque spread (standard deviation) at TEST_RPM
//        - step: TEST_RPM -> TEST_RPM + STEP_RPM (ramped at TUNE_RAMP): rise time and overshoot
//      Only a low spread is not enough: a soft loop is quiet unloaded and droops when grinding, so
//      the step response counts too. Score = weighted sum, relative to the baseline.
//   3. Coordinate search over P02-10 (speed loop gain), P02-11 (integral time) and P08-20 (torque
//      filter): each one up and down by 40 %, then 15 %, kept while the score improves by more than
//      the measurement noise. Never beyond 1/4..4x the baseline. Unstable (big spread, off target,
//      drive fault) = straight back to the best values found so far.
//   4. Quick stop: every stop is control word 3, a CiA402 quick stop, set up to decelerate on the
//      P01-22 ramp (P01-20 digit 3 = 2). Its real decel is measured and P01-22 steered towards
//      QSTOP_TARGET (100..130 ms per 1000 rpm), never faster (P01-22's reference speed is unknown).
//   5. Ramp test with ACCEL_RAMP / DECEL_RAMP from standstill.
//   Results are saved on the board (NVS namespace "jmctune", the grinder's settings are not touched)
//   and 'p' prints them ready to paste into drive_jmc.cpp.
//
// Storing: the 0x1010 "Save" word makes the drive store every write in its EEPROM. It is set only
// around the restart settings (setup, restore) and cleared (0x1010 = 0, 0) right after, and at the
// start of every run: all tuning writes are RAM only, a drive restart brings back the stored values.
//
// Safety: no ramp faster than MIN_RAMP (100 ms per 1000 rpm), in any setting this tool writes.
// Never touched: P00 (motor, comm), P01-03 rigidity (not used with manual gains), P06-00.
// Start: press START or type 's' (serial 115200). START again (or 'x') stops the motor at once.
#include <Arduino.h>
#include <Preferences.h>
#include <lvgl.h>
#include <math.h>
#include "boards/board.h"
#include "lcd.h"
#include "rs485_dir.h"
#include "ui_safe.h"

#ifndef BOARD_SG_V1
#error "The JMC tuner is for the SG PCB V1 only (env: tool-jmc-tune-v1)"
#endif

namespace {

// =====================================================================================
// 1. BASELINE: your drive's values right now, read off the drive's panel (see docs/JMC_TUNE.md).
//    The drive doesn't report these over RS485, so they have to come from you. They are where
//    tuning starts and what 'R' (restore) writes back. Defaults below are the manual's factory
//    values / what the grinder firmware writes: replace them with what YOUR panel shows.
// =====================================================================================
constexpr bool BASELINE_FILLED_IN = false;   // set to true once the values below are your drive's

constexpr uint16_t BASE_P01_01 = 2;      // control mode: 1 = speed, 2 = torque (grinder firmware: 2)  [restart]
constexpr uint16_t BASE_P01_02 = 1;      // tuning mode: 0 = manual gains, 1 = auto rigidity (fw: 1)   [restart]
constexpr uint16_t BASE_P01_03 = 1;      // rigidity level = "Motor ramp" (info only: not used manual) [restart]
constexpr uint16_t BASE_P01_04 = 300;    // inertia ratio, % (info only: not changed)
constexpr uint16_t BASE_P02_10 = 400;    // speed loop gain, 0.1 Hz          (manual default 400)
constexpr uint16_t BASE_P02_11 = 2000;   // speed loop integral time, 0.01 ms (manual default 2000)
constexpr uint16_t BASE_P08_20 = 100;    // torque command filter, 0.01 ms   (manual default 100)
constexpr uint16_t BASE_P04_00 = 0;      // speed command source: 1 = P04-02 (manual default 0)       [restart]
constexpr uint16_t BASE_P04_14 = 0;      // accel time, ms per 1000 rpm      (manual default 0)
constexpr uint16_t BASE_P04_15 = 0;      // decel time, ms per 1000 rpm      (manual default 0)
constexpr uint16_t BASE_P01_20 = 0x0000; // stop methods: the panel shows n.dcba, enter 0xdcba (n.0000 -> 0x0000)  [restart]
constexpr uint16_t BASE_P01_22 = 0;      // quick stop (E-stop) decel time, ms (manual default 0)
constexpr uint16_t BASE_P00_24 = 0x0303; // RS485 baud: the panel shows n.dcba, enter 0xdcba. A drive the grinder
                                         // firmware talks to (9600) shows n.0303  [restart]

// =====================================================================================
// 2. TEST SETTINGS
// =====================================================================================
constexpr int16_t TEST_RPM = 800;        // steady speed the gains are judged at
constexpr int16_t STEP_RPM = 200;        // speed step for the response test (800 -> 1000 -> 800)
constexpr int16_t TORQUE_PCT = 100;      // torque limit P05-10 / P05-11, % of rated
constexpr int16_t RPM_LIMIT = 1500;      // never faster, either direction: the drive's own limit
                                         // (P04-06 / P04-07, RAM) and a hard stop in the tuner
static_assert(TEST_RPM + STEP_RPM <= RPM_LIMIT, "the test speeds must stay under RPM_LIMIT");

// Ramps, P04-14 / P04-15, in ms per 1000 rpm. Never below MIN_RAMP (safety).
constexpr uint16_t MIN_RAMP = 100;       // the fastest ramp this tool ever sets: 100 ms per 1000 rpm
constexpr uint16_t TUNE_RAMP = 100;      // while tuning (step response: as close to a step as allowed)
constexpr uint16_t ACCEL_RAMP = 1000;    // the ramp to test at the end, accel
constexpr uint16_t DECEL_RAMP = 500;     //                              decel
constexpr uint16_t STORED_RAMP = 1000;   // stored with the setup: what the drive has after a restart
// Quick stop: P01-22 is "ms" without a reference speed in the manual (absolute, per 1000 rpm, or from
// rated speed). QSTOP_START is <= 100 ms per 1000 rpm in every reading (rated speed up to 3000 rpm);
// the calibration then measures and adjusts, aiming at QSTOP_TARGET, accepting QSTOP_MIN..QSTOP_MAX.
constexpr uint16_t QSTOP_START = 300;    // P01-22, stored with the setup
constexpr float QSTOP_TARGET = 115;      // ms per 1000 rpm, measured
constexpr float QSTOP_MIN = MIN_RAMP;    // never faster
constexpr float QSTOP_MAX = 130;

// Faster RS485 while tuning: more samples per second (measurements, quick-stop timing). P00-24 in
// DanielC's table (SG98-SG64 firmware, the one that set these drives to 115200 in the field: the
// panel then shows n.0707): 0x0303 9600, 0x0404 19200, 0x0505 38400, 0x0606 57600, 0x0707 115200,
// always 8N1. Written with the setup (takes effect at that same drive restart); 'N' or 'R' put the
// baseline back. The tuner finds the drive at either rate, so a missed restart only means 9600.
constexpr uint32_t FAST_BAUD = 115200;
constexpr uint16_t FAST_P00_24 = 0x0707;
static_assert(TUNE_RAMP >= MIN_RAMP && ACCEL_RAMP >= MIN_RAMP && DECEL_RAMP >= MIN_RAMP && STORED_RAMP >= MIN_RAMP,
              "no ramp faster than MIN_RAMP (100 ms per 1000 rpm)");

constexpr uint32_t SETTLE_MS = 1500;     // after a change, before measuring
constexpr uint32_t STEADY_MS = 3000;     // steady measurement
constexpr uint32_t STEP_MS = 1500;       // step response measurement
constexpr float W_TORQUE = 0.5f;         // score weights (rpm spread counts 1)
constexpr float W_OVERSHOOT = 1.0f;      // overshoot as a fraction of STEP_RPM
constexpr float W_RISE = 0.5f;           // rise time relative to the baseline's
constexpr float MIN_GAIN_FACTOR = 0.25f; // never below / above these multiples of the baseline
constexpr float MAX_GAIN_FACTOR = 4.0f;
constexpr float UNSTABLE_SD_RPM = 40.0f; // rpm spread above this AND 4x the baseline's = unstable
constexpr float OFF_TARGET = 0.25f;      // mean rpm more than 25 % off target = unstable

// =====================================================================================

// Registers (0x2GII = P0G-II, CiA402 objects at their index)
namespace R {
constexpr uint16_t P00_24 = 0x2024;
constexpr uint16_t P01_01 = 0x2101, P01_02 = 0x2102, P01_20 = 0x2120, P01_22 = 0x2122;
constexpr uint16_t P02_10 = 0x2210, P02_11 = 0x2211, P08_20 = 0x2820;
constexpr uint16_t P04_00 = 0x2400, P04_02 = 0x2402, P04_06 = 0x2406, P04_07 = 0x2407, P04_14 = 0x2414, P04_15 = 0x2415;
constexpr uint16_t P05_10 = 0x2510, P05_11 = 0x2511;
constexpr uint16_t STORE = 0x1010, CONTROL = 0x6040, STATUS = 0x6041;
constexpr uint16_t SPEED = 0x606C;   // I32, rpm
constexpr uint16_t TORQUE = 0x6077;  // 0.1 %
}
constexpr uint16_t SAVE_HI = 0x6576, SAVE_LO = 0x6173;
constexpr uint16_t P01_20_SETUP = (BASE_P01_20 & 0x0FFF) | 0x2000;   // digit .3 (highest nibble) = 2: quick stop on P01-22
constexpr uint16_t CW_CONNECT = 1, CW_OFF = 3, CW_SWITCH_ON = 0x07, CW_ENABLE = 0x0F;

struct Tuned { const char* name; uint16_t addr; uint16_t base; uint16_t lo, hi; const char* unit; };
const Tuned TUNED[] = {
    {"P02-10 speed loop gain", R::P02_10, BASE_P02_10, 10, 20000, "0.1 Hz"},
    {"P02-11 speed loop integral time", R::P02_11, BASE_P02_11, 15, 51200, "0.01 ms"},
    {"P08-20 torque command filter", R::P08_20, BASE_P08_20, 0, 2500, "0.01 ms"},
};
constexpr int NT = sizeof(TUNED) / sizeof(TUNED[0]);

uint16_t lowBound(int i) { return max<uint32_t>(TUNED[i].lo, (uint32_t)(TUNED[i].base * MIN_GAIN_FACTOR)); }
uint16_t highBound(int i) {
    const uint32_t b = max<uint32_t>(TUNED[i].base, 20);   // a filter at 0 may still go up a little
    return min<uint32_t>(TUNED[i].hi, (uint32_t)(b * MAX_GAIN_FACTOR));
}

// ================================================================ bus ====
HardwareSerial& bus = Serial1;
constexpr uint8_t SLAVE = 1;
constexpr uint16_t TIMEOUT_MS = 100;
uint32_t busBaud = 9600;
uint32_t gapUs = 4000;                    // quiet line before a request: >= 3.5 characters (Modbus)
uint32_t lastBusUs = 0;
uint32_t silentWrites = 0;

void busBegin(uint32_t baud) {
    busBaud = baud;
    gapUs = baud > 19200 ? 2000 : 4000;   // Modbus: 1.75 ms above 19200, 3.5 characters (3.6 ms) at 9600
    bus.end();
    pinMode(PIN_RS485_DE, OUTPUT);
    digitalWrite(PIN_RS485_DE, LOW);
    bus.begin(baud, SERIAL_8N1, PIN_RS485_RX, PIN_RS485_TX);
    bool ok = bus.setPins(-1, -1, -1, PIN_RS485_DE);   // DE = UART RTS
    ok = ok && bus.setHwFlowCtrlMode(UART_HW_FLOWCTRL_DISABLE);
    ok = ok && bus.setMode(UART_MODE_RS485_HALF_DUPLEX);
    rs485_route_re();
    if(!ok) Serial.println("!! RS485 half-duplex mode failed: nothing can be sent");
    lastBusUs = micros();
}

uint16_t crc16(const uint8_t* b, size_t n) {
    uint16_t crc = 0xFFFF;
    for(size_t i = 0; i < n; i++) {
        crc ^= b[i];
        for(int k = 0; k < 8; k++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

size_t finish(uint8_t* f, size_t n) {
    const uint16_t c = crc16(f, n);
    f[n] = c & 0xFF;
    f[n + 1] = c >> 8;
    return n + 2;
}

// One request, one reply: true = a valid, complete reply of expectLen bytes (in rx)
uint8_t rx[16];
bool transact(const uint8_t* req, size_t n, size_t expectLen) {
    while(bus.available()) bus.read();   // a late reply to an earlier request
    while((uint32_t)(micros() - lastBusUs) < gapUs) delayMicroseconds(100);
    bus.write(req, n);
    bus.flush();
    const uint32_t t0 = millis();
    size_t len = 0;
    uint32_t lastRx = 0;
    for(;;) {
        while(bus.available() && len < sizeof(rx)) { rx[len++] = bus.read(); lastRx = micros(); }
        if(len >= expectLen) break;
        if(len > 0 && (uint32_t)(micros() - lastRx) > gapUs + 1000) break;   // short (exception) frame
        if(len == 0 && millis() - t0 > TIMEOUT_MS) break;
    }
    lastBusUs = micros();
    return len == expectLen && rx[0] == SLAVE && rx[1] == req[1] &&
           crc16(rx, len - 2) == (uint16_t)(rx[len - 2] | (rx[len - 1] << 8));
}

bool readRegs(uint16_t addr, uint8_t count, uint16_t* v) {
    uint8_t f[8] = {SLAVE, 0x03, (uint8_t)(addr >> 8), (uint8_t)addr, 0, count};
    if(!transact(f, finish(f, 6), 5 + 2 * count) || rx[2] != 2 * count) return false;
    for(int i = 0; i < count; i++) v[i] = (rx[3 + 2 * i] << 8) | rx[4 + 2 * i];
    return true;
}

// The JMC often answers nothing to a write it did take: a silent write is counted, not an error
bool write06(uint16_t addr, uint16_t v) {
    uint8_t f[8] = {SLAVE, 0x06, (uint8_t)(addr >> 8), (uint8_t)addr, (uint8_t)(v >> 8), (uint8_t)v};
    const bool ok = transact(f, finish(f, 6), 8) && memcmp(rx, f, 6) == 0;
    if(!ok) silentWrites++;
    return ok;
}

bool writeStore(uint16_t hi, uint16_t lo) {
    uint8_t f[13] = {SLAVE, 0x10, (uint8_t)(R::STORE >> 8), (uint8_t)R::STORE, 0, 2, 4,
                     (uint8_t)(hi >> 8), (uint8_t)hi, (uint8_t)(lo >> 8), (uint8_t)lo};
    return transact(f, finish(f, 11), 8);
}

// "Save" on: the writes after it are stored in the drive's EEPROM
bool saveOn() { return writeStore(SAVE_HI, SAVE_LO); }

// "Save" off: writes after it are RAM only (gone at the drive's next restart)
void saveOff() {
    const bool ok = writeStore(0, 0);
    uint16_t v[2];
    if(readRegs(R::STORE, 2, v))
        Serial.printf("# Save word cleared (%s), 0x1010 reads 0x%04X 0x%04X: writes from here on are RAM only\n",
                      ok ? "ack" : "no ack", v[0], v[1]);
    else
        Serial.printf("# Save word cleared (%s, 0x1010 not readable): writes from here on are RAM only\n",
                      ok ? "ack" : "no ack");
}

// Ramps: never faster than MIN_RAMP, whatever the caller asks
void writeRamp(uint16_t accel, uint16_t decel) {
    write06(R::P04_14, max(accel, MIN_RAMP));
    write06(R::P04_15, max(decel, MIN_RAMP));
}

// ================================================================ display + input ====
lv_obj_t* stateLbl;
lv_obj_t* lineLbl;
lv_obj_t* hintLbl;

lv_obj_t* centred(const lv_font_t* font, lv_coord_t y, lv_color_t color) {
    lv_obj_t* l = lv_label_create(lv_scr_act());
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, color, 0);
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    const lv_coord_t h = lv_font_get_line_height(font);
    const lv_coord_t side = max<lv_coord_t>(10, ui_row_inset(y, h) + 4);
    lv_obj_set_width(l, LCD_WIDTH - 2 * side);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(l, LV_ALIGN_TOP_MID, 0, y);
    lv_label_set_text(l, "");
    return l;
}

void uiInit() {
    lcd_init();
    lv_obj_t* scr = lv_obj_create(nullptr);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_scr_load(scr);
    lv_label_set_text(centred(&lv_font_montserrat_24, 22, lv_color_white()), "JMC tuner");
    stateLbl = centred(&lv_font_montserrat_16, 62, lv_palette_main(LV_PALETTE_CYAN));
    lineLbl = centred(&lv_font_montserrat_14, 105, lv_color_hex(0xC8C8C8));
    hintLbl = centred(&lv_font_montserrat_14, 190, lv_palette_main(LV_PALETTE_YELLOW));
    lv_refr_now(nullptr);
    lcd_backlight(200);
}

void show(const char* state, const char* hint) {
    lv_label_set_text(stateLbl, state);
    lv_label_set_text(hintLbl, hint);
}

volatile bool stopRequested = false;
bool running = false;
char pendingCmd = 0;

// START: one event per press, 30 ms after it went down (debounced) - the motor stops on the press,
// not on the release
bool startPressed() {
    static bool down = false, fired = false;
    static uint32_t since = 0;
    const bool now = digitalRead(PIN_BTN) == LOW;
    if(now && !down) { down = true; fired = false; since = millis(); }
    if(!now) down = false;
    if(down && !fired && millis() - since > 30) { fired = true; return true; }
    return false;
}

void uiPump() {
    static uint32_t lastUi = 0;
    if(millis() - lastUi >= 30) {
        lastUi = millis();
        lv_timer_handler();
        digitalWrite(PIN_BTN_LED, running ? ((millis() / 250) % 2) : HIGH);
    }
    while(Serial.available()) {
        const char c = Serial.read();
        if(c == '\r' || c == '\n' || c == ' ') continue;
        if(running) {
            if(c == 'x' || c == 'X') { stopRequested = true; Serial.println("# stop requested"); }
        } else {
            pendingCmd = c;
        }
    }
    if(startPressed()) {
        if(running) { stopRequested = true; Serial.println("# stop requested (START)"); }
        else pendingCmd = 'S';   // the button: 's' after a confirmation on screen
    }
}

// ================================================================ saved state ====
// "setup": the restart setup was written (cleared again when the drive turns out not to be in it).
constexpr uint32_t RESULT_MAGIC = 0x4A4D5403;
struct Result {
    uint32_t magic;
    uint8_t complete;
    int16_t rpm;
    uint16_t base[NT];
    uint16_t best[NT];
    float baseRpmSd, bestRpmSd, baseTqSd, bestTqSd;   // rpm, %
    float baseOs, bestOs, baseRise, bestRise;         // rpm, ms
    float bestScore;
    uint16_t accelRamp, decelRamp;                   // ms per 1000 rpm
    float rampRiseMs, rampOs, rampStopMs;            // measured: to 90 %, overshoot, to standstill
    uint16_t qstopMs;                                // P01-22 found (0 = quick stop not calibrated)
    float qstopPer1000;                              // its measured decel, ms per 1000 rpm
    uint32_t silentWrites;
};
Result result = {};
Preferences prefs;

constexpr uint8_t SETUP_VERSION = 3;   // 2: with the quick stop (P01-20 / P01-22), 3: and 115200 baud
bool setupDone() { return prefs.getUChar("setupV", 0) == SETUP_VERSION; }
void setSetupDone(bool on) { prefs.putUChar("setupV", on ? SETUP_VERSION : 0); }
void saveResult() { prefs.putBytes("result", &result, sizeof(result)); }
bool loadResult() {
    return prefs.getBytes("result", &result, sizeof(result)) == sizeof(result) && result.magic == RESULT_MAGIC;
}

// ================================================================ motor ====
bool motorOn = false;
uint16_t applied[NT];   // what the drive has for the tuned parameters (as written)

void setSpeed(int16_t rpm) { write06(R::P04_02, (uint16_t)rpm); }

// Ramp and torque limit first, speed 0, enable, then the speed: the drive ramps up by itself
bool motorStart(int16_t rpm, uint16_t accel, uint16_t decel) {
    write06(R::P04_06, RPM_LIMIT);                // speed limits, both directions (RAM)
    write06(R::P04_07, (uint16_t)(-RPM_LIMIT));
    rpm = constrain(rpm, -RPM_LIMIT, RPM_LIMIT);
    writeRamp(accel, decel);
    write06(R::P05_10, TORQUE_PCT);
    write06(R::P05_11, (uint16_t)(-TORQUE_PCT));
    setSpeed(0);
    if(!write06(R::CONTROL, CW_SWITCH_ON) || !write06(R::CONTROL, CW_ENABLE)) {
        Serial.println("!! the drive did not acknowledge the control word: not started");
        write06(R::CONTROL, CW_OFF);
        return false;
    }
    motorOn = true;
    setSpeed(rpm);
    return true;
}

bool readRpm(float* rpm) {
    uint16_t v[2];
    if(!readRegs(R::SPEED, 2, v)) return false;
    *rpm = (float)(int32_t)(((uint32_t)v[0] << 16) | v[1]);
    return true;
}

// Always safe to call: quick stop (control word 3: the P01-22 ramp), then wait for standstill
void motorStop() {
    show("Stopping...", "");
    lv_timer_handler();
    for(int i = 0; i < 5 && !write06(R::CONTROL, CW_OFF); i++) delay(50);
    setSpeed(0);
    const uint32_t t0 = millis();
    float rpm = 1000;
    while(millis() - t0 < 6000) {
        if(readRpm(&rpm) && fabsf(rpm) < 30) break;
        delay(20);
    }
    motorOn = false;
}

void apply(const uint16_t* v) {
    for(int i = 0; i < NT; i++) {
        if(applied[i] == v[i]) continue;
        write06(TUNED[i].addr, v[i]);
        applied[i] = v[i];
    }
}

// ================================================================ measuring ====
struct Stats {
    uint32_t n = 0;
    double mean = 0, m2 = 0;
    float lo = 1e9f, hi = -1e9f;
    void add(float x) {
        n++;
        const double d = x - mean;
        mean += d / n;
        m2 += d * (x - mean);
        lo = min(lo, x);
        hi = max(hi, x);
    }
    float sd() const { return n > 1 ? (float)sqrt(m2 / (n - 1)) : 0; }
};

struct Eval {
    bool ok = false;          // measured completely
    bool unstable = false;
    const char* why = "";
    float rpmMean = 0, rpmSd = 0, rpmP2p = 0, tqSd = 0;
    float overshoot = 0, riseMs = 0;
    float score = 0;
};
Eval baseRef;   // baseline, for the relative score
float baseUnstableSd = UNSTABLE_SD_RPM;

bool faulted() {
    uint16_t sw;
    return readRegs(R::STATUS, 1, &sw) && (sw & 0x0008);
}

bool overspeed(float r, float target) {
    return fabsf(r) > RPM_LIMIT + 50 || r > target * (1 + 2 * OFF_TARGET) + 100;
}

// No valid answer this many times in a row: the drive is gone (switched off?) - the run stops
constexpr uint8_t LOST_AFTER = 15;
uint8_t missed = 0;
bool driveLost = false;
bool answered(bool ok) {
    missed = ok ? 0 : missed + 1;
    if(missed >= LOST_AFTER && !driveLost) {
        driveLost = stopRequested = true;
        Serial.println("!! the drive stopped answering (switched off?): run stopped");
    }
    return ok;
}

// Samples for ms: speed twice, torque once; status every ~1 s. Stops early when it runs away.
bool sample(uint32_t ms, float target, Stats* rpm, Stats* tq, Eval& e) {
    const uint32_t t0 = millis();
    uint32_t lastStatus = t0;
    uint8_t k = 0;
    while(millis() - t0 < ms) {
        uiPump();
        if(stopRequested) { e.why = "stopped"; return false; }
        if(k++ % 3 < 2) {
            float r;
            if(answered(readRpm(&r))) {
                if(rpm) rpm->add(r);
                if(overspeed(r, target)) { e.unstable = true; e.why = "overspeed"; return false; }
            }
        } else if(tq) {
            uint16_t v;
            if(readRegs(R::TORQUE, 1, &v)) tq->add((int16_t)v / 10.0f);
        }
        if(millis() - lastStatus > 1000) {
            lastStatus = millis();
            if(faulted()) { e.unstable = true; e.why = "drive fault"; return false; }
        }
    }
    return true;
}

// Speed command from -> to (ramped by the drive): time to 90 % of the change, overshoot
bool stepResponse(float from, float to, uint32_t ms, float& riseMs, float& overshoot, Eval& e) {
    setSpeed((int16_t)to);
    const uint32_t t0 = millis();
    float peak = -1e9f;
    riseMs = ms;
    bool risen = false;
    while(millis() - t0 < ms) {
        uiPump();
        if(stopRequested) { e.why = "stopped"; return false; }
        float r;
        if(!answered(readRpm(&r))) continue;
        peak = max(peak, r);
        if(!risen && r >= from + 0.9f * (to - from)) { riseMs = millis() - t0; risen = true; }
        if(overspeed(r, to)) { e.unstable = true; e.why = "overspeed"; return false; }
    }
    overshoot = max(0.0f, peak - to);
    return true;
}

float scoreOf(const Eval& e) {
    const float rpmSd0 = max(baseRef.rpmSd, 0.5f), tqSd0 = max(baseRef.tqSd, 0.1f), rise0 = max(baseRef.riseMs, 30.0f);
    return e.rpmSd / rpmSd0 + W_TORQUE * e.tqSd / tqSd0 + W_OVERSHOOT * e.overshoot / STEP_RPM + W_RISE * e.riseMs / rise0;
}

// The motor runs at TEST_RPM before and after
Eval evaluate(const uint16_t* v, const char* label) {
    Eval e;
    apply(v);
    Stats settle;
    if(!sample(SETTLE_MS, TEST_RPM, &settle, nullptr, e)) return e;
    Stats rpm, tq;
    if(!sample(STEADY_MS, TEST_RPM, &rpm, &tq, e)) return e;
    e.rpmMean = rpm.mean;
    e.rpmSd = rpm.sd();
    e.rpmP2p = rpm.hi - rpm.lo;
    e.tqSd = tq.sd();
    if(fabsf(e.rpmMean - TEST_RPM) > OFF_TARGET * TEST_RPM) { e.unstable = true; e.why = "off target"; }
    else if(e.rpmSd > baseUnstableSd) { e.unstable = true; e.why = "rpm spread too big"; }
    if(!e.unstable) {
        const bool done = stepResponse(TEST_RPM, TEST_RPM + STEP_RPM, STEP_MS, e.riseMs, e.overshoot, e);
        setSpeed(TEST_RPM);
        if(!done) return e;
        e.ok = true;
        e.score = scoreOf(e);
    }
    Serial.printf("%-12s", label);
    for(int i = 0; i < NT; i++) Serial.printf(" %5u", v[i]);
    if(e.ok) {
        Serial.printf(" | rpm %6.1f sd %5.1f p2p %5.0f | tq sd %5.2f %% | step rise %4.0f ms over %4.0f rpm | score %.3f\n",
                      e.rpmMean, e.rpmSd, e.rpmP2p, e.tqSd, e.riseMs, e.overshoot, e.score);
        char line[96];
        snprintf(line, sizeof(line), "%s\nrpm %.0f +/- %.1f   torque +/- %.1f %%\nscore %.3f", label, e.rpmMean,
                 e.rpmSd, e.tqSd, e.score);
        lv_label_set_text(lineLbl, line);
    } else {
        Serial.printf(" | %s %s\n", e.unstable ? "UNSTABLE:" : "", e.why);
    }
    return e;
}

// ================================================================ the run ====
// The drive at the rate the bus is on, else the fast rate, else 9600 (8N1, DanielC's framing)
bool answersAt(uint32_t baud) {
    if(baud != busBaud) busBegin(baud);
    uint16_t sw;
    for(int i = 0; i < 3; i++) {   // the first request after a rate switch can get lost
        if(readRegs(R::STATUS, 1, &sw)) return true;
        delay(100);
    }
    return false;
}

bool findDrive() {
    const uint32_t first = busBaud;
    const uint32_t order[] = {first, FAST_BAUD, 9600};
    for(int i = 0; i < 3; i++) {
        const uint32_t b = order[i];
        if(i > 0 && b == first) continue;   // tried already
        if(answersAt(b)) {
            Serial.printf("# drive answers at %lu baud%s\n", (unsigned long)b,
                          b == FAST_BAUD ? "" : setupDone() ? " (not at the fast rate: P00-24 didn't take, tuning is slower)" : "");
            prefs.putULong("baud", b);
            return true;
        }
    }
    return false;
}

// P00-24 stored (Save on / write / Save on / Save off). It may switch at once (manual) or at the next
// restart (DanielC, field reports): the Save words go out at whichever rate answers afterwards.
void writeBaud(uint16_t word, uint32_t newBaud) {
    const uint32_t oldBaud = busBaud;
    saveOn();
    write06(R::P00_24, word);
    if(answersAt(oldBaud)) {
        saveOn();
        saveOff();
        Serial.printf("# P00-24 = 0x%04X stored: the drive changes to %lu baud at its next restart\n", word,
                      (unsigned long)newBaud);
    } else if(answersAt(newBaud)) {
        saveOn();
        saveOff();
        Serial.printf("# P00-24 = 0x%04X: the drive switched to %lu baud at once (stored)\n", word, (unsigned long)newBaud);
    } else {
        Serial.printf("!! after P00-24 = 0x%04X the drive answers at neither %lu nor %lu baud: restart the drive,\n",
                      word, (unsigned long)oldBaud, (unsigned long)newBaud);
        Serial.println("!! the tuner looks for it at both. Still nothing: the normal controller firmware's Drive recovery finds it.");
    }
}

bool checkReady() {
    if(!BASELINE_FILLED_IN) {
        Serial.println("!! Fill in the BASELINE at the top of test_fw/jmc_tune/main.cpp with your drive's panel values,");
        Serial.println("!! set BASELINE_FILLED_IN = true and upload again. Nothing was sent to the drive.");
        show("Baseline not filled in", "See the serial monitor");
        return false;
    }
    if(findDrive()) return true;
    Serial.println("!! no answer from the drive at 9600 or 115200: drive on? RS485 cable?");
    show("No answer from the drive", "Check cable/power.\nSTART = try again");
    return false;
}

bool needsSetup() {
    const bool alreadyThere = BASE_P01_01 == 1 && BASE_P01_02 == 0 && BASE_P04_00 == 1;
    return !alreadyThere && !setupDone();
}

// The restart settings, stored: Save on, write, Save again (in case Save stores at that moment
// rather than arming the writes after it), Save off.
void writeSetup() {
    Serial.println("\n# ==== SETUP: speed mode, manual gains (takes effect after a drive restart) ====");
    write06(R::CONTROL, CW_CONNECT);
    saveOn();
    write06(R::P01_01, 1);
    write06(R::P01_02, 0);
    write06(R::P04_00, 1);
    write06(R::P04_02, 0);
    writeRamp(STORED_RAMP, STORED_RAMP);
    write06(R::P01_20, P01_20_SETUP);
    write06(R::P01_22, QSTOP_START);
    const bool saved = saveOn();
    saveOff();
    Serial.printf("# stored: P01-01 = 1, P01-02 = 0, P04-00 = 1, P04-02 = 0, P04-14/15 = %u ms/1000 rpm,\n", STORED_RAMP);
    Serial.printf("#         P01-20 = 0x%04X (quick stop on P01-22), P01-22 = %u ms; Save %s\n", P01_20_SETUP,
                  QSTOP_START, saved ? "ok" : "not acknowledged");
    Serial.printf("# After the restart, check on the panel: P01-20 must show n.%X%X%X%X (if it shows the 2 on the\n",
                  (P01_20_SETUP >> 12) & 0xF, (P01_20_SETUP >> 8) & 0xF, (P01_20_SETUP >> 4) & 0xF, P01_20_SETUP & 0xF);
    Serial.println("# right instead, the digit order is the other way round: tell us, and 'R' restores).");
    if(busBaud != FAST_BAUD) writeBaud(FAST_P00_24, FAST_BAUD);   // last: it may switch at once
    setSetupDone(true);
    Serial.println("# NOW: restart the drive: drive off, wait 15-20 s, on. Then press START again.");
    show("Restart the drive", "Drive off, wait 20 s,\non, then press START");
}

// Does the motor follow P04-02 at all? (not = the drive isn't in speed mode yet)
bool modeTakes() {
    Eval e;
    Stats rpm;
    // the ramp up first: TEST_RPM at the ramp being used, plus a second
    sample(TEST_RPM * (uint32_t)TUNE_RAMP / 1000 + 1000, TEST_RPM, nullptr, nullptr, e);
    if(!stopRequested && !e.unstable) sample(1000, TEST_RPM, &rpm, nullptr, e);
    if(stopRequested || e.unstable) return false;
    if(rpm.n > 0 && rpm.mean > TEST_RPM * 0.5f) return true;
    Serial.printf("!! the motor doesn't follow the speed command (%.0f rpm): the drive isn't in speed mode yet.\n", rpm.mean);
    Serial.println("!! Restart the drive (drive off, wait 15-20 s, on) and press START.");
    setSetupDone(false);   // the next START writes the setup again (the grinder firmware may have changed it)
    show("Drive not in speed mode", "Drive off, wait 20 s,\non, then press START");
    return false;
}

// One quick stop from the running motor: ms per 1000 rpm, from the control word to 10 % of the speed it
// had, the crossing interpolated between samples. < 0 = not measured (stopped, lost, never got slow).
float quickStopOnce() {
    float v0 = 0, r = 0;
    if(!answered(readRpm(&v0)) || v0 < TEST_RPM / 2) return -1;
    const uint32_t t0 = millis();
    write06(R::CONTROL, CW_OFF);   // quick stop
    motorOn = false;
    float prevR = v0;
    uint32_t prevT = 0;
    while(millis() - t0 < 3000) {
        uiPump();
        if(!answered(readRpm(&r))) { if(driveLost) return -1; continue; }
        const uint32_t t = millis() - t0;
        if(r <= 0.1f * v0) {
            const float tx = prevT + (prevR - 0.1f * v0) / max(prevR - r, 1.0f) * (t - prevT);
            setSpeed(0);
            return tx / (0.9f * v0) * 1000;
        }
        prevR = r;
        prevT = t;
    }
    setSpeed(0);
    return -1;
}

bool quickStopCal() {
    show("Quick stop test", "START = stop");
    Serial.printf("# ---- quick stop: P01-22 towards %.0f ms per 1000 rpm (accepted %.0f..%.0f), never faster ----\n",
                  QSTOP_TARGET, QSTOP_MIN, QSTOP_MAX);
    uint16_t p = QSTOP_START;
    for(int attempt = 0; attempt < 5 && !stopRequested; attempt++) {
        write06(R::P01_22, p);
        if(!motorOn) {
            if(!motorStart(TEST_RPM, TUNE_RAMP, TUNE_RAMP)) return false;
            Eval w;
            if(!sample(TEST_RPM * (uint32_t)TUNE_RAMP / 1000 + 1500, TEST_RPM, nullptr, nullptr, w)) return false;
        }
        const float m = quickStopOnce();
        if(m < 0) { Serial.println("# quick stop: not measured"); return !stopRequested; }
        Serial.printf("qstop  P01-22 %5u ms -> %6.0f ms per 1000 rpm\n", p, m);
        if(attempt == 0 && m < 0.6f * QSTOP_MIN) {
            Serial.println("!! the quick stop is much faster than P01-22 allows: it doesn't follow P01-22 (P01-20 digit 3");
            Serial.println("!! not active yet? check the panel for n.2xxx). P01-22 left as it is, not calibrated.");
            return true;
        }
        result.qstopMs = p;
        result.qstopPer1000 = m;
        if(m >= QSTOP_MIN && m <= QSTOP_MAX) break;
        // linear in P01-22 whatever its reference: aim at the target, so the next one lands >= QSTOP_MIN
        const uint32_t next = (uint32_t)(p * QSTOP_TARGET / m + 0.5f);
        if(next == p || next < 10 || next > 60000) break;
        if(m < QSTOP_MIN) Serial.println("# faster than allowed: P01-22 up");
        p = next;
    }
    if(result.qstopPer1000 < QSTOP_MIN && result.qstopMs) {   // never leave a too fast one in place
        result.qstopMs = QSTOP_START;
        write06(R::P01_22, QSTOP_START);
        Serial.println("# quick stop stayed too fast: P01-22 back to the start value");
    }
    Serial.printf("# quick stop: P01-22 = %u ms (%.0f ms per 1000 rpm)\n", result.qstopMs, result.qstopPer1000);
    return true;
}

void tune() {
    result = {};
    result.magic = RESULT_MAGIC;
    result.rpm = TEST_RPM;
    uint16_t base[NT], best[NT];
    for(int i = 0; i < NT; i++) base[i] = best[i] = result.base[i] = result.best[i] = TUNED[i].base;

    Serial.printf("\n# ==== TUNING: speed mode, %d rpm, step %d rpm, torque limit %d %%, ramp %u ms/1000 rpm ====\n",
                  TEST_RPM, STEP_RPM, TORQUE_PCT, TUNE_RAMP);
    Serial.printf("# columns: label  ");
    for(int i = 0; i < NT; i++) Serial.printf(" %.6s", TUNED[i].name);
    Serial.println("  | steady rpm, spread (sd), peak-to-peak | torque spread | step response | score");
    show("Tuning: baseline", "START = stop");
    for(int i = 0; i < NT; i++) applied[i] = 0xFFFF;   // unknown: written on the first apply
    apply(base);
    if(!motorStart(TEST_RPM, TUNE_RAMP, TUNE_RAMP)) return;
    if(!modeTakes()) return;
    {   // how fast the measurements come: shown in the log
        float r;
        const uint32_t t0 = micros();
        for(int i = 0; i < 30; i++) readRpm(&r);
        Serial.printf("# bus: %lu baud, %.0f speed reads per second\n", (unsigned long)busBaud, 30e6f / (micros() - t0));
    }

    // Baseline twice: the reference, and how much the score wanders by itself (noise)
    baseUnstableSd = 1e9f;
    baseRef.rpmSd = baseRef.tqSd = 1;
    baseRef.riseMs = 100;
    const Eval b1 = evaluate(base, "baseline");
    if(!b1.ok) return;
    baseRef = b1;
    const Eval b2 = evaluate(base, "baseline");
    if(!b2.ok) return;
    baseRef.rpmSd = (b1.rpmSd + b2.rpmSd) / 2;
    baseRef.tqSd = (b1.tqSd + b2.tqSd) / 2;
    baseRef.riseMs = (b1.riseMs + b2.riseMs) / 2;
    baseRef.overshoot = (b1.overshoot + b2.overshoot) / 2;
    baseUnstableSd = max(UNSTABLE_SD_RPM, 4 * baseRef.rpmSd);
    const float s1 = scoreOf(b1), s2 = scoreOf(b2);
    float bestScore = (s1 + s2) / 2;
    const float noise = max(0.03f, 1.5f * fabsf(s1 - s2));
    Serial.printf("# baseline score %.3f, noise %.3f: a change has to win by more than that\n", bestScore, noise);

    // Do the gains do anything? Speed loop gain at half: must change the score.
    {
        uint16_t probe[NT];
        memcpy(probe, base, sizeof(probe));
        probe[0] = max<uint16_t>(lowBound(0), base[0] / 2);
        const Eval e = evaluate(probe, "check");
        apply(base);
        if(stopRequested) return;
        if(e.ok && fabsf(e.score - bestScore) < 2 * noise) {
            Serial.println("!! halving the speed loop gain changed nothing measurable: the drive still runs auto");
            Serial.println("!! rigidity. Restart the drive (off, 15-20 s, on), press START (the setup is written again).");
            setSetupDone(false);
            show("Gains have no effect", "Drive off, wait 20 s,\non, then press START");
            return;
        }
    }

    // Coordinate search
    const float factors[] = {1.4f, 1.15f};
    for(float f : factors) {
        for(int p = 0; p < NT && !stopRequested; p++) {
            char state[48];
            snprintf(state, sizeof(state), "Tuning %.6s (x%.2f)", TUNED[p].name, f);
            show(state, "START = stop");
            bool improved = false;
            for(int dir = 1; dir >= -1 && !improved && !stopRequested; dir -= 2) {
                for(;;) {
                    uint16_t cand[NT];
                    memcpy(cand, best, sizeof(cand));
                    const uint32_t cur = max<uint32_t>(best[p], 10);
                    uint32_t next = dir > 0 ? (uint32_t)(cur * f + 0.5f) : (uint32_t)(cur / f + 0.5f);
                    next = constrain(next, (uint32_t)lowBound(p), (uint32_t)highBound(p));
                    if(next == best[p]) break;
                    cand[p] = next;
                    char label[16];
                    snprintf(label, sizeof(label), "%.6s %s", TUNED[p].name, dir > 0 ? "up" : "down");
                    const Eval e = evaluate(cand, label);
                    if(stopRequested) break;
                    if(e.ok && e.score < bestScore - noise) {
                        memcpy(best, cand, sizeof(best));
                        bestScore = e.score;
                        improved = true;
                        memcpy(result.best, best, sizeof(best));
                        continue;
                    }
                    apply(best);   // back to the best so far (unstable: at once)
                    if(e.unstable) { Eval w; sample(1500, TEST_RPM, nullptr, nullptr, w); }   // let it calm down
                    break;
                }
            }
        }
    }
    if(stopRequested) return;

    // Before / after, under the same conditions
    show("Final check", "START = stop");
    Serial.println("# ---- final: baseline and the best values once more ----");
    const Eval fb = evaluate(base, "baseline");
    const Eval fa = evaluate(best, "best");
    apply(best);
    if(!fb.ok || !fa.ok) return;
    result.baseRpmSd = fb.rpmSd; result.bestRpmSd = fa.rpmSd;
    result.baseTqSd = fb.tqSd;   result.bestTqSd = fa.tqSd;
    result.baseOs = fb.overshoot; result.bestOs = fa.overshoot;
    result.baseRise = fb.riseMs; result.bestRise = fa.riseMs;
    result.bestScore = fa.score;
    memcpy(result.best, best, sizeof(best));

    // Quick stop calibration (the motor runs at TEST_RPM with the best values)
    if(!quickStopCal()) return;

    // Ramp test from standstill with the best values (the drive ramps, P04-14/15)
    if(!motorOn && !motorStart(0, TUNE_RAMP, TUNE_RAMP)) return;
    show("Ramp test", "START = stop");
    setSpeed(0);
    float r = 1000;
    for(uint32_t t0 = millis(); millis() - t0 < 6000 && !stopRequested && !(readRpm(&r) && fabsf(r) < 20);) uiPump();
    writeRamp(ACCEL_RAMP, DECEL_RAMP);
    const float expectUp = (float)ACCEL_RAMP * TEST_RPM / 1000, expectDown = (float)DECEL_RAMP * TEST_RPM / 1000;
    Serial.printf("# ---- ramp: P04-14 = %u, P04-15 = %u ms/1000 rpm: 0 -> %d rpm should take %.0f ms, back %.0f ms ----\n",
                  ACCEL_RAMP, DECEL_RAMP, TEST_RPM, expectUp, expectDown);
    setSpeed(TEST_RPM);
    uint32_t t0 = millis();
    float peak = 0;
    result.rampRiseMs = 0;
    while(millis() - t0 < expectUp + 2000 && !stopRequested) {
        uiPump();
        if(!readRpm(&r)) continue;
        peak = max(peak, r);
        if(result.rampRiseMs == 0 && r >= 0.9f * TEST_RPM) result.rampRiseMs = millis() - t0;
        if(overspeed(r, TEST_RPM)) break;
    }
    result.rampOs = max(0.0f, peak - TEST_RPM);
    setSpeed(0);
    t0 = millis();
    while(millis() - t0 < expectDown + 3000 && !stopRequested) {
        uiPump();
        if(readRpm(&r) && fabsf(r) < 20) break;
    }
    result.rampStopMs = millis() - t0;
    result.accelRamp = ACCEL_RAMP;
    result.decelRamp = DECEL_RAMP;
    Serial.printf("# ramp: 90 %% of %d rpm after %.0f ms (ramp alone: %.0f), overshoot %.0f rpm, standstill after %.0f ms\n",
                  TEST_RPM, result.rampRiseMs, 0.9f * expectUp, result.rampOs, result.rampStopMs);
    if(stopRequested) return;
    result.complete = 1;
}

void printResult() {
    if(!loadResult()) { Serial.println("# no tuning result saved yet"); return; }
    Serial.printf("\n# ===== JMC TUNE RESULT (speed mode, %d rpm unloaded) =====\n", result.rpm);
    Serial.printf("# rpm spread (sd)   %6.1f -> %6.1f rpm\n", result.baseRpmSd, result.bestRpmSd);
    Serial.printf("# torque spread     %6.2f -> %6.2f %%\n", result.baseTqSd, result.bestTqSd);
    Serial.printf("# step overshoot    %6.0f -> %6.0f rpm\n", result.baseOs, result.bestOs);
    Serial.printf("# step rise time    %6.0f -> %6.0f ms\n", result.baseRise, result.bestRise);
    Serial.printf("# ramp %u / %u ms per 1000 rpm: 90 %% after %.0f ms, overshoot %.0f rpm, stopped after %.0f ms\n",
                  result.accelRamp, result.decelRamp, result.rampRiseMs, result.rampOs, result.rampStopMs);
    if(result.qstopMs) Serial.printf("# quick stop: P01-22 = %u ms -> %.0f ms per 1000 rpm\n", result.qstopMs, result.qstopPer1000);
    Serial.printf("# writes without an answer: %lu (normal on the JMC)\n", (unsigned long)result.silentWrites);
    Serial.println("# For drive_jmc.cpp (register, value); [restart] = stored, takes effect after a drive restart:");
    Serial.printf("    {0x%04X, 1},   // P01-01 control mode: speed  [restart]\n", R::P01_01);
    Serial.printf("    {0x%04X, 0},   // P01-02 manual gains  [restart]\n", R::P01_02);
    Serial.printf("    {0x%04X, 1},   // P04-00 speed command from P04-02  [restart]\n", R::P04_00);
    for(int i = 0; i < NT; i++)
        Serial.printf("    {0x%04X, %u},   // %s, %s (baseline %u)\n", TUNED[i].addr, result.best[i], TUNED[i].name,
                      TUNED[i].unit, result.base[i]);
    Serial.printf("    {0x%04X, %u},   // P04-14 accel, ms per 1000 rpm (tested)\n", R::P04_14, result.accelRamp);
    Serial.printf("    {0x%04X, %u},   // P04-15 decel, ms per 1000 rpm (tested)\n", R::P04_15, result.decelRamp);
    Serial.printf("    {0x%04X, 0x%04X},   // P01-20 stop methods: digit 3 = 2, quick stop on P01-22  [restart]\n",
                  R::P01_20, P01_20_SETUP);
    if(result.qstopMs)
        Serial.printf("    {0x%04X, %u},   // P01-22 quick stop decel, ms: measured %.0f ms per 1000 rpm (main app: QUICKSTOP_MS)\n",
                      R::P01_22, result.qstopMs, result.qstopPer1000);
    else
        Serial.printf("    // P01-22 quick stop: not calibrated (see the log)\n");
    Serial.printf("    // + P05-10 / P05-11 torque limit (the controller's torque setting), P04-02 = speed, rpm\n");
    Serial.println("# ===== END =====");
}

// 'R': the restart settings back to the baseline, stored; then a drive restart. The gains were
// only ever written to RAM: the restart brings the stored ones back by itself.
void restoreBaseline() {
    Serial.println("\n# ==== RESTORE: baseline values back on the drive ====");
    write06(R::CONTROL, CW_CONNECT);
    saveOn();
    write06(R::P01_01, BASE_P01_01);
    write06(R::P01_02, BASE_P01_02);
    write06(R::P04_00, BASE_P04_00);
    writeRamp(BASE_P04_14, BASE_P04_15);   // never below MIN_RAMP, also when the baseline is 0
    write06(R::P01_20, BASE_P01_20);
    write06(R::P01_22, BASE_P01_22);
    const bool saved = saveOn();
    saveOff();
    if(busBaud != 9600 || BASE_P00_24 != 0x0303) writeBaud(BASE_P00_24, 9600);   // last: it may switch at once
    setSetupDone(false);
    Serial.printf("# done, Save %s. Restart the drive: drive off, wait 15-20 s, on.\n", saved ? "ok" : "not acknowledged");
    if(BASE_P04_14 < MIN_RAMP || BASE_P04_15 < MIN_RAMP)
        Serial.printf("# note: P04-14/15 set to %u, not the baseline's %u/%u (no ramp faster than %u ms/1000 rpm)\n",
                      MIN_RAMP, BASE_P04_14, BASE_P04_15, MIN_RAMP);
    show("Baseline restored", "Drive off, wait 20 s, on");
}

// 'b': the best values found onto the drive, RAM only: try them with 'j', gone at a drive restart
void applyBest() {
    if(!loadResult()) { Serial.println("# no tuning result saved yet"); return; }
    for(int i = 0; i < NT; i++) applied[i] = 0xFFFF;
    apply(result.best);
    writeRamp(result.accelRamp, result.decelRamp);
    Serial.println("# best values written (RAM only: a drive restart brings back the stored ones)");
}

// 'j': run at TEST_RPM for 10 s with whatever the drive has now, print the spread every second
void jog() {
    if(!motorStart(TEST_RPM, ACCEL_RAMP, DECEL_RAMP)) return;
    show("Jog", "START = stop");
    for(int s = 0; s < 12 && !stopRequested; s++) {
        Eval e;
        Stats rpm, tq;
        if(!sample(1000, TEST_RPM, &rpm, &tq, e)) break;
        Serial.printf("jog  rpm %6.1f  sd %5.1f  p2p %5.0f  | torque %6.1f %% sd %5.2f\n", rpm.mean, rpm.sd(),
                      rpm.hi - rpm.lo, tq.mean, tq.sd());
        char line[64];
        snprintf(line, sizeof(line), "rpm %.0f +/- %.1f\ntorque %.0f +/- %.1f %%", rpm.mean, rpm.sd(), tq.mean, tq.sd());
        lv_label_set_text(lineLbl, line);
    }
}

// 'N': only the baud back to the baseline (for the grinder firmware, which talks at 9600)
void normalBaud() {
    Serial.println("\n# ==== BAUD back to the baseline (P00-24) ====");
    write06(R::CONTROL, CW_CONNECT);
    writeBaud(BASE_P00_24, 9600);
    Serial.println("# Restart the drive (drive off, wait 15-20 s, on), then upload the normal controller firmware.");
    show("Baud back to normal", "Drive off, wait 20 s, on,\nthen normal firmware");
}

void help() {
    Serial.println();
    Serial.printf("# JMC tuner - speed mode, %d rpm, torque limit %d %% (settings at the top of test_fw/jmc_tune/main.cpp)\n",
                  TEST_RPM, TORQUE_PCT);
    Serial.println("#   s  start (first time: stores the setup and asks for a drive restart; then tunes, ~5 min)");
    Serial.println("#   p  print the saved result, ready for drive_jmc.cpp");
    Serial.println("#   j  jog: 12 s at the test speed with the drive's current values, spread every second");
    Serial.println("#   b  write the best values found onto the drive (RAM only)");
    Serial.println("#   N  RS485 back to the baseline rate (9600) for the normal controller firmware (then restart the drive)");
    Serial.println("#   R  restore the baseline on the drive, rate included (then restart the drive)");
    Serial.println("#   E  erase the saved result and setup note");
    Serial.println("#   x  stop the motor at once (or press START)   h  this help");
    Serial.printf("# Ramps never faster than %u ms per 1000 rpm. Tuning writes are RAM only.\n", MIN_RAMP);
    Serial.println("# The motor turns: no beans in the hopper, hands away from the burrs.");
    if(!BASELINE_FILLED_IN) Serial.println("!! BASELINE not filled in yet: nothing will be sent to the drive");
}

void run(char c) {
    stopRequested = false;
    running = true;
    silentWrites = 0;
    missed = 0;
    driveLost = false;
    bool ready = checkReady();
    if(ready && c != 'R' && c != 'N' && !(c == 's' && needsSetup())) saveOff();   // everything after this: RAM only
    if(ready) {
        switch(c) {
            case 's':
                if(needsSetup()) writeSetup();
                else {
                    tune();
                    result.silentWrites = silentWrites;
                    // only a complete run replaces the saved result (a stopped one is in the log)
                    if(result.complete) { saveResult(); printResult(); }
                }
                break;
            case 'j': jog(); break;
            case 'b': applyBest(); break;
            case 'R': restoreBaseline(); break;
            case 'N': normalBaud(); break;
            default: break;
        }
    }
    if(motorOn) motorStop();
    running = false;
    if(!ready) return;
    if(driveLost) show("Drive not answering", "Switched off? Drive on,\nthen press START");
    else if(stopRequested) show("Stopped", "START = start again");
    else if(c == 's' && result.complete) show("Done - result saved", "'p' prints it");
    else if(c == 'j' || c == 'b') show("Ready", "START = tune");
}

}  // namespace

void setup() {
    Serial.begin(115200);
    pinMode(PIN_BTN, INPUT);   // external pull-up
    pinMode(PIN_BTN_LED, OUTPUT);
    digitalWrite(PIN_BTN_LED, HIGH);
    uiInit();
    prefs.begin("jmctune", false);
    busBegin(prefs.getULong("baud", 9600));
    show(needsSetup() ? "Ready (setup first)" : "Ready", "Press START\nor type 's'");
    delay(500);
    help();
    if(loadResult()) Serial.println("# a result from an earlier run is saved: 'p' prints it");
}

// The START button: the motor only turns after a second press (the screen says what to check)
uint32_t confirmUntil = 0;
void startButton() {
    if(!BASELINE_FILLED_IN || needsSetup()) { run('s'); return; }   // nothing turns: no question
    if(confirmUntil && millis() < confirmUntil) {
        confirmUntil = 0;
        run('s');
        return;
    }
    confirmUntil = millis() + 10000;
    show("The motor will turn", "Hopper empty, hands away?\nPress START again to begin");
}

void loop() {
    static uint32_t lastPrompt = 0;
    uiPump();
    if(confirmUntil && millis() > confirmUntil) {   // not confirmed in time
        confirmUntil = 0;
        show("Ready", "Press START");
    }
    if(millis() - lastPrompt > 15000) {
        lastPrompt = millis();
        Serial.println("# press START or type 's' to tune  ('h' = help, 'p' = result)");
    }
    if(!pendingCmd) return;
    const char c = pendingCmd;
    pendingCmd = 0;
    switch(c) {
        case 'S': startButton(); lastPrompt = millis(); break;
        case 's': case 'j': case 'b': case 'R': case 'N': run(c); lastPrompt = millis(); break;
        case 'p': printResult(); break;
        case 'E': prefs.clear(); result = {}; Serial.println("# saved result and setup note erased"); break;
        case 'h': help(); break;
        default: Serial.printf("# unknown command '%c' ('h' = help)\n", c); break;
    }
}
