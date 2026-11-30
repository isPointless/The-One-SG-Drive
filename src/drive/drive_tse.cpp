// TSE servo drive (TSE-B-D-100-KFM, 1 kW, SG64) - speed mode over Modbus RTU, as the drive ships.
//
// Sources: TSD/TSE manual (2024-12-16) sect. 6, 7.2.4, 8.4; the original controller's capture; the
// KFM bench sessions of a previous developer (an 18 g shot at 800 / 300 rpm, Oct 2026).
//   - Settings this control needs (PARAMS below) are read and printed at every connect; a wrong one
//     is stored with the needed value (EEPROM, once; WRITE_SETTINGS) and read back. Advanced > Drive
//     reset writes the original values (DEFAULTS) back.
//     Measured on one KFM: PA4 = 1, PA22 = 1, PA23 = 5000, DI1..4 = 1/2/3/4, P3-15..19 = 0/2/0/0/0.
//   - Writes: a PA parameter at its own address goes to EEPROM; at PA + 0x80 it is RAM only (lost at
//     power-off), "to improve the life of EEPROM" (8.4.6). Only the PA group has RAM addresses.
//   - Enable: PA53 "servo forced enable" (1 = software enable), via its RAM address. Speed: PA25
//     (internal speed 2), via its RAM address. Normal operation writes nothing to EEPROM, and after
//     a power-off both are 0 again: the drive always powers up unarmed.
//   - P3-16 = 2 forces SP1 on: internal speed 2 (PA25) is selected. PA24 (internal speed 1, factory
//     -1000) is never selected and never written.
//   - Armed at power-up: SON forced on (P3-15 bit 0, the original controller's enable), SP1 not
//     forced (PA24 selected) or PA53 stored as 1. The connect checks that first and writes the safe
//     value to EEPROM, only for what is wrong ("unarmed check"): from then on the drive powers up off.
//   - Speed: rpm, signed; normal grinding is negative (as the original controller).
// Nothing but those stop values is written before the factory setup has read back correctly.
// "Strict": the first request without a valid answer counts as a lost link (stop, start over).
#include "drive.h"
#include "../main.h"
#include "../display.h"

namespace {

// ---------------------------------------------------------------- register map ----
// Register = PA number (EEPROM); RAM + PA = the same parameter in RAM only, write only (8.4.6).
// Reads always use the PA number. P3-n = 0x0100 + n (no RAM address). 16 bit.
constexpr uint16_t RAM = 0x0080;
namespace R {
constexpr uint16_t MODEL         = 1;        // PA1 model, PA2 software version (2 words); KFM: 6, 0x1F5C
constexpr uint16_t MODE          = 4;        // PA4  1 = speed mode                                  [checked]
constexpr uint16_t SPEED_SOURCE  = 22;       // PA22 1 = internal speeds; PA23 limit, PA24, PA25 follow (4 words)
constexpr uint16_t SPEED_LIMIT   = 23;       // PA23 maximum speed limit, rpm
constexpr uint16_t SPEED_1       = 24;       // PA24 internal speed 1, rpm (not used: not selected)
constexpr uint16_t SPEED         = 25;       // PA25 internal speed 2, rpm (signed): the run speed, via RAM
constexpr uint16_t TORQUE_CCW    = 34;       // PA34 0..300 %, via RAM
constexpr uint16_t TORQUE_CW     = 35;       // PA35 -300..0 %, via RAM
constexpr uint16_t ACCEL         = 40;       // PA40 acceleration time constant, ms
constexpr uint16_t DECEL         = 41;       // PA41 deceleration time constant, ms
constexpr uint16_t ENABLE        = 53;       // PA53 servo forced enable: 0 = SON input, 1 = on. Via RAM
constexpr uint16_t INPUT_LEVEL   = 55;       // PA55 input terminal active level (probably; manual table garbled)
constexpr uint16_t ENCODER       = 62;       // PA62 encoder type (4 / 5)
constexpr uint16_t COMM          = 71;       // PA71 slave id, PA72 baud / 100, PA73 framing (3 words)
constexpr uint16_t COMM_ERROR    = 74;       // PA74 communication error handling (not set: untested)
constexpr uint16_t DI_FUNCTIONS  = 0x0100;   // P3-0..P3-3: DI1..DI4 function (1 = SON, ...)
constexpr uint16_t SON           = 0x010F;   // P3-15: forced inputs, bit 0 = SON: must be 0. P3-16..19 follow
constexpr uint16_t SELECT        = 0x0110;   // P3-16: forced inputs, 2 = SP1 on = PA25 selected: must be 2
constexpr uint16_t FORCED_3      = 0x0111;   // P3-17..19: more forced inputs (zero clamp, torque limit, ...)
constexpr uint16_t DI_MODE       = 0x011E;   // P3-30 input mode (0 = DI1..4), P3-31 virtual inputs (2 words)
constexpr uint16_t DI_STATUS     = 0x100F;   // input terminal state: 0 = no wired input active
constexpr uint16_t MONITOR       = 0x1000;   // 0x1000 rpm .. 0x1007 motor torque .. 0x1009 control mode
constexpr uint16_t ALARM         = 0x1013;   // 0 = no alarm
}
constexpr uint16_t MONITOR_COUNT = 10;
constexpr int16_t SELECT_PA25 = 2;
// Write the needed value of a wrong setting to the drive (EEPROM) instead of refusing the drive.
// Advanced > Drive reset puts the original values (DEFAULTS) back.
constexpr bool WRITE_SETTINGS = true;
constexpr int16_t MAX_RPM = 2500;
constexpr int16_t OVERSPEED_RPM = MAX_RPM + 150;   // measured above this: stop
constexpr int16_t STILL_RPM = 5;                   // "not turning" (before enabling, when reversing)
constexpr uint32_t BAUD = 9600;
constexpr uint16_t RUN_POLL_MAX_GAP_MS = 150;      // keep watching alarms while settings change

// ---------------------------------------------------------------- drive reset ----
// Advanced > Drive reset: every setting this firmware can store (unarmed check, PARAMS with
// WRITE_SETTINGS), back to its grinder-factory value as measured on a KFM drive in the grinder
// (Oct 2026). All at the PA / P3 address = EEPROM. RAM values (speed, enable, torque limits) are
// gone at power-off anyway.
constexpr DriveDefault DEFAULTS[] = {
    {R::ENABLE,       1, {0},    true, "PA53 forced enable"},
    {R::MODE,         1, {1},    true, "PA4 control mode"},
    {R::SPEED_SOURCE, 1, {1},    true, "PA22 speed source"},
    {R::SPEED_LIMIT,  1, {5000}, true, "PA23 max speed"},
    {R::SON,          1, {0},    true, "P3-15 forced inputs 1"},
    {R::SELECT,       1, {2},    true, "P3-16 forced inputs 2"},
    {R::FORCED_3,     1, {0},    true, "P3-17 forced inputs 3"},
    {R::FORCED_3 + 1, 1, {0},    true, "P3-18 forced inputs 4"},
    {R::FORCED_3 + 2, 1, {0},    true, "P3-19 forced inputs 5"},
    {R::DI_MODE,      1, {0},    true, "P3-30 input mode"},
    {R::DI_MODE + 1,  1, {0},    true, "P3-31 virtual inputs"},
};

// ---------------------------------------------------------------- setup ----
enum SetupStep : uint8_t {
    ID_COMM, ID_ENCODER,                     // fingerprint (read only)
    READ_SON, READ_ENABLE,                   // unarmed check: as the drive powered up
    STOP_SPEED,                              // PA25 (RAM) = 0, always
    DISARM_ENABLE, DISARM_SON, DISARM_SELECT,   // only what is armed: safe value to EEPROM
    VERIFY_SON, VERIFY_ENABLE,               // read back
    S_PARAMS,                                // S_PARAMS + 2i: read and print setting i, + 1: write it (WRITE_SETTINGS)
};

// ---------------------------------------------------------------- settings ----
// Read and printed at every connect. REQUIRED: refused if different (or written, WRITE_SETTINGS).
// WIRING: refused if different, nothing to write. INFO: printed only.
enum class Need : uint8_t { INFO, EQUAL, AT_LEAST, WIRING };
struct Param { uint16_t reg; const char* name; Need need; int16_t value; bool restart; };
constexpr Param PARAMS[] = {
    {R::MODE,             "PA4  control mode (1 = speed)",           Need::EQUAL,    1, true},
    {R::SPEED_SOURCE,     "PA22 speed source (1 = internal)",        Need::EQUAL,    1, false},
    {R::SPEED_LIMIT,      "PA23 max speed, rpm",                     Need::AT_LEAST, MAX_RPM, false},
    {R::SPEED_1,          "PA24 internal speed 1, rpm (not used)",   Need::INFO,     0, false},
    {R::SPEED,            "PA25 internal speed 2, rpm (run speed)",  Need::INFO,     0, false},
    {R::TORQUE_CCW,       "PA34 torque limit CCW, %",                Need::INFO,     0, false},
    {R::TORQUE_CW,        "PA35 torque limit CW, %",                 Need::INFO,     0, false},
    {R::ACCEL,            "PA40 acceleration, ms",                   Need::INFO,     0, false},
    {R::DECEL,            "PA41 deceleration, ms",                   Need::INFO,     0, false},
    {R::INPUT_LEVEL,      "PA55 input active level (?)",             Need::INFO,     0, false},
    {R::COMM_ERROR,       "PA74 comm error handling",                Need::INFO,     0, false},
    {R::DI_FUNCTIONS,     "P3-0 DI1 function",                       Need::INFO,     0, false},
    {R::DI_FUNCTIONS + 1, "P3-1 DI2 function",                       Need::INFO,     0, false},
    {R::DI_FUNCTIONS + 2, "P3-2 DI3 function",                       Need::INFO,     0, false},
    {R::DI_FUNCTIONS + 3, "P3-3 DI4 function",                       Need::INFO,     0, false},
    {R::FORCED_3,         "P3-17 forced inputs 3",                   Need::EQUAL,    0, false},
    {R::FORCED_3 + 1,     "P3-18 forced inputs 4",                   Need::EQUAL,    0, false},
    {R::FORCED_3 + 2,     "P3-19 forced inputs 5",                   Need::EQUAL,    0, false},
    {R::DI_MODE,          "P3-30 input mode (0 = DI1..4)",           Need::EQUAL,    0, false},
    {R::DI_MODE + 1,      "P3-31 virtual inputs",                    Need::EQUAL,    0, false},
    {R::DI_STATUS,        "input terminals active (0x100F)",         Need::WIRING,   0, false},
};
constexpr uint8_t PARAM_COUNT = sizeof(PARAMS) / sizeof(PARAMS[0]);
constexpr uint8_t S_COUNT = S_PARAMS + 2 * PARAM_COUNT;

bool paramOk(const Param& p, int16_t v) {
    switch(p.need) {
        case Need::EQUAL:
        case Need::WIRING: return v == p.value;
        case Need::AT_LEAST: return v >= p.value;
        default: return true;
    }
}

// ---------------------------------------------------------------- state ----
bool identified = false;   // it is our drive: stop writes are allowed when the link is lost
bool monitorValid = false;
bool alarmValid = false;
bool reversing = false;
uint8_t pollStep = 0;
uint8_t zeroEnableSeen = 0;   // enabled at 0 rpm: the polls that confirmed it (ALL_POLLS = all)
uint16_t driveAlarm = 0;
uint16_t speedLimit = 0;      // PA23 as read at connect (read-back reference)
bool settingsWrong = false;   // a needed setting is different (refused at the end of the list)
bool restartNeeded = false;   // a [restart] setting was written
uint32_t settingsWritten = 0; // bit i: PARAMS[i] written at this connect (written once, then read back)
// What the drive has (as acknowledged / read; -1 = unknown)
int16_t cachedSpeed = 0;
int16_t cachedEnable = 0;     // PA53
int16_t cachedSon = 0;        // P3-15
int16_t cachedSelect = SELECT_PA25;   // P3-16
int16_t cachedCcw = -1;
int16_t cachedCw = 1;

void reset() {
    identified = false;
    monitorValid = false;
    alarmValid = false;
    reversing = false;
    pollStep = 0;
    zeroEnableSeen = 0;
    driveAlarm = 0;
    speedLimit = 0;
    settingsWrong = false;
    restartNeeded = false;
    settingsWritten = 0;
    cachedSpeed = 0;
    cachedEnable = 0;
    cachedSon = 0;
    cachedSelect = SELECT_PA25;
    cachedCcw = -1;
    cachedCw = 1;
}

bool allZero(uint8_t from, uint8_t count) {
    for(uint8_t i = from; i < from + count; i++) if(lastRead[i] != 0) return false;
    return true;
}

void updateStatus() {
    const SYSTEM_STATUS previous = currentStatus;
    if(driveAlarm != 0) currentStatus = MOTOR_FAULT;
    else if(!monitorValid || !alarmValid) currentStatus = MOTOR_NOT_READY;
    else {
        currentStatus = cachedEnable == 1 ? MOTOR_ENABLED : MOTOR_READY;
        if(error == 1 || error == 2 || error == 9 || error == 10) error = 0;
    }
    if(currentStatus != previous) disp_updateRequired = true;
}

// ---------------------------------------------------------------- lifecycle ----
Request probe(uint8_t) { return rd(R::MODEL, 2); }

Ident identify(const Request&) {
    const bool familyModel = lastRead[0] >= 40 && lastRead[0] <= 80 && lastRead[1] != 0 && lastRead[1] != 0xFFFF;
    const bool kfmModel = lastRead[0] == 6 && lastRead[1] == 0x1F5C;   // observed on the KFM drive
    return familyModel || kfmModel ? Ident::FOUND : Ident::WRONG_TYPE;
}

Request setupRequest(uint8_t step) {
    if(step >= S_PARAMS) {
        const uint8_t i = (step - S_PARAMS) / 2;
        const Param& p = PARAMS[i];
        if((step - S_PARAMS) % 2 == 0) return rd(p.reg);
        return WRITE_SETTINGS ? wr(p.reg, p.value) : NO_REQUEST;   // only reached for a wrong setting
    }
    switch(step) {
        case ID_COMM:         return rd(R::COMM, 3);
        case ID_ENCODER:      return rd(R::ENCODER);
        case READ_SON:        return rd(R::SON, 2);
        case READ_ENABLE:     return rd(R::ENABLE);
        case STOP_SPEED:      return wr(RAM + R::SPEED, 0);
        case DISARM_ENABLE:   return cachedEnable != 0 ? wr(R::ENABLE, 0) : NO_REQUEST;   // EEPROM (and RAM)
        case DISARM_SON:      return cachedSon != 0 ? wr(R::SON, 0) : NO_REQUEST;
        case DISARM_SELECT:   return cachedSelect != SELECT_PA25 ? wr(R::SELECT, SELECT_PA25) : NO_REQUEST;
        case VERIFY_SON:      return rd(R::SON, 5);
        case VERIFY_ENABLE:   return rd(R::ENABLE);
        default:              return NO_REQUEST;
    }
}

// After setting i: the next one, or at the end the verdict
Step paramDone(uint8_t i) {
    if(i + 1 < PARAM_COUNT) return Step::go(S_PARAMS + 2 * (i + 1));
    if(settingsWrong) {
        Serial.println("TSE: settings above marked NEEDS / WIRING: not controlled");
        return Step::fail(10);   // "Drive setup check failed"
    }
    return Step::done();
}

Step paramReply(uint8_t step, Reply r) {
    const uint8_t i = (step - S_PARAMS) / 2;
    const Param& p = PARAMS[i];
    if((step - S_PARAMS) % 2 == 1) {   // written (WRITE_SETTINGS): read it back
        if(r != Reply::OK) return Step::fail(10);
        Serial.printf("TSE   %s: %d written (stored)\n", p.name, p.value);
        settingsWritten |= 1UL << i;
        if(p.restart) restartNeeded = true;
        return Step::go(step - 1);
    }
    const int16_t v = (int16_t)lastRead[0];
    if(i == 0 && !(settingsWritten & 1)) Serial.println("TSE settings:");
    if(p.reg == R::SPEED_LIMIT) speedLimit = lastRead[0];
    const bool ok = paramOk(p, v);
    if(p.need == Need::INFO) Serial.printf("TSE   %-40s %6d\n", p.name, v);
    else if(ok) Serial.printf("TSE   %-40s %6d  ok\n", p.name, v);
    else if(p.need == Need::WIRING) Serial.printf("TSE   %-40s %6d  WIRING: must be %d\n", p.name, v, p.value);
    else Serial.printf("TSE   %-40s %6d  NEEDS %s%d\n", p.name, v, p.need == Need::AT_LEAST ? ">= " : "", p.value);
    if(ok) return paramDone(i);
    const bool fixable = p.need != Need::WIRING && WRITE_SETTINGS && !(settingsWritten & (1UL << i));
    if(fixable) return Step::next();   // write it
    settingsWrong = true;
    return paramDone(i);
}

Step setupReply(uint8_t step, const Request&, Reply r) {
    if(r != Reply::OK) return Step::fail(LINK_LOST);
    if(step >= S_PARAMS) return paramReply(step, r);
    switch(step) {
        case ID_COMM:
            if(lastRead[0] != SLAVE_ID || lastRead[1] != BAUD / 100 || lastRead[2] != 0) return Step::fail(9);
            break;
        case ID_ENCODER:
            if(lastRead[0] != 4 && lastRead[0] != 5) return Step::fail(9);
            identified = true;
            break;
        case READ_SON:
            cachedSon = (int16_t)lastRead[0];
            cachedSelect = (int16_t)lastRead[1];
            break;
        case READ_ENABLE: {
            cachedEnable = (int16_t)lastRead[0];
            const bool armed = cachedEnable != 0 || cachedSon != 0 || cachedSelect != SELECT_PA25;
            Serial.printf("TSE unarmed check: PA53 enable %d, P3-15 forced SON %d, P3-16 forced SP1 %d (need 0/0/2): %s\n",
                          cachedEnable, cachedSon, cachedSelect, armed ? "ARMED, storing the safe values" : "ok");
            break;
        }
        case STOP_SPEED: cachedSpeed = 0; break;
        case DISARM_ENABLE: cachedEnable = 0; break;
        case DISARM_SON: cachedSon = 0; break;
        case DISARM_SELECT: cachedSelect = SELECT_PA25; break;
        case VERIFY_SON:
            if(lastRead[0] != 0 || lastRead[1] != SELECT_PA25) {
                Serial.println("TSE: P3-15 / P3-16 did not read back as written");
                return Step::fail(10);
            }
            break;
        case VERIFY_ENABLE:
            if(lastRead[0] != 0) {
                Serial.println("TSE: PA53 did not read back as written");
                return Step::fail(10);
            }
            break;
        default: break;
    }
    return Step::next();
}

void connected() {
    if(restartNeeded) error = 8;   // a written setting needs a drive restart ("First use, reboot drive")
}

// Only run with valid telemetry and no alarm
bool mayRun() { return monitorValid && alarmValid && driveAlarm == 0; }

bool still() { return abs(motor_currentRPM) <= STILL_RPM; }

// The polls (see nextPoll) that make up one full read-back
enum PollBit : uint8_t {
    P_MONITOR = 1, P_ALARM = 2, P_SOURCE = 4, P_SON = 8, P_ENABLE = 16, P_DI_STATUS = 32, P_DI_MODE = 64
};
constexpr uint8_t ALL_POLLS = 127;

// Run: enable at 0 rpm, a full read-back of that, then the speed. Stop: speed 0, enable off. A
// reversal goes through standstill with the enable off. All of it in RAM.
Request nextWrite(int16_t rpm) {
    const int16_t target = constrain(rpm, -MAX_RPM, MAX_RPM);
    if((cachedSpeed < 0 && target > 0) || (cachedSpeed > 0 && target < 0)) reversing = true;
    if(target == 0 || reversing) {
        if(cachedSpeed != 0) return wr(RAM + R::SPEED, 0);
        if(cachedEnable != 0) return wr(RAM + R::ENABLE, 0);
        if(target == 0 || !still()) return NO_REQUEST;   // reversing: wait for standstill
        reversing = false;
    }
    const int16_t ccw = constrain(drive_torque_limit(1), 0, 300);
    const int16_t cw = constrain(drive_torque_limit(-1), -300, 0);
    if(cachedCcw != ccw) return wr(RAM + R::TORQUE_CCW, ccw);
    if(cachedCw != cw) return wr(RAM + R::TORQUE_CW, cw);
    if(cachedEnable != 1) return still() ? wr(RAM + R::ENABLE, 1) : NO_REQUEST;
    if(cachedSpeed == 0 && zeroEnableSeen != ALL_POLLS) return NO_REQUEST;   // read-back first (polls run)
    if(cachedSpeed != target) return wr(RAM + R::SPEED, target);
    return NO_REQUEST;
}

void written(const Request& q, Reply r) {
    if(r != Reply::OK) {   // strict: the engine drops the link. The drive may have it anyway: unknown.
        if(q.reg == RAM + R::ENABLE) cachedEnable = -1;
        if(q.reg == RAM + R::SPEED) cachedSpeed = -1;
        return;
    }
    switch(q.reg) {
        case RAM + R::SPEED: cachedSpeed = q.v1; break;
        case RAM + R::ENABLE: cachedEnable = q.v1; zeroEnableSeen = 0; break;
        case RAM + R::TORQUE_CCW: cachedCcw = q.v1; break;
        case RAM + R::TORQUE_CW: cachedCw = q.v1; break;
        default: break;
    }
    updateStatus();
}

// Telemetry every other poll; alarm and the full state read-back in between
Request nextPoll() {
    static const Request POLLS[] = {
        rd(R::MONITOR, MONITOR_COUNT), rd(R::ALARM),
        rd(R::MONITOR, MONITOR_COUNT), rd(R::SPEED_SOURCE, 4),
        rd(R::MONITOR, MONITOR_COUNT), rd(R::ENABLE),
        rd(R::MONITOR, MONITOR_COUNT), rd(R::SON, 5),
        rd(R::MONITOR, MONITOR_COUNT), rd(R::DI_STATUS),
        rd(R::MONITOR, MONITOR_COUNT), rd(R::DI_MODE, 2),
    };
    const Request q = POLLS[pollStep];
    pollStep = (pollStep + 1) % (sizeof(POLLS) / sizeof(POLLS[0]));
    return q;
}

uint8_t polled(const Request& q, Reply r) {
    if(r != Reply::OK) return 0;   // strict: the engine drops the link
    uint8_t seen = 0;
    switch(q.reg) {
        case R::ALARM: {
            const uint16_t previousAlarm = driveAlarm;
            driveAlarm = lastRead[0];
            alarmValid = true;
            if(driveAlarm != 0 && driveAlarm != previousAlarm) {   // report a new alarm once
                errorCode = driveAlarm;
                abort_run(3);
            }   // while any alarm is active the motor is held at 0 rpm (mayRun)
            if(driveAlarm == 0) seen = P_ALARM;
            break;
        }
        case R::MONITOR: {
            const int16_t raw = (int16_t)lastRead[0];
            motor_currentRPM = drive_to_user(raw);
            const int16_t torque = (int16_t)lastRead[7];
            motor_currentTorque = torque < 0 ? -torque : torque;   // load magnitude in either direction
            monitorValid = true;
            if(lastRead[9] != 1) return 10;                         // not in speed mode
            if(abs(raw) > OVERSPEED_RPM) return 10;                 // faster than ever commanded
            if(cachedEnable == 1 && !reversing &&                   // turning the wrong way
               ((cachedSpeed < 0 && raw > STILL_RPM) || (cachedSpeed > 0 && raw < -STILL_RPM))) return 10;
            if(still()) seen = P_MONITOR;
            newData = true;
            disp_updateRequired = true;
            break;
        }
        case R::SPEED_SOURCE:   // PA22..25: the speed lost (drive restarted) or not what was written
            if(lastRead[0] != 1 || lastRead[1] != speedLimit || (int16_t)lastRead[3] != cachedSpeed) return 10;
            seen = P_SOURCE;
            break;
        case R::ENABLE:
            if((int16_t)lastRead[0] != cachedEnable) {
                cachedEnable = (int16_t)lastRead[0];   // what the stop (lost) has to undo
                return 10;
            }
            seen = P_ENABLE;
            break;
        case R::SON:   // never written while running: must still be as the connect left it
            if(lastRead[0] != 0 || lastRead[1] != SELECT_PA25 || !allZero(2, 3)) {
                cachedSon = (int16_t)lastRead[0];
                cachedSelect = (int16_t)lastRead[1];
                return 10;
            }
            seen = P_SON;
            break;
        case R::DI_STATUS:
            if(lastRead[0] != 0) return 10;
            seen = P_DI_STATUS;
            break;
        case R::DI_MODE:
            if(!allZero(0, 2)) return 10;
            seen = P_DI_MODE;
            break;
        default: break;
    }
    if(cachedEnable == 1 && cachedSpeed == 0) zeroEnableSeen |= seen;
    updateStatus();
    return 0;
}

// ---------------------------------------------------------------- blocking ----
// Stop: zero speed, enable off (RAM, always). SON / SP1 only if they are known to be wrong (EEPROM).
// All are tried even if one fails.
bool stopWrites() {
    const bool speedStopped = writeConfirm(RAM + R::SPEED, 0);
    const bool disabled = writeConfirm(RAM + R::ENABLE, 0);
    const bool sonOff = cachedSon == 0 || writeConfirm(R::SON, 0);
    const bool selected = cachedSelect == SELECT_PA25 || writeConfirm(R::SELECT, SELECT_PA25);
    if(speedStopped) cachedSpeed = 0;
    if(disabled) cachedEnable = 0;
    if(sonOff) cachedSon = 0;
    if(selected) cachedSelect = SELECT_PA25;
    return speedStopped && disabled && sonOff && selected;
}

bool off() {
    if(!identified) return false;
    if(!stopWrites()) return false;   // the engine drops the link
    if(driveAlarm == 0) currentStatus = (monitorValid && alarmValid) ? MOTOR_READY : MOTOR_NOT_READY;
    return true;
}

void sleep() { off(); }

// Link lost: best effort, the drive may already be gone
void lost() {
    if(identified) stopWrites();
}
}

const DriveBackend DRIVE_BACKEND_TSE = {
    "TSE",
    // baud, framing, reply timeout, min gap after reply, idle poll, run poll (ms; 0 = continuous)
    {BAUD, SERIAL_8N2, 300, 10, 250, 0},
    MAX_RPM,
    1,      // torque limit in %
    100,    // live torque in % of rated torque (0x1007 "motor torque"; scaling not verified on the KFM)
    false,  // ramp: set PA40/41 on the drive itself
    false,
    -1,     // as the original controller: forward grinding is a negative speed
    120,    // GbW start: SG64, 64 mm burrs: ~0.12 g/rev (guess, learned from the first shots)
    2000,   //            smaller burrs grind slower: shorter slow part
    // lifecycle
    true,   // strict
    RUN_POLL_MAX_GAP_MS,
    reset,
    probe, identify,
    S_COUNT, setupRequest, setupReply, connected,
    mayRun, nullptr, nextWrite, written, nextPoll, polled,
    off, sleep, DEFAULTS, sizeof(DEFAULTS) / sizeof(DEFAULTS[0]), lost,
};
