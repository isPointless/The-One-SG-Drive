// TSE / TSD family servo drive (TSE-B-D-100-KFM, 1 kW) - speed mode over Modbus RTU.
//
// Per the TSD/TSE manual (2024-12-16), sect. 7.1, 7.2, 8.4.
// Drive settings required (see README): PA71=1 (slave id), PA72=96 (9600), PA73=0 (8N2),
// SON/SP inputs unassigned (P3-0..3), no forced/virtual inputs, PA24=0 and PA53=0 stored.
//
// Runtime writes go to the volatile PA aliases (PA + 0x80), so nothing is written to EEPROM.
// "Strict": the first request without a valid answer counts as a lost link (stop, start over).
#include "drive.h"
#include "../main.h"
#include "../display.h"

namespace {

// ---------------------------------------------------------------- register map ----
// Register = PA number (EEPROM); PA + VOLATILE = the same parameter in RAM only. 16 bit.
constexpr uint16_t VOLATILE = 0x0080;
namespace R {
constexpr uint16_t MODEL         = 1;        // PA1 model, PA2 software version (2 words)
constexpr uint16_t MODE          = 4;        // PA4  1 = speed mode
constexpr uint16_t SPEED_SOURCE  = 22;       // PA22 1 = internal speed; PA23, PA24 follow (read as 3 words)
constexpr uint16_t SPEED_LIMIT   = 23;       // PA23 max rpm
constexpr uint16_t SPEED         = 24;       // PA24 internal speed 1, rpm (signed)
constexpr uint16_t TORQUE_CCW    = 34;       // PA34 0..300 %
constexpr uint16_t TORQUE_CW     = 35;       // PA35 -300..0 %
constexpr uint16_t ENABLE        = 53;       // PA53 software servo enable
constexpr uint16_t ENCODER       = 62;       // PA62 encoder type (4 / 5)
constexpr uint16_t COMM          = 71;       // PA71 slave id, PA72 baud / 100, PA73 framing (3 words)
constexpr uint16_t COMM_ERROR    = 74;       // PA74 1 = alarm and stop on a comm error
constexpr uint16_t DI_FUNCTIONS  = 0x0100;   // P3-0..P3-3: DI1..DI4 function (4 words)
constexpr uint16_t DI_FORCED     = 0x010F;   // P3-15..P3-19: forced inputs (5 words)
constexpr uint16_t DI_MODE       = 0x011E;   // P3-30, P3-31: input mode (2 words)
constexpr uint16_t MONITOR       = 0x1000;   // 0x1000 speed .. 0x1007 torque % .. 0x1009 mode (10 words)
constexpr uint16_t ALARM         = 0x1013;   // 0 = no alarm
}
constexpr uint16_t MONITOR_COUNT = 10;
constexpr int16_t MAX_RPM = 2500;   // also written to the drive's (volatile) PA23 speed limit
constexpr uint32_t BAUD = 9600;
constexpr uint16_t RUN_POLL_MAX_GAP_MS = 150;  // keep watching alarms while settings change

// ---------------------------------------------------------------- setup ----
// Identification is read-only (the probe reads the model); nothing is written before it passes.
enum SetupStep : uint8_t {
    ID_COMM, ID_ENCODER,                       // fingerprint (read only)
    STOP_SPEED, STOP_ENABLE,                   // make sure it is stopped
    CHECK_DI, CHECK_DI_FORCED, CHECK_DI_MODE,  // software must be the only enable source
    SET_MODE, SET_SOURCE, SET_LIMIT, SET_COMM_STOP,
    S_COUNT
};

// ---------------------------------------------------------------- state ----
bool identified = false;   // it is our drive: stop writes are allowed when the link is lost
bool monitorValid = false;
bool alarmValid = false;
uint8_t pollStep = 0;
uint16_t driveAlarm = 0;
// What the drive has (as acknowledged)
int16_t cachedSpeed = 0;
int16_t cachedEnable = 0;
int16_t cachedCcw = -1;
int16_t cachedCw = 1;

void reset() {
    identified = false;
    monitorValid = false;
    alarmValid = false;
    pollStep = 0;
    driveAlarm = 0;
    cachedSpeed = 0;
    cachedEnable = 0;
    cachedCcw = -1;
    cachedCw = 1;
}

bool inputsSafe() {
    // DI functions allowed: 0 (none), 2..6 (limits, torque limits). SON/SP must be software.
    for(uint8_t i = 0; i < 4; i++) {
        const uint16_t f = lastRead[i];
        if(f != 0 && (f < 2 || f > 6)) return false;
    }
    return true;
}

bool allZero(uint8_t count) {
    for(uint8_t i = 0; i < count; i++) if(lastRead[i] != 0) return false;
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
    switch(step) {
        case ID_COMM:         return rd(R::COMM, 3);
        case ID_ENCODER:      return rd(R::ENCODER);
        case STOP_SPEED:      return wr(VOLATILE + R::SPEED, 0);
        case STOP_ENABLE:     return wr(VOLATILE + R::ENABLE, 0);
        case CHECK_DI:        return rd(R::DI_FUNCTIONS, 4);
        case CHECK_DI_FORCED: return rd(R::DI_FORCED, 5);
        case CHECK_DI_MODE:   return rd(R::DI_MODE, 2);
        case SET_MODE:        return wr(VOLATILE + R::MODE, 1);
        case SET_SOURCE:      return wr(VOLATILE + R::SPEED_SOURCE, 1);
        case SET_LIMIT:       return wr(VOLATILE + R::SPEED_LIMIT, MAX_RPM);
        case SET_COMM_STOP:   return wr(VOLATILE + R::COMM_ERROR, 1);
        default:              return NO_REQUEST;
    }
}

Step setupReply(uint8_t step, const Request&, Reply r) {
    if(r != Reply::OK) return Step::fail(LINK_LOST);
    switch(step) {
        case ID_COMM:
            if(lastRead[0] != SLAVE_ID || lastRead[1] != BAUD / 100 || lastRead[2] != 0) return Step::fail(9);
            break;
        case ID_ENCODER:
            if(lastRead[0] != 4 && lastRead[0] != 5) return Step::fail(9);
            identified = true;
            break;
        case STOP_SPEED: cachedSpeed = 0; break;
        case STOP_ENABLE: cachedEnable = 0; break;
        case CHECK_DI: if(!inputsSafe()) return Step::fail(10); break;   // input setup not safe for software control
        case CHECK_DI_FORCED: if(!allZero(5)) return Step::fail(10); break;
        case CHECK_DI_MODE: if(!allZero(2)) return Step::fail(10); break;
        default: break;
    }
    return Step::next();
}

// Only run with valid telemetry and no alarm
bool mayRun() { return monitorValid && alarmValid && driveAlarm == 0; }

Request nextWrite(int16_t rpm) {
    const int16_t target = constrain(rpm, -MAX_RPM, MAX_RPM);
    if(target == 0) {
        if(cachedSpeed != 0) return wr(VOLATILE + R::SPEED, 0);
        if(cachedEnable != 0) return wr(VOLATILE + R::ENABLE, 0);
        return NO_REQUEST;
    }
    const int16_t ccw = constrain(drive_torque_limit(1), 0, 300);
    const int16_t cw = constrain(drive_torque_limit(-1), -300, 0);
    if(cachedCcw != ccw) return wr(VOLATILE + R::TORQUE_CCW, ccw);
    if(cachedCw != cw) return wr(VOLATILE + R::TORQUE_CW, cw);
    if(cachedSpeed != target) return wr(VOLATILE + R::SPEED, target);
    if(cachedEnable != 1) return wr(VOLATILE + R::ENABLE, 1);
    return NO_REQUEST;
}

void written(const Request& q, Reply r) {
    if(r != Reply::OK) return;   // strict: the engine drops the link
    switch(q.reg) {
        case VOLATILE + R::SPEED: cachedSpeed = q.v1; break;
        case VOLATILE + R::ENABLE: cachedEnable = q.v1; break;
        case VOLATILE + R::TORQUE_CCW: cachedCcw = q.v1; break;
        case VOLATILE + R::TORQUE_CW: cachedCw = q.v1; break;
        default: break;
    }
    updateStatus();
}

// Telemetry: speed/torque every other poll, alarm and setting readbacks in between.
Request nextPoll() {
    static const Request POLLS[] = {
        rd(R::MONITOR, MONITOR_COUNT), rd(R::ALARM), rd(R::MONITOR, MONITOR_COUNT),
        rd(R::SPEED_SOURCE, 3), rd(R::MONITOR, MONITOR_COUNT), rd(R::ENABLE),
    };
    const Request q = POLLS[pollStep];
    pollStep = (pollStep + 1) % (sizeof(POLLS) / sizeof(POLLS[0]));
    return q;
}

uint8_t polled(const Request& q, Reply r) {
    if(r != Reply::OK) return 0;   // strict: the engine drops the link
    switch(q.reg) {
        case R::ALARM: {
            const uint16_t previousAlarm = driveAlarm;
            driveAlarm = lastRead[0];
            alarmValid = true;
            if(driveAlarm != 0 && driveAlarm != previousAlarm) {   // report a new alarm once
                errorCode = driveAlarm;
                abort_run(3);
            }   // while any alarm is active the motor is held at 0 rpm (mayRun)
            break;
        }
        case R::MONITOR: {
            motor_currentRPM = drive_to_user((int16_t)lastRead[0]);
            const int16_t torque = (int16_t)lastRead[7];
            motor_currentTorque = torque < 0 ? -torque : torque;   // load magnitude in either direction
            monitorValid = true;
            if(lastRead[9] != 1) return 10;                         // not in speed mode: drive rebooted
            newData = true;
            disp_updateRequired = true;
            break;
        }
        case R::SPEED_SOURCE:
            // Volatile settings are lost when only the drive reboots - detect and set up again
            if(lastRead[0] != 1 || lastRead[1] != MAX_RPM || (int16_t)lastRead[2] != cachedSpeed) return 10;
            break;
        case R::ENABLE:
            if((int16_t)lastRead[0] != cachedEnable) return 10;
            break;
        default: break;
    }
    updateStatus();
    return 0;
}

// ---------------------------------------------------------------- blocking ----
// Stop: zero speed first, then remove enable. Both are tried even if one fails.
bool off() {
    if(!identified) return false;
    const bool speedStopped = writeConfirm(VOLATILE + R::SPEED, 0);
    const bool disabled = writeConfirm(VOLATILE + R::ENABLE, 0);
    if(speedStopped) cachedSpeed = 0;
    if(disabled) cachedEnable = 0;
    if(!speedStopped || !disabled) return false;   // the engine drops the link
    if(driveAlarm == 0) currentStatus = (monitorValid && alarmValid) ? MOTOR_READY : MOTOR_NOT_READY;
    return true;
}

void sleep() { off(); }
void factoryReset() { off(); }   // nothing persistent is written to this drive

// Link lost: best effort, the drive may already be gone
void lost() {
    if(!identified) return;
    writeConfirm(VOLATILE + R::SPEED, 0);
    writeConfirm(VOLATILE + R::ENABLE, 0);
}
}

const DriveBackend DRIVE_BACKEND_TSE = {
    "TSE",
    // baud, framing, reply timeout, min gap after reply, idle poll, run poll (ms; 0 = continuous)
    {BAUD, SERIAL_8N2, 300, 10, 250, 0},
    MAX_RPM,
    1,      // torque limit in %
    100,    // live torque is in % of rated torque
    false,  // ramp: set PA40/41 on the drive itself
    false,
    -1,     // as V2 on the KFM drive: forward grinding is a negative PA24 speed
    120,    // GbW start: SG64, 64 mm burrs: ~0.12 g/rev (guess, learned from the first shots)
    2000,   //            smaller burrs grind slower: shorter slow part
    // lifecycle
    true,   // strict
    RUN_POLL_MAX_GAP_MS,
    reset,
    probe, identify,
    S_COUNT, setupRequest, setupReply, nullptr,
    mayRun, nullptr, nextWrite, written, nextPoll, polled,
    off, sleep, factoryReset, lost,
};
