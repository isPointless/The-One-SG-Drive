// TSE / TSD family servo drive (TSE-B-D-100-KFM, 1 kW) - speed mode over Modbus RTU.
//
// Per the TSD/TSE manual (2024-12-16), sect. 7.1, 7.2, 8.4.
// Drive settings required (see README): PA71=1 (slave id), PA72=96 (9600), PA73=0 (8N2),
// SON/SP inputs unassigned (P3-0..3), no forced/virtual inputs, PA24=0 and PA53=0 stored.
//
// Everything here is non-blocking except off(): one request is in flight at a time and
// its reply is handled on a later tick.
//
// Runtime writes go to the volatile PA aliases (PA + 0x80), so nothing is written to EEPROM.
#include "drive.h"
#include "../main.h"
#include "../display.h"

namespace {
constexpr uint16_t VOLATILE = 0x0080;          // add to a PA number for a RAM-only write
constexpr uint16_t PA_MODE = 4;                // 1 = speed mode
constexpr uint16_t PA_SPEED_SOURCE = 22;       // 1 = internal speed
constexpr uint16_t PA_SPEED_LIMIT = 23;        // max rpm
constexpr uint16_t PA_SPEED = 24;              // internal speed 1, signed rpm
constexpr uint16_t PA_TORQUE_CCW = 34;         // 0..300 %
constexpr uint16_t PA_TORQUE_CW = 35;          // -300..0 %
constexpr uint16_t PA_ENABLE = 53;             // software servo enable
constexpr uint16_t PA_COMM_ERROR = 74;         // 1 = alarm and stop on comm error
constexpr uint16_t REG_DI_FUNCTIONS = 0x0100;  // P3-0..P3-3: DI1..DI4 function
constexpr uint16_t REG_DI_FORCED = 0x010F;     // P3-15..P3-19: forced inputs
constexpr uint16_t REG_DI_MODE = 0x011E;       // P3-30, P3-31: input mode
constexpr uint16_t REG_MONITOR = 0x1000;       // 0x1000 speed .. 0x1007 torque % .. 0x1009 mode
constexpr uint16_t MONITOR_COUNT = 10;
constexpr uint16_t REG_ALARM = 0x1013;         // 0 = no alarm

constexpr int16_t MAX_RPM = 2500;   // also written to the drive's (volatile) PA23 speed limit
constexpr uint32_t BAUD = 9600;
constexpr uint32_t RUN_POLL_MAX_GAP_MS = 150;  // keep watching alarms while settings change

// Connection sequence. Identification is read-only; nothing is written before it passes.
enum Step : uint8_t {
    ID_MODEL, ID_COMM, ID_ENCODER,             // fingerprint (read only)
    STOP_SPEED, STOP_ENABLE,                   // make sure it is stopped
    CHECK_DI, CHECK_DI_FORCED, CHECK_DI_MODE,  // software must be the only enable source
    SET_MODE, SET_SOURCE, SET_LIMIT, SET_COMM_STOP,
    READY
};

Step step = ID_MODEL;
bool pending = false;
bool pendingWrite = false;
uint16_t pendingReg = 0;
uint16_t pendingValue = 0;
uint16_t pendingCount = 0;
uint32_t retryAt = 0;
uint32_t lastPollAt = 0;
bool identified = false;
bool everConnected = false;
bool monitorValid = false;
bool alarmValid = false;
uint8_t pollStep = 0;
uint16_t driveAlarm = 0;
int16_t cachedSpeed = 0;
int16_t cachedEnable = 0;
int16_t cachedCcw = -1;
int16_t cachedCw = 1;

void resetLink() {
    pending = false;
    identified = false;
    monitorValid = false;
    alarmValid = false;
    pollStep = 0;
    driveAlarm = 0;
    cachedSpeed = 0;
    cachedEnable = 0;
    cachedCcw = -1;
    cachedCw = 1;
    step = ID_MODEL;
    motor_currentRPM = 0;
    motor_currentTorque = 0;
}

bool sendRead(uint16_t reg, uint16_t count) {
    if(!readRegister(reg, count)) return false;
    pending = true;
    pendingWrite = false;
    pendingReg = reg;
    pendingCount = count;
    return true;
}

bool sendWrite(uint16_t reg, int16_t value) {
    if(!writeSingleRegister(reg, (uint16_t)value)) return false;
    pending = true;
    pendingWrite = true;
    pendingReg = reg;
    pendingValue = (uint16_t)value;
    return true;
}

// Something went wrong: stop, report, and restart the connection sequence after a pause.
void restartLink(uint8_t errorCode) {
    motor_setRPM = 0;
    abort_run(errorCode);
    if(identified) {       // best effort, the drive may already be gone
        writeConfirm(VOLATILE + PA_SPEED, 0);
        writeConfirm(VOLATILE + PA_ENABLE, 0);
    }
    resetLink();
    commStatus = COMM_DISCONNECTED;
    currentStatus = MOTOR_NOT_CONNECTED;
    retryAt = millis() + RECONNECT_INTERVAL;
}

void onTimeout() {
    uint8_t code = 0;
    if(everConnected) code = 2;                            // connection lost
    else if(millis() > DISCONNECTED_AFTER) code = 1;       // never connected
    restartLink(code);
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

void handleSetupReply() {
    bool ok = true;
    switch(step) {
        case ID_MODEL: {
            const bool familyModel = lastRead[0] >= 40 && lastRead[0] <= 80 && lastRead[1] != 0 && lastRead[1] != 0xFFFF;
            const bool kfmModel = lastRead[0] == 6 && lastRead[1] == 0x1F5C;   // observed on the KFM drive
            if(!familyModel && !kfmModel) { restartLink(9); return; }
            break;
        }
        case ID_COMM:
            if(lastRead[0] != SLAVE_ID || lastRead[1] != BAUD / 100 || lastRead[2] != 0) { restartLink(9); return; }
            break;
        case ID_ENCODER:
            if(lastRead[0] != 4 && lastRead[0] != 5) { restartLink(9); return; }
            identified = true;
            break;
        case STOP_SPEED: cachedSpeed = 0; break;
        case STOP_ENABLE: cachedEnable = 0; break;
        case CHECK_DI: ok = inputsSafe(); break;
        case CHECK_DI_FORCED: ok = allZero(5); break;
        case CHECK_DI_MODE: ok = allZero(2); break;
        default: break;
    }
    if(!ok) { restartLink(10); return; }   // drive input setup not safe for software control
    step = (Step)(step + 1);
    currentStatus = MOTOR_NOT_READY;
}

void handleRunReply() {
    if(pendingWrite) {
        const int16_t v = (int16_t)pendingValue;
        if(pendingReg == VOLATILE + PA_SPEED) cachedSpeed = v;
        else if(pendingReg == VOLATILE + PA_ENABLE) cachedEnable = v;
        else if(pendingReg == VOLATILE + PA_TORQUE_CCW) cachedCcw = v;
        else if(pendingReg == VOLATILE + PA_TORQUE_CW) cachedCw = v;
    } else if(pendingReg == REG_ALARM) {
        const uint16_t previousAlarm = driveAlarm;
        driveAlarm = lastRead[0];
        alarmValid = true;
        if(driveAlarm != 0 && driveAlarm != previousAlarm) {   // report a new alarm once
            errorCode = driveAlarm;
            abort_run(3);
        }   // while any alarm is active the motor is held at 0 rpm in tseTick()
    } else if(pendingReg == REG_MONITOR) {
        motor_currentRPM = drive_to_user((int16_t)lastRead[0]);
        const int16_t torque = (int16_t)lastRead[7];
        motor_currentTorque = torque < 0 ? -torque : torque;   // load magnitude in either direction
        monitorValid = true;
        if(lastRead[9] != 1) { restartLink(10); return; }      // not in speed mode: drive rebooted
        newData = true;
        disp_updateRequired = true;
    } else if(pendingReg == PA_SPEED_SOURCE) {
        // Volatile settings are lost when only the drive reboots - detect and set up again
        if(lastRead[0] != 1 || lastRead[1] != MAX_RPM || (int16_t)lastRead[2] != cachedSpeed) { restartLink(10); return; }
    } else if(pendingReg == PA_ENABLE) {
        if((int16_t)lastRead[0] != cachedEnable) { restartLink(10); return; }
    }

    const SYSTEM_STATUS previous = currentStatus;
    if(driveAlarm != 0) currentStatus = MOTOR_FAULT;
    else if(!monitorValid || !alarmValid) currentStatus = MOTOR_NOT_READY;
    else {
        currentStatus = cachedEnable == 1 ? MOTOR_ENABLED : MOTOR_READY;
        everConnected = true;
        if(error == 1 || error == 2 || error == 9 || error == 10) error = 0;
    }
    if(currentStatus != previous) disp_updateRequired = true;
}

// Telemetry: speed/torque every other poll, alarm and setting readbacks in between.
bool sendPoll() {
    static const uint16_t regs[] = {REG_MONITOR, REG_ALARM, REG_MONITOR, PA_SPEED_SOURCE, REG_MONITOR, PA_ENABLE};
    static const uint16_t counts[] = {MONITOR_COUNT, 1, MONITOR_COUNT, 3, MONITOR_COUNT, 1};
    if(!sendRead(regs[pollStep], counts[pollStep])) return false;
    pollStep = (pollStep + 1) % (sizeof(regs) / sizeof(regs[0]));
    lastPollAt = millis();
    return true;
}

bool tseOff();

bool tseTick() {
    newData = false;

    if(pending) {
        // A stop must not wait for the reply of a telemetry or run request
        if(step == READY && motor_setRPM == 0 &&
           (cachedSpeed != 0 || cachedEnable != 0 ||
            (pendingWrite && (pendingReg == VOLATILE + PA_SPEED || pendingReg == VOLATILE + PA_ENABLE) && pendingValue != 0))) {
            return tseOff();
        }
        const int16_t received = receive();
        const bool typeOk = pendingWrite ? lastRequestType == 0 : lastRequestType == 100 + pendingCount;
        if(received == (int16_t)pendingReg && typeOk && (!pendingWrite || lastRead[0] == pendingValue)) {
            pending = false;
            commCounter = 0;
            commStatus = COMM_CONNECTED;
            if(step != READY) handleSetupReply();
            else handleRunReply();
            return true;
        }
        // Transaction over without a valid matching reply: timeout, exception or damaged frame
        if(!modbus_busy()) onTimeout();
        return false;
    }

    if((int32_t)(millis() - retryAt) < 0) {
        motor_setRPM = 0;
        return false;
    }

    if(step != READY) {
        motor_setRPM = 0;
        switch(step) {
            case ID_MODEL:        sendRead(1, 2); break;     // PA1 model, PA2 software
            case ID_COMM:         sendRead(71, 3); break;    // PA71..73 id, baud, framing
            case ID_ENCODER:      sendRead(62, 1); break;    // PA62 encoder type
            case STOP_SPEED:      sendWrite(VOLATILE + PA_SPEED, 0); break;
            case STOP_ENABLE:     sendWrite(VOLATILE + PA_ENABLE, 0); break;
            case CHECK_DI:        sendRead(REG_DI_FUNCTIONS, 4); break;
            case CHECK_DI_FORCED: sendRead(REG_DI_FORCED, 5); break;
            case CHECK_DI_MODE:   sendRead(REG_DI_MODE, 2); break;
            case SET_MODE:        sendWrite(VOLATILE + PA_MODE, 1); break;
            case SET_SOURCE:      sendWrite(VOLATILE + PA_SPEED_SOURCE, 1); break;
            case SET_LIMIT:       sendWrite(VOLATILE + PA_SPEED_LIMIT, MAX_RPM); break;
            case SET_COMM_STOP:   sendWrite(VOLATILE + PA_COMM_ERROR, 1); break;
            default: break;
        }
        return false;
    }

    // Only run with valid telemetry and no alarm
    if(!monitorValid || !alarmValid || driveAlarm != 0) motor_setRPM = 0;
    const int16_t target = constrain(drive_command_rpm(), -MAX_RPM, MAX_RPM);

    if(target == 0) {
        if(cachedSpeed != 0) { sendWrite(VOLATILE + PA_SPEED, 0); return false; }
        if(cachedEnable != 0) { sendWrite(VOLATILE + PA_ENABLE, 0); return false; }
        if(millis() - lastPollAt >= modbus_profile().idleIntervalMs) sendPoll();
        return false;
    }

    if(millis() - lastPollAt >= RUN_POLL_MAX_GAP_MS) { sendPoll(); return false; }
    const int16_t ccw = constrain(drive_torque_limit(1), 0, 300);
    const int16_t cw = constrain(drive_torque_limit(-1), -300, 0);
    if(cachedCcw != ccw) { sendWrite(VOLATILE + PA_TORQUE_CCW, ccw); return false; }
    if(cachedCw != cw) { sendWrite(VOLATILE + PA_TORQUE_CW, cw); return false; }
    if(cachedSpeed != target) { sendWrite(VOLATILE + PA_SPEED, target); return false; }
    if(cachedEnable != 1) { sendWrite(VOLATILE + PA_ENABLE, 1); return false; }
    if(millis() - lastPollAt >= modbus_profile().activeIntervalMs) sendPoll();
    return false;
}

// Blocking stop: zero speed first, then remove enable. Both are tried even if one fails.
bool tseOff() {
    motor_setRPM = 0;
    if(pending) {   // let the in-flight reply finish (or time out) so it does not collide with the stop
        modbus_wait_idle();
        pending = false;
    }
    if(!identified) return false;
    const bool speedStopped = writeConfirm(VOLATILE + PA_SPEED, 0);
    const bool disabled = writeConfirm(VOLATILE + PA_ENABLE, 0);
    if(speedStopped) cachedSpeed = 0;
    if(disabled) cachedEnable = 0;
    if(!speedStopped || !disabled) {
        restartLink(2);
        return false;
    }
    if(driveAlarm == 0) currentStatus = (step == READY && monitorValid && alarmValid) ? MOTOR_READY : MOTOR_NOT_READY;
    return true;
}

void tseInit() {
    resetLink();
    everConnected = false;
    retryAt = millis();
    lastPollAt = 0;
    commStatus = COMM_DISCONNECTED;
    currentStatus = MOTOR_NOT_CONNECTED;
    newData = false;
}

void tseSleep() { tseOff(); }
void tseReset() { tseOff(); }   // nothing persistent is written to this drive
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
    tseInit, tseTick, tseOff, tseSleep, tseReset,
    -1,     // as V2 on the KFM drive: forward grinding is a negative PA24 speed
    120,    // GbW start: SG64, 64 mm burrs: ~0.12 g/rev (guess, learned from the first shots)
    2000,   //            smaller burrs grind slower: shorter slow part
};
