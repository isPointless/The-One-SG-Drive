// JMC servo drive (original SG98) - torque mode with speed limit, CiA402 control word.
// Ported from the original firmware, with these fixes:
//  - drive configuration is written on every connect, not only on first use
//  - 0x606C (actual speed) is read as the 32-bit value it is, with 2114 as fallback register
//  - control word goes 0x07 (switch on) before 0x0F (enable)
//  - fast stop checks the torque register it actually writes
#include "drive.h"
#include "../main.h"
#include "../display.h"

namespace {
constexpr uint16_t REG_RPM_LEGACY = 0x606C;   // I32
constexpr uint16_t REG_RPM_SPEC = 2114;       // I16, used when 0x606C does not answer
constexpr uint8_t RPM_MAX_MISSES = 2;

int16_t reg_6040 = -1;  // control word
int16_t reg_0101 = -1;  // control mode (2 = torque)
int16_t reg_0103 = -1;  // rigidity level (= motor ramp menu)
int16_t reg_0502 = -1;  // speed limit (rpm, unsigned)
int16_t reg_0503 = -1;  // torque set point (-300..300 %)
int16_t reg_0510 = -1;  // forward torque limit
int16_t reg_0511 = -1;  // reverse torque limit

unsigned long lastCommSend = 0;
unsigned long lastCommReceived = 0;
uint8_t nextCommType = 0;
int16_t motor_lastSetRPM = -1;
int16_t lastSetRPM = 0;
uint16_t rpmReg = REG_RPM_LEGACY;
uint8_t rpmMisses = 0;
bool awaitingRpm = false;

enum DriveStatus { SWITCH_ON_DISABLED, READY_TO_SWITCH_ON, SWITCHED_ON, OPERATION_ENABLED,
                   FAULT, FAULT_REACTION_ACTIVE, QUICK_STOP_ACTIVE, UNKNOWN_STATUS };

DriveStatus decodeStatusWord(uint16_t statusWord) {
    switch(statusWord & 0x006F) {  // bits 0,1,2,3,5,6
        case 0x0000: return SWITCH_ON_DISABLED;
        case 0x0021: return READY_TO_SWITCH_ON;
        case 0x0023: return SWITCHED_ON;
        case 0x0027: return OPERATION_ENABLED;
        case 0x0008: return FAULT;
        case 0x000F: return FAULT_REACTION_ACTIVE;
        case 0x0007: return QUICK_STOP_ACTIVE;
        default: return UNKNOWN_STATUS;
    }
}

SYSTEM_STATUS toStatus(DriveStatus s) {
    switch(s) {
        case SWITCH_ON_DISABLED:
        case READY_TO_SWITCH_ON: return MOTOR_NOT_READY;
        case SWITCHED_ON: return MOTOR_READY;
        case OPERATION_ENABLED: return MOTOR_ENABLED;
        case FAULT:
        case FAULT_REACTION_ACTIVE:
        case QUICK_STOP_ACTIVE: return MOTOR_FAULT;
        default: return MOTOR_INVALID;
    }
}

uint16_t rpmRegCount(uint16_t reg) { return reg == REG_RPM_LEGACY ? 2 : 1; }

int16_t decodeRpm(uint16_t reg) {
    if(reg == REG_RPM_LEGACY) {
        const int32_t raw = (int32_t)(((uint32_t)lastRead[0] << 16) | lastRead[1]);
        return (int16_t)constrain(raw, (int32_t)INT16_MIN, (int32_t)INT16_MAX);
    }
    return (int16_t)lastRead[0];
}

void resetRegisterMirror() {
    reg_6040 = reg_0101 = reg_0103 = reg_0502 = reg_0503 = reg_0510 = reg_0511 = -1;
}

bool writeRuntimeConfig(int16_t ramp, int16_t torque) {
    int score = 0;
    if(writeConfirm(0x2101, 2)) { reg_0101 = 2; score++; }      // torque control
    if(writeConfirm(0x2102, 1)) score++;                        // semi-auto rigidity
    if(writeConfirm(0x2103, ramp)) { reg_0103 = ramp; score++; }
    if(writeConfirm(0x2121, 30)) score++;                       // quick stop torque
    if(writeConfirm(0x2203, 0)) score++;                        // velocity feed forward gain
    if(writeConfirm(0x2204, 2000)) score++;
    if(writeConfirm(0x2500, 1)) score++;                        // torque command source
    if(writeConfirm(0x2501, 1)) score++;                        // speed limit source
    if(writeConfirm(0x2502, 0)) { reg_0502 = 0; score++; }
    if(writeConfirm(0x2503, 0)) { reg_0503 = 0; score++; }
    if(writeConfirm(0x2510, torque)) { reg_0510 = torque; score++; }
    if(writeConfirm(0x2511, -torque)) { reg_0511 = -torque; score++; }
    return score >= 12;
}

// Send one register write; marks the comm slot as used.
bool sendWrite(uint16_t reg, int16_t value) {
    if(!writeSingleRegister(reg, value)) return false;
    lastCommSend = millis();
    nextCommType = 0;
    motor_lastSetRPM = motor_setRPM;
    return true;
}

// Connecting: the first request is non-blocking, so a missing drive never stalls the main
// loop (display, encoder). Only once the drive has answered it, the (blocking) setup runs.
bool probing = false;

void jmcInit() {
    probing = false;
    motor_setRPM = 0;
    motor_currentRPM = 0;
    resetRegisterMirror();
    rpmReg = REG_RPM_LEGACY;
    rpmMisses = 0;
    awaitingRpm = false;
    lastCommReceived = 0;
    lastCommSend = 0;
    nextCommType = 0;
    commStatus = COMM_DISCONNECTED;
    currentStatus = MOTOR_NOT_CONNECTED;
}

bool jmcTick() {
    const int16_t ramp = Menu4[SETMOTORRAMP].value;
    const int16_t torque = drive_torque_limit(1);
    const int16_t setRPM = drive_command_rpm();
    const BusProfile& bus = modbus_profile();

    // Disconnect flow
    if(lastCommReceived > 0 && millis() - lastCommReceived > DISCONNECTED_AFTER) {
        error = 2;
        lastCommReceived = 0;
        commStatus = COMM_DISCONNECTED;
        currentStatus = MOTOR_NOT_CONNECTED;
        disp_updateRequired = true;
        resetRegisterMirror();
        abort_run(0);
    }
    // Could not connect at all
    if(lastCommReceived == 0 && commStatus == COMM_DISCONNECTED && millis() > DISCONNECTED_AFTER && error == 0) {
        error = 1;
        disp_updateRequired = true;
    }

    // New run: re-send the start commands
    if(setRPM != 0 && lastSetRPM == 0) {
        reg_6040 = -1;
        reg_0502 = -1;
        reg_0503 = 0;
        nextCommType = 0;
    }
    lastSetRPM = setRPM;

    // First communication when disconnected: probe without blocking, once per RECONNECT_INTERVAL
    if(commStatus == COMM_DISCONNECTED) {
        if(!probing) {
            if(millis() - lastCommSend < RECONNECT_INTERVAL) return false;
            lastCommSend = millis();
            if(writeSingleRegister(0x6040, 1)) probing = true;   // shutdown command, answered with an echo
            return false;
        }
        const int16_t answer = receive();
        if(!(answer == 0x6040 && lastRequestType == 0)) {
            if(!modbus_busy()) {   // no (valid) answer: try again after the interval
                probing = false;
                lastCommSend = millis();
            }
            return false;
        }
        probing = false;
        lastCommSend = millis();
        // A drive answered: full setup (blocking, takes a moment, only on connect)

        readReturn(0x1010, 2);   // magic word "Save" = configured before
        if(lastRead[0] != 0x6576 && lastRead[1] != 0x6173) {
            if(!writeMultipleConfirm(0x1010, 2, 0x6576, 0x6173)) return false;
            if(readReturn(0x2101, 1) != 2) error = 8;   // first use: drive must be rebooted
        }
        if(!writeRuntimeConfig(ramp, torque)) { error = 7; return false; }
        reg_6040 = 1;

        if(readReturn(REG_RPM_LEGACY, 2) != (int16_t)0xFFFF) rpmReg = REG_RPM_LEGACY;
        else rpmReg = REG_RPM_SPEC;

        lastCommReceived = millis();
        lastCommSend = millis();
        nextCommType = 0;
        commStatus = COMM_CONNECTED;
        currentStatus = MOTOR_NOT_READY;
        commCounter = 0;
        return false;
    }

    // Fast blocking stop
    if(setRPM == 0 && motor_lastSetRPM != 0) {
        if(reg_0503 != 0 && writeConfirm(0x2503, 0)) reg_0503 = 0;
        lastCommSend = millis();
        motor_lastSetRPM = setRPM;
        nextCommType = 0;
        return false;
    }

    // >>>>>>>> RECEIVE <<<<<<<<
    const int16_t received = receive();
    if(received > 0) {
        commStatus = COMM_CONNECTED;
        if(currentStatus == MOTOR_NOT_CONNECTED) currentStatus = MOTOR_NOT_READY;
        lastCommReceived = millis();
        if(error == 1 || error == 2) { error = 0; disp_updateRequired = true; }

        if(lastRequestType == 0) {   // write acknowledged
            switch(received) {
                case 0x6040: reg_6040 = lastRead[0]; break;
                case 0x2103: reg_0103 = lastRead[0]; break;
                case 0x2502: reg_0502 = lastRead[0]; break;
                case 0x2503: reg_0503 = lastRead[0]; break;
                case 0x2510: reg_0510 = lastRead[0]; break;
                case 0x2511: reg_0511 = lastRead[0]; break;
                default: break;
            }
        }
        if(lastRequestType > 100 && lastRequestType < 200) {   // read reply
            if(received == REG_RPM_LEGACY || received == REG_RPM_SPEC) {
                motor_currentRPM = drive_to_user(decodeRpm(received));
                awaitingRpm = false;
                rpmMisses = 0;
                disp_updateRequired = true;
            }
            if(received == 0x6077) {
                motor_currentTorque = drive_to_user((int16_t)lastRead[0]);
                newData = true;
            }
            if(received == 0x6041) {
                const SYSTEM_STATUS s = toStatus(decodeStatusWord(lastRead[0]));
                if(s != currentStatus) disp_updateRequired = true;
                currentStatus = s;
            }
        }
        if(received == MODBUS_EXCEPTION && awaitingRpm) {   // RPM register not supported: try the other one
            awaitingRpm = false;
            if(++rpmMisses >= RPM_MAX_MISSES) {
                rpmReg = rpmReg == REG_RPM_LEGACY ? REG_RPM_SPEC : REG_RPM_LEGACY;
                rpmMisses = 0;
                commCounter = 0;
            }
        }
        return true;
    }
    newData = false;

    // Comm interval
    if(setRPM == 0 && reg_6040 != 3 && reg_0503 != 0 && reg_0502 != 0 && nextCommType > 0) nextCommType = 0;
    uint16_t interval = 0;   // writes: as soon as the bus is free (modbus paces the bus)
    if(nextCommType > 0) interval = (state == GRINDING || state == PURGING || state == GRINDING_GBW || state == CALIBRATING)
                                        ? bus.activeIntervalMs : bus.idleIntervalMs;
    if(millis() - lastCommSend < interval) return false;

    // >>>>>> MOTOR OFF <<<<<<
    if(setRPM == 0) {
        if(reg_0503 != 0) { sendWrite(0x2503, 0); return false; }   // torque command 0
        if(reg_0502 != 0) { sendWrite(0x2502, 0); return false; }   // speed limit 0
        if(reg_6040 != 3) { sendWrite(0x6040, 3); return false; }   // servo disable
        // Settings that changed in the menu (only while stopped)
        if(reg_0103 != ramp && (state == IDLE || state == IDLE_GBW)) {
            if(writeConfirm(0x2103, ramp)) {   // rigidity level, drive restart required
                reg_0103 = ramp;
                error = 107;
            }
            lastCommSend = millis();
            nextCommType = 0;
            return false;
        }
        if(reg_0510 != torque) { sendWrite(0x2510, torque); return false; }
        if(reg_0511 != -torque) { sendWrite(0x2511, -torque); return false; }
        if(reg_6040 == 3 && reg_0502 == 0 && reg_0503 == 0 && reg_0101 == 2 && nextCommType == 0) nextCommType = 1;
    }

    // >>>>>> ROTATION (forward > 0, reverse < 0) <<<<<<
    if(setRPM != 0) {
        const int16_t speed = abs(setRPM);
        const int16_t torqueCmd = setRPM > 0 ? torque : -torque;
        const bool torqueSignOk = setRPM > 0 ? reg_0503 >= 0 : reg_0503 <= 0;
        if(reg_0502 != speed) { sendWrite(0x2502, speed); return false; }
        if(reg_6040 != 0x07 && reg_6040 != 0x0F && torqueSignOk) { sendWrite(0x6040, 0x07); return false; } // switch on
        if(reg_6040 == 0x07 && torqueSignOk) { sendWrite(0x6040, 0x0F); return false; }                     // enable
        if(reg_0503 != torqueCmd) { sendWrite(0x2503, torqueCmd); return false; }
        if(reg_6040 == 0x0F && reg_0502 == speed && reg_0503 == torqueCmd && nextCommType == 0) nextCommType = 1;
    }

    // >>>>>> READING <<<<<<
    if(nextCommType == 1) {
        if(readRegister(0x6041, 1)) { nextCommType++; lastCommSend = millis(); }   // status word
    } else if(nextCommType > 1 && nextCommType < 10) {
        if(nextCommType % 2 == 0) {
            if(readRegister(rpmReg, rpmRegCount(rpmReg))) { awaitingRpm = true; nextCommType++; lastCommSend = millis(); }
        } else {
            if(readRegister(0x6077, 1)) { nextCommType++; lastCommSend = millis(); }   // torque
        }
    } else if(nextCommType >= 10) {
        nextCommType = 0;
    }
    return false;
}

bool jmcOff() {
    for(int i = 0; i < 10; i++) {
        if(writeConfirm(0x6040, 3)) {
            reg_6040 = 3;
            lastCommSend = millis();
            return true;
        }
        delay(200);
    }
    return false;
}

void jmcSleep() {
    jmcOff();
    for(int i = 0; i < 10; i++) {
        delay(200);
        if(writeConfirm(0x6040, 0)) { reg_6040 = 0; return; }   // lowest power state
    }
}

void jmcReset() {
    writeConfirm(0x2101, 1);               // back to speed mode
    writeMultipleConfirm(0x1010, 2, 0, 0); // clear magic word
    writeConfirm(0x6060, 3);               // CiA402 speed mode
    jmcSleep();
}
}

const DriveBackend DRIVE_BACKEND_JMC = {
    "JMC",
    // baud, framing, reply timeout, min gap after reply, idle poll, run poll (ms)
    {9600, SERIAL_8N1, 200, 10, 400, 40},
    2000,
    1,      // torque limit in %
    10,     // 0x6077 is in 0.1 %
    true,   // rigidity level via "Motor ramp"
    false,
    jmcInit, jmcTick, jmcOff, jmcSleep, jmcReset,
    1,
    530,    // GbW start: 98 mm burrs: ~0.53 g/rev at 800 rpm (measured on an RT SG98)
    4500,
};
