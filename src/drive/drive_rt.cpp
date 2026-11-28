// RT servo drive (Rtelligent RS, original SG98) - torque mode with a speed limit.
// Modbus register = parameter number without the dot (P05.14 -> 514), see the RS / RS-E manuals:
//   201  P02.01 IN1 terminal logic: IN1 is the servo enable input, 1 = inverted = enabled without wiring
//   503  P05.03 torque command (0.1 %)
//   514  P05.14 / 515 P05.15 torque mode speed limit 1 / 2 (rpm)
//   521  P05.21 / 522 P05.22 torque mode acceleration / deceleration time constant (ms), "Motor acceleration"
//        (listed in the RS-EtherCAT manual V3.11, not in the RS485 manual V4.0; readable on the SG98 drive, stock 100/100)
//   525  P05.25 torque mode communication start (0 = off, 1 = forward, 2 = reverse)
//   1200 P12.00 save parameters to EEPROM (write 1)
//   1300..1303 P13.00.. status, rpm, set rpm, torque
// Writes over Modbus only change the drive's RAM. If a "save parameters" ever happened while the
// drive was running (panel, PC software), it powers up enabled and spinning at the saved speed
// limit - without any controller. checkStoredRunState() repairs that once at connect.
#include "drive.h"
#include "../main.h"
#include "../display.h"

namespace {
int16_t reg_201 = -1;   // servo enable 0/1
int16_t reg_503 = 0;    // torque
int16_t reg_514 = -1;   // forward speed limit
int16_t reg_515 = -1;   // reverse speed limit
int16_t reg_525 = -1;   // jog 0 = off, 1 = forward, 2 = reverse
int16_t pending_514 = 0;
int16_t pending_515 = 0;
int16_t accelLevel = -1;        // "Motor acceleration" level written to P05.21/22 (-1 = not yet)
uint8_t accelFailures = 0;      // the drive keeps refusing P05.21/22: stop trying (until reconnect)

unsigned long lastCommSend = 0;
unsigned long lastCommReceived = 0;
uint8_t nextCommType = 0;
int16_t motor_lastSetRPM = 0;

void resetRegisterMirror() {
    reg_201 = reg_514 = reg_515 = reg_525 = -1;
    accelLevel = -1;
    accelFailures = 0;
}

// "Motor acceleration" level -> P05.21 / P05.22 (ms). 4 = stock, each level lower doubles, 5 halves.
uint16_t accelTime(uint16_t stockMs, int16_t level) {
    const int16_t normal = RT_ACCEL_LEVELS - 1;
    if(level > normal) return max<uint16_t>(stockMs >> (level - normal), 1);
    return stockMs << (normal - level);
}

// Blocking, one write and only when the level changed (RAM mirror, no bus traffic otherwise). Done while
// stopped: after connect and when leaving the Advanced menu, so nothing is added between START and spinning.
void applyAccel() {
    const int16_t level = Menu4[SETMOTORACCEL].value;
    if(level == accelLevel || accelFailures >= 3) return;
    const uint16_t acc = accelTime(RT_ACCEL_STOCK_MS, level);
    const uint16_t dec = accelTime(RT_DECEL_STOCK_MS, level);
    if(writeMultipleConfirm(521, 2, acc, dec)) {
        accelLevel = level;
        DBG("RT acceleration level %d: P05.21=%u P05.22=%u ms\n", level, acc, dec);
    } else if(++accelFailures >= 3) {
        Serial.println("RT drive refuses P05.21/P05.22 (acceleration): left as it is");
    }
}

bool sendWrite(uint16_t reg, int16_t value) {
    if(!writeSingleRegister(reg, value)) return false;
    lastCommSend = millis();
    nextCommType = 0;
    motor_lastSetRPM = motor_setRPM;
    return true;
}

bool sendSpeedLimits(int16_t fwd, int16_t rev) {
    if(!writeMultipleRegisters(514, 2, fwd, rev)) return false;
    pending_514 = fwd;
    pending_515 = rev;
    lastCommSend = millis();
    nextCommType = 0;
    motor_lastSetRPM = motor_setRPM;
    return true;
}

// Connecting: the first request is non-blocking, so a missing drive never stalls the main
// loop (display, encoder).
bool probing = false;

// Right after the first reply since power-up the drive still has the values it loaded from its
// EEPROM (the probe only zeroed the speed limits). Enabled or "communication start" stored there
// means it starts spinning by itself at power-up: switch both off and save, once.
void checkStoredRunState() {
    const int16_t inLogic = readReturn(201, 1);
    const int16_t commStart = readReturn(525, 1);
    const int16_t limit1 = readReturn(514, 1);
    const bool armed = inLogic == 1 || commStart == 1 || commStart == 2;
    DBG("RT at connect: P02.01=%d P05.25=%d P05.14=%d\n", inLogic, commStart, limit1);
#ifdef DEBUG
    // Ramp related parameters as the drive has them (stock values only right after a drive power-up:
    // a running controller has already written its "Motor acceleration" level). -1 = read failed.
    static const struct { uint16_t reg; const char* name; } RAMP_PARAMS[] = {
        {405, "P04.05 speed mode accel (ms)"}, {406, "P04.06 speed mode decel (ms)"},
        {505, "P05.05 torque command ramp (0.1 %/s)"},
        {521, "P05.21 torque mode accel (ms)"}, {522, "P05.22 torque mode decel (ms)"},
        {523, "P05.23 torque mode hold time (ms)"}, {524, "P05.24 torque mode stop mode"},
        {526, "P05.26 torque working mode"},
    };
    for(const auto& prm : RAMP_PARAMS) DBG("RT %s = %d\n", prm.name, readReturn(prm.reg, 1));
#endif
    (void)limit1;
    if(!armed) return;
    const bool off = writeConfirm(525, 0) && writeConfirm(201, 0);
    const bool saved = off && writeConfirm(1200, 1);
    if(off) { reg_525 = 0; reg_201 = 0; }
    Serial.printf("RT drive powered up armed (P02.01=%d, P05.25=%d): switched off%s\n", inLogic, commStart,
                  saved ? " and saved to EEPROM" : off ? ", EEPROM save failed" : " FAILED");
}

void rtInit() {
    probing = false;
    motor_setRPM = 0;
    reg_503 = 0;
    resetRegisterMirror();
    lastCommReceived = 0;
    lastCommSend = 0;
    nextCommType = 0;
    commStatus = COMM_DISCONNECTED;
    currentStatus = MOTOR_NOT_CONNECTED;
}

bool rtTick() {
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
    if(lastCommReceived == 0 && commStatus == COMM_DISCONNECTED && millis() > DISCONNECTED_AFTER && error == 0) {
        error = 1;
        disp_updateRequired = true;
    }

    // First communication when disconnected: probe without blocking, once per RECONNECT_INTERVAL
    if(commStatus == COMM_DISCONNECTED) {
        if(!probing) {
            if(millis() - lastCommSend < RECONNECT_INTERVAL) return false;
            lastCommSend = millis();
            if(writeMultipleRegisters(514, 2, 0, 0)) probing = true;   // both speed limits 0
            return false;
        }
        const int16_t answer = receive();
        if(answer == 0 && modbus_busy()) return false;   // still waiting
        probing = false;
        if(answer == 514 && lastRequestType == 202) {
            reg_514 = 0;
            reg_515 = 0;
            reg_525 = -1;
            reg_201 = -1;
            lastCommReceived = millis();
            nextCommType = 0;
            commStatus = COMM_CONNECTED;
            currentStatus = MOTOR_NOT_READY;
            commCounter = 0;
            checkStoredRunState();
        }
        lastCommSend = millis();
        return false;
    }

    // Fast blocking stop
    if(setRPM == 0 && motor_lastSetRPM != 0) {
        if(reg_514 != 0 && writeMultipleConfirm(514, 2, 0, 0)) {
            reg_514 = 0;
            reg_515 = 0;
        }
        motor_lastSetRPM = setRPM;
        nextCommType = 0;
        return false;
    }

    // >>>>>>>> RECEIVE <<<<<<<<
    const int16_t received = receive();
    if(received > 0) {
        if(error == 1 || error == 2) { error = 0; disp_updateRequired = true; }
        commStatus = COMM_CONNECTED;
        if(currentStatus == MOTOR_NOT_CONNECTED) currentStatus = MOTOR_NOT_READY;
        lastCommReceived = millis();

        if(lastRequestType == 0) {
            switch(received) {
                case 201: reg_201 = lastRead[0]; break;
                case 503: reg_503 = lastRead[0]; break;
                case 525: reg_525 = lastRead[0]; break;
                default: break;
            }
        }
        if(lastRequestType == 104 && received == 1300) {   // status, rpm, set rpm, torque
            motor_currentRPM = drive_to_user((int16_t)lastRead[1]);
            motor_currentTorque = drive_to_user((int16_t)lastRead[3]);
            newData = true;
            const SYSTEM_STATUS s = lastRead[0] == 1 ? MOTOR_ENABLED : (lastRead[0] == 0 ? MOTOR_READY : currentStatus);
            if(s != currentStatus) disp_updateRequired = true;
            currentStatus = s;
        }
        if(lastRequestType == 202 && received == 514) {
            reg_514 = pending_514;
            reg_515 = pending_515;
        }
        return true;
    }
    newData = false;

    // Ramp setting: right after connect / after leaving the Advanced menu (not while editing it)
    if(setRPM == 0 && (state == IDLE || state == IDLE_GBW || state == MENU1)) applyAccel();

    // Comm interval
    if(setRPM == 0 && reg_201 != 0 && reg_514 != 0 && reg_515 != 0 && reg_525 != 0 && nextCommType > 0) nextCommType = 0;
    uint16_t interval = 0;   // writes: as soon as the bus is free (modbus paces the bus)
    if(nextCommType > 0) interval = (state == GRINDING || state == PURGING || state == GRINDING_GBW || state == CALIBRATING)
                                        ? bus.activeIntervalMs : bus.idleIntervalMs;
    if(millis() - lastCommSend < interval) return false;

    const int16_t torque = drive_torque_limit(1);

    // >>>>>> MOTOR OFF <<<<<<
    if(setRPM == 0) {
        if(reg_514 != 0 || reg_515 != 0) { sendSpeedLimits(0, 0); return false; }
        if(reg_525 != 0) { sendWrite(525, 0); return false; }   // jog off
        if(reg_201 != 0) { sendWrite(201, 0); return false; }   // servo disable
        if(nextCommType == 0) nextCommType = 1;
    }

    // >>>>>> ROTATION <<<<<<
    if(setRPM != 0) {
        if(reg_201 != 1) applyAccel();   // fallback only (started before it was applied): normally a no-op
        const bool fwd = setRPM > 0;
        const int16_t torqueCmd = fwd ? torque : -torque;
        const int16_t fwdLimit = fwd ? setRPM : 0;
        const int16_t revLimit = fwd ? 0 : -setRPM;
        const int16_t jog = fwd ? 1 : 2;
        if(reg_201 != 1) { sendWrite(201, 1); return false; }   // servo enable
        if(reg_503 != torqueCmd) { sendWrite(503, torqueCmd); return false; }
        if(reg_514 != fwdLimit || reg_515 != revLimit) { sendSpeedLimits(fwdLimit, revLimit); return false; }
        if(reg_525 != jog) { sendWrite(525, jog); return false; }
        if(nextCommType == 0) nextCommType = 1;
    }

    // >>>>>> READING <<<<<<
    if(nextCommType > 0 && readRegister(1300, 4)) lastCommSend = millis();
    return false;
}

bool rtOff() {
    uint8_t score = 0;
    for(int i = 0; i < 10; i++) {
        if(writeMultipleConfirm(514, 2, 0, 0)) { reg_514 = 0; reg_515 = 0; score++; break; }
        delay(200);
    }
    for(int i = 0; i < 10; i++) {
        delay(200);
        if(writeConfirm(525, 0)) { reg_525 = 0; score++; break; }
    }
    for(int i = 0; i < 10; i++) {
        delay(200);
        if(writeConfirm(201, 0)) { reg_201 = 0; score++; break; }
    }
    return score == 3;
}
}

const DriveBackend DRIVE_BACKEND_RT = {
    "RT",
    // baud, framing, reply timeout, min gap after reply, idle poll, run poll (ms)
    {9600, SERIAL_8N1, 200, 10, 1000, 60},
    2500,   // max rpm on this drive
    10,     // 503 is in 0.1 %
    100,
    false,
    true,   // spin-up / stop ramp via "Motor acceleration" (P05.21/22)
    rtInit, rtTick, rtOff, nullptr, nullptr,
    1,
    530,    // GbW start: SG98, 98 mm burrs: ~0.53 g/rev at 800 rpm (measured)
    4500,
};
