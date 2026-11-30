// RT servo drive (Rtelligent RS, original SG98) - torque mode with a speed limit.
//
// Writes over Modbus only change the drive's RAM. If a "save parameters" ever happened while the
// drive was running (panel, PC software), it powers up enabled and spinning at the saved speed
// limit - without any controller. The setup repairs that once at connect (S_DISARM_*).
#include "drive.h"
#include "../main.h"
#include "../display.h"

namespace {

// ---------------------------------------------------------------- register map ----
// Register = parameter number without the dot (P05.14 -> 514), see the RS / RS-E manuals. 16 bit.
namespace R {
constexpr uint16_t IN1_LOGIC       = 201;   // P02.01 IN1 terminal logic: IN1 is the servo enable input,
                                            //        1 = inverted = enabled without wiring
constexpr uint16_t ACCEL_DEBUG     = 405;   // P04.05 speed mode accel, ms (debug log only)
constexpr uint16_t DECEL_DEBUG     = 406;   // P04.06 speed mode decel, ms (debug log only)
constexpr uint16_t TORQUE_CMD      = 503;   // P05.03 torque command, 0.1 % (signed: the sign is the direction)
constexpr uint16_t TORQUE_RAMP_DBG = 505;   // P05.05 torque command ramp, 0.1 %/s (debug log only)
constexpr uint16_t SPEED_LIMIT_FWD = 514;   // P05.14 torque mode speed limit 1 (forward), rpm   } written
constexpr uint16_t SPEED_LIMIT_REV = 515;   // P05.15 torque mode speed limit 2 (reverse), rpm   } as a pair
constexpr uint16_t ACCEL           = 521;   // P05.21 torque mode accel time constant, ms        } "Motor acceleration",
constexpr uint16_t DECEL           = 522;   // P05.22 torque mode decel time constant, ms        } as a pair
                                            //        (RS-EtherCAT manual V3.11; readable on the SG98 drive, stock 100/100)
constexpr uint16_t HOLD_DEBUG      = 523;   // P05.23 torque mode hold time, ms (debug log only)
constexpr uint16_t STOP_MODE_DEBUG = 524;   // P05.24 torque mode stop mode (debug log only)
constexpr uint16_t COMM_START      = 525;   // P05.25 communication start: 0 = off, 1 = forward, 2 = reverse
constexpr uint16_t WORK_MODE_DEBUG = 526;   // P05.26 torque working mode (debug log only)
constexpr uint16_t SAVE            = 1200;  // P12.00 write 1 = save parameters to EEPROM
constexpr uint16_t STATUS          = 1300;  // P13.00..03: status (1 = running), rpm, set rpm, torque (4 words)
}

// "Motor acceleration" level -> P05.21 / P05.22 (ms). 4 = stock, each level lower doubles, 5 halves.
uint16_t accelTime(uint16_t stockMs, int16_t level) {
    const int16_t normal = RT_ACCEL_LEVELS - 1;
    if(level > normal) return max<uint16_t>(stockMs >> (level - normal), 1);
    return stockMs << (normal - level);
}

// ---------------------------------------------------------------- setup ----
// Right after the first answer since power-up the drive still has the values it loaded from its
// EEPROM (the setup only zeroed the speed limits). Enabled or "communication start" stored there
// means it starts spinning by itself at power-up: switch both off and save, once.
#ifdef DEBUG
// Ramp related parameters as the drive has them (stock values only right after a drive power-up:
// a running controller has already written its "Motor acceleration" level).
const struct { uint16_t reg; const char* name; } RAMP_PARAMS[] = {
    {R::ACCEL_DEBUG, "P04.05 speed mode accel (ms)"}, {R::DECEL_DEBUG, "P04.06 speed mode decel (ms)"},
    {R::TORQUE_RAMP_DBG, "P05.05 torque command ramp (0.1 %/s)"},
    {R::ACCEL, "P05.21 torque mode accel (ms)"}, {R::DECEL, "P05.22 torque mode decel (ms)"},
    {R::HOLD_DEBUG, "P05.23 torque mode hold time (ms)"}, {R::STOP_MODE_DEBUG, "P05.24 torque mode stop mode"},
    {R::WORK_MODE_DEBUG, "P05.26 torque working mode"},
};
constexpr uint8_t DEBUG_READS = sizeof(RAMP_PARAMS) / sizeof(RAMP_PARAMS[0]);
#else
constexpr uint8_t DEBUG_READS = 8;   // steps exist, but are skipped
#endif

enum SetupStep : uint8_t {
    S_ZERO_LIMITS,                       // both speed limits 0: a drive that powered up armed stops right away
    S_READ_IN1,                          // stored run state ...
    S_READ_START,
    S_READ_LIMIT,
    S_DEBUG,                             // S_DEBUG + i: ramp parameters to the log (debug builds)
    S_DISARM_START = S_DEBUG + DEBUG_READS,   // armed: communication start off,
    S_DISARM_IN1,                        // servo enable off,
    S_SAVE,                              // and save
    S_COUNT
};

// ---------------------------------------------------------------- state ----
// What the drive has (as acknowledged), -1 = unknown
int16_t in1 = -1;          // IN1_LOGIC: servo enable
int16_t torqueCmd = 0;     // TORQUE_CMD
int16_t limitFwd = -1;     // SPEED_LIMIT_FWD
int16_t limitRev = -1;     // SPEED_LIMIT_REV
int16_t commStart = -1;    // COMM_START
int16_t accelLevel = -1;   // "Motor acceleration" level written to ACCEL/DECEL (-1 = not yet)
int16_t accelSending = -1; // ... the level of the write on its way
uint8_t accelFailures = 0; // the drive keeps refusing P05.21/22: stop trying (until reconnect)
// Stored run state read at connect (-1 = read failed)
int16_t storedIn1 = -1, storedStart = -1, storedLimit = -1;
bool disarmOk = false;

void reset() {
    in1 = limitFwd = limitRev = commStart = -1;
    accelLevel = accelSending = -1;
    accelFailures = 0;
    storedIn1 = storedStart = storedLimit = -1;
    disarmOk = false;
}

bool armed() { return storedIn1 == 1 || storedStart == 1 || storedStart == 2; }

// ---------------------------------------------------------------- lifecycle ----
Request probe(uint8_t) { return rd(R::STATUS, 4); }

Ident identify(const Request&) { return Ident::FOUND; }

Request setupRequest(uint8_t step) {
    if(step >= S_DEBUG && step < S_DISARM_START) {
#ifdef DEBUG
        return rd(RAMP_PARAMS[step - S_DEBUG].reg);
#else
        return NO_REQUEST;
#endif
    }
    switch(step) {
        case S_ZERO_LIMITS: return wr2(R::SPEED_LIMIT_FWD, 0, 0);
        case S_READ_IN1: return rd(R::IN1_LOGIC);
        case S_READ_START: return rd(R::COMM_START);
        case S_READ_LIMIT: return rd(R::SPEED_LIMIT_FWD);
        case S_DISARM_START: return armed() ? wr(R::COMM_START, 0) : NO_REQUEST;
        case S_DISARM_IN1: return armed() ? wr(R::IN1_LOGIC, 0) : NO_REQUEST;
        case S_SAVE: return armed() ? wr(R::SAVE, 1) : NO_REQUEST;
        default: return NO_REQUEST;
    }
}

void reportDisarm(const char* how) {
    Serial.printf("RT drive powered up armed (P02.01=%d, P05.25=%d): switched off%s\n", storedIn1, storedStart, how);
}

Step setupReply(uint8_t step, const Request& q, Reply r) {
    const int16_t value = r == Reply::OK ? (int16_t)lastRead[0] : -1;
    if(step >= S_DEBUG && step < S_DISARM_START) {
#ifdef DEBUG
        DBG("RT %s = %d\n", RAMP_PARAMS[step - S_DEBUG].name, value);
#endif
        return Step::next();
    }
    switch(step) {
        case S_ZERO_LIMITS:
            if(r != Reply::OK) return Step::fail(0);
            limitFwd = limitRev = 0;
            return Step::next();
        case S_READ_IN1: storedIn1 = value; return Step::next();
        case S_READ_START: storedStart = value; return Step::next();
        case S_READ_LIMIT:
            storedLimit = value;
            DBG("RT at connect: P02.01=%d P05.25=%d P05.14=%d\n", storedIn1, storedStart, storedLimit);
            return Step::next();
        case S_DISARM_START:
            if(r != Reply::OK) { reportDisarm(" FAILED"); return Step::done(); }
            commStart = 0;
            return Step::next();
        case S_DISARM_IN1:
            if(r != Reply::OK) { reportDisarm(" FAILED"); return Step::done(); }
            in1 = 0;
            return Step::next();
        case S_SAVE:
            reportDisarm(r == Reply::OK ? " and saved to EEPROM" : ", EEPROM save failed");
            return Step::done();
        default:
            (void)q;
            return Step::next();
    }
}

Request accelWrite() {
    const int16_t level = Menu4[SETMOTORACCEL].value;
    accelSending = level;
    return wr2(R::ACCEL, accelTime(RT_ACCEL_STOCK_MS, level), accelTime(RT_DECEL_STOCK_MS, level));
}

Request nextWrite(int16_t rpm) {
    const bool accelPending = Menu4[SETMOTORACCEL].value != accelLevel && accelFailures < 3;
    if(rpm == 0) {
        if(limitFwd != 0 || limitRev != 0) return wr2(R::SPEED_LIMIT_FWD, 0, 0);   // the stop itself first
        // Ramp setting: right after connect / after leaving the Advanced menu (not while editing it)
        if(accelPending && (state == IDLE || state == IDLE_GBW || state == MENU1)) return accelWrite();
        if(commStart != 0) return wr(R::COMM_START, 0);   // communication start off
        if(in1 != 0) return wr(R::IN1_LOGIC, 0);          // servo disable
        return NO_REQUEST;
    }
    const bool fwd = rpm > 0;
    const int16_t cmd = fwd ? drive_torque_limit(1) : -drive_torque_limit(1);
    const int16_t fwdLimit = fwd ? rpm : 0;
    const int16_t revLimit = fwd ? 0 : -rpm;
    if(in1 != 1 && accelPending) return accelWrite();   // fallback (started before it was applied)
    if(in1 != 1) return wr(R::IN1_LOGIC, 1);            // servo enable
    if(torqueCmd != cmd) return wr(R::TORQUE_CMD, cmd);
    if(limitFwd != fwdLimit || limitRev != revLimit) return wr2(R::SPEED_LIMIT_FWD, fwdLimit, revLimit);
    if(commStart != (fwd ? 1 : 2)) return wr(R::COMM_START, fwd ? 1 : 2);
    return NO_REQUEST;
}

void written(const Request& q, Reply r) {
    if(q.reg == R::ACCEL) {
        if(r == Reply::OK) {
            accelLevel = accelSending;
            DBG("RT acceleration level %d: P05.21=%d P05.22=%d ms\n", accelLevel, q.v1, q.v2);
        } else if(++accelFailures >= 3) {
            Serial.println("RT drive refuses P05.21/P05.22 (acceleration): left as it is");
        }
        return;
    }
    if(r != Reply::OK) return;
    switch(q.reg) {
        case R::IN1_LOGIC: in1 = q.v1; break;
        case R::TORQUE_CMD: torqueCmd = q.v1; break;
        case R::COMM_START: commStart = q.v1; break;
        case R::SPEED_LIMIT_FWD: limitFwd = q.v1; limitRev = q.v2; break;
        default: break;
    }
}

Request nextPoll() { return rd(R::STATUS, 4); }

uint8_t polled(const Request&, Reply r) {
    if(r == Reply::EXCEPTION) error = 3;   // a refused read: show it
    if(r != Reply::OK) return 0;
    motor_currentRPM = drive_to_user((int16_t)lastRead[1]);
    motor_currentTorque = drive_to_user((int16_t)lastRead[3]);
    newData = true;
    const SYSTEM_STATUS s = lastRead[0] == 1 ? MOTOR_ENABLED : (lastRead[0] == 0 ? MOTOR_READY : currentStatus);
    if(s != currentStatus) disp_updateRequired = true;
    currentStatus = s;
    return 0;
}

// ---------------------------------------------------------------- blocking ----
bool off() {
    uint8_t score = 0;
    for(int i = 0; i < 10; i++) {
        if(writeMultipleConfirm(R::SPEED_LIMIT_FWD, 2, 0, 0)) { limitFwd = limitRev = 0; score++; break; }
        delay(200);
    }
    for(int i = 0; i < 10; i++) {
        delay(200);
        if(writeConfirm(R::COMM_START, 0)) { commStart = 0; score++; break; }
    }
    for(int i = 0; i < 10; i++) {
        delay(200);
        if(writeConfirm(R::IN1_LOGIC, 0)) { in1 = 0; score++; break; }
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
    1,
    530,    // GbW start: SG98, 98 mm burrs: ~0.53 g/rev at 800 rpm (measured)
    4500,
    // lifecycle
    false,  // tolerant: lost only after DISCONNECTED_AFTER without any answer
    0,
    reset,
    probe, identify,
    S_COUNT, setupRequest, setupReply, nullptr,
    nullptr, nullptr, nextWrite, written, nextPoll, polled,
    off, nullptr, nullptr, 0, nullptr,   // no Drive reset: only its own run state is ever stored
};
