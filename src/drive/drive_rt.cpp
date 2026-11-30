// RT servo drive (Rtelligent RS, original SG98) - torque mode with a speed limit.
//
// Writes over Modbus only change the drive's RAM; P12.00 = 1 saves ALL parameters (RAM) to EEPROM.
// If a save ever happened while the drive was running (panel, PC software), it powers up enabled and
// spinning at the saved speed limit - without any controller. The connect repairs that once
// ("unarmed check": off, then one save), and prints the drive's settings on serial (PARAMS).
// The drive answers 0 for registers it doesn't have (and acknowledges writes to them), so a 0 in
// that list does not prove the setting exists.
#include "drive.h"
#include "../main.h"
#include "../display.h"

namespace {

// ---------------------------------------------------------------- register map ----
// Register = parameter number without the dot (P05.14 -> 514), see the RS / RS-E manuals. 16 bit.
namespace R {
constexpr uint16_t CONTROL_MODE    = 100;   // P01.00 control mode selection                     [printed]
constexpr uint16_t DIRECTION       = 101;   // P01.01 direction selection                        [printed]
constexpr uint16_t FORCED_ENABLE   = 102;   // P01.02 servo forced enable: 1 = enabled without anything
constexpr uint16_t IN1_FUNCTION    = 200;   // P02.00 IN1 terminal function                      [printed]
constexpr uint16_t IN1_LOGIC       = 201;   // P02.01 IN1 terminal logic: IN1 is the servo enable input,
                                            //        1 = inverted = enabled without wiring
constexpr uint16_t SPEED_ACCEL     = 405;   // P04.05 speed mode accel, ms                       [printed]
constexpr uint16_t SPEED_DECEL     = 406;   // P04.06 speed mode decel, ms                       [printed]
constexpr uint16_t TORQUE_SRC_A    = 500;   // P05.00 torque command source A                    [printed]
constexpr uint16_t TORQUE_SRC_B    = 501;   // P05.01 torque command source B                    [printed]
constexpr uint16_t TORQUE_SRC_SEL  = 502;   // P05.02 torque command source selection            [printed]
constexpr uint16_t TORQUE_CMD      = 503;   // P05.03 torque command, 0.1 % (signed: the sign is the direction)
constexpr uint16_t OVERLOAD        = 504;   // P05.04 motor overload factor, 0.1 %               [printed]
constexpr uint16_t TORQUE_RAMP     = 505;   // P05.05 torque command ramp, 0.1 %/s               [printed]
constexpr uint16_t LIMIT_SOURCE    = 512;   // P05.12 torque mode speed limit source             [printed]
constexpr uint16_t SPEED_LIMIT_FWD = 514;   // P05.14 torque mode speed limit 1 (forward), rpm   } written
constexpr uint16_t SPEED_LIMIT_REV = 515;   // P05.15 torque mode speed limit 2 (reverse), rpm   } as a pair
constexpr uint16_t ACCEL           = 521;   // P05.21 torque mode accel time constant, ms        } "Motor acceleration",
constexpr uint16_t DECEL           = 522;   // P05.22 torque mode decel time constant, ms        } as a pair
                                            //        (RS-EtherCAT manual V3.11; readable on the SG98 drive, stock 100/100)
constexpr uint16_t HOLD_TIME       = 523;   // P05.23 torque mode hold time, ms                  [printed]
constexpr uint16_t STOP_MODE       = 524;   // P05.24 torque mode stop mode                      [printed]
constexpr uint16_t COMM_START      = 525;   // P05.25 communication start: 0 = off, 1 = forward, 2 = reverse
constexpr uint16_t WORK_MODE       = 526;   // P05.26 torque working mode                        [printed]
constexpr uint16_t COMM_ADDRESS    = 800;   // P08.00 RS485 axis address                         [printed]
constexpr uint16_t COMM_BAUD       = 801;   // P08.01 RS485 baud rate selection                  [printed]
constexpr uint16_t COMM_FORMAT     = 802;   // P08.02 RS485 data format                          [printed]
constexpr uint16_t SAVE            = 1200;  // P12.00 write 1 = save parameters (all of RAM) to EEPROM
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
// EEPROM (the setup only zeroed the speed limits). Enabled, forced enabled or "communication start"
// stored there means it starts spinning by itself at power-up: switch them off and save, once.

// Settings check: printed at every connect (see DriveParam in drive.h). All INFO for now: the
// grinder-factory values of the SG98's RT drive are not known yet. Make one EQUAL (with its
// grinder-factory value) once a stock drive's printout shows it; WRITE_SETTINGS then stores it.
// P05.14/15 are left out: the connect zeroes them first.
constexpr DriveParam PARAMS[] = {
    {R::CONTROL_MODE,   "P01.00 control mode",                 ParamNeed::INFO, 0, false},
    {R::DIRECTION,      "P01.01 direction",                    ParamNeed::INFO, 0, false},
    {R::IN1_FUNCTION,   "P02.00 IN1 function",                 ParamNeed::INFO, 0, false},
    {R::SPEED_ACCEL,    "P04.05 speed mode accel, ms",         ParamNeed::INFO, 0, false},
    {R::SPEED_DECEL,    "P04.06 speed mode decel, ms",         ParamNeed::INFO, 0, false},
    {R::TORQUE_SRC_A,   "P05.00 torque source A",              ParamNeed::INFO, 0, false},
    {R::TORQUE_SRC_B,   "P05.01 torque source B",              ParamNeed::INFO, 0, false},
    {R::TORQUE_SRC_SEL, "P05.02 torque source selection",      ParamNeed::INFO, 0, false},
    {R::TORQUE_CMD,     "P05.03 torque command, 0.1 %",        ParamNeed::INFO, 0, false},
    {R::OVERLOAD,       "P05.04 overload factor, 0.1 %",       ParamNeed::INFO, 0, false},
    {R::TORQUE_RAMP,    "P05.05 torque ramp, 0.1 %/s",         ParamNeed::INFO, 0, false},
    {R::LIMIT_SOURCE,   "P05.12 speed limit source",           ParamNeed::INFO, 0, false},
    {R::ACCEL,          "P05.21 torque mode accel, ms",        ParamNeed::INFO, 0, false},
    {R::DECEL,          "P05.22 torque mode decel, ms",        ParamNeed::INFO, 0, false},
    {R::HOLD_TIME,      "P05.23 torque mode hold time, ms",    ParamNeed::INFO, 0, false},
    {R::STOP_MODE,      "P05.24 torque mode stop mode",        ParamNeed::INFO, 0, false},
    {R::WORK_MODE,      "P05.26 torque working mode",          ParamNeed::INFO, 0, false},
    {R::COMM_ADDRESS,   "P08.00 RS485 address",                ParamNeed::INFO, 0, false},
    {R::COMM_BAUD,      "P08.01 RS485 baud selection",         ParamNeed::INFO, 0, false},
    {R::COMM_FORMAT,    "P08.02 RS485 data format",            ParamNeed::INFO, 0, false},
};
constexpr uint8_t PARAM_COUNT = sizeof(PARAMS) / sizeof(PARAMS[0]);
// A wrong required setting: write the needed value (RAM) and save it, instead of refusing the drive
constexpr bool WRITE_SETTINGS = false;

enum SetupStep : uint8_t {
    S_ZERO_LIMITS,                       // both speed limits 0: a drive that powered up armed stops right away
    S_READ_IN1, S_READ_START, S_READ_FORCED,       // unarmed check: the stored run state
    S_DISARM_START, S_DISARM_IN1, S_DISARM_FORCED, // armed: off (RAM), saved at S_SAVE
    S_PARAMS,                            // S_PARAMS + 2i: read and print setting i, + 1: write it
};
constexpr uint8_t S_SAVE = S_PARAMS + 2 * PARAM_COUNT;   // armed or a setting written: one save
constexpr uint8_t S_COUNT = S_SAVE + 1;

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
int16_t storedIn1 = -1, storedStart = -1, storedForced = -1;
bool disarmOk = true;      // every disarm write acknowledged (else no save: it would store a half state)
ParamCheck settings;       // settings check at this connect

void reset() {
    in1 = limitFwd = limitRev = commStart = -1;
    accelLevel = accelSending = -1;
    accelFailures = 0;
    storedIn1 = storedStart = storedForced = -1;
    disarmOk = true;
    settings = ParamCheck();
}

bool armed() { return storedIn1 == 1 || storedStart == 1 || storedStart == 2 || storedForced == 1; }

// ---------------------------------------------------------------- lifecycle ----
Request probe(uint8_t) { return rd(R::STATUS, 4); }

Ident identify(const Request&) { return Ident::FOUND; }

Request setupRequest(uint8_t step) {
    if(step >= S_PARAMS && step < S_SAVE) return drive_param_request(PARAMS, S_PARAMS, step, WRITE_SETTINGS);
    switch(step) {
        case S_ZERO_LIMITS: return wr2(R::SPEED_LIMIT_FWD, 0, 0);
        case S_READ_IN1: return rd(R::IN1_LOGIC);
        case S_READ_START: return rd(R::COMM_START);
        case S_READ_FORCED: return rd(R::FORCED_ENABLE);
        case S_DISARM_START: return armed() ? wr(R::COMM_START, 0) : NO_REQUEST;
        case S_DISARM_IN1: return armed() ? wr(R::IN1_LOGIC, 0) : NO_REQUEST;
        case S_DISARM_FORCED: return storedForced == 1 ? wr(R::FORCED_ENABLE, 0) : NO_REQUEST;
        case S_SAVE: return disarmOk && (armed() || settings.written) ? wr(R::SAVE, 1) : NO_REQUEST;
        default: return NO_REQUEST;
    }
}

Step setupReply(uint8_t step, const Request&, Reply r) {
    if(step >= S_PARAMS && step < S_SAVE)
        return drive_param_reply("RT", PARAMS, PARAM_COUNT, S_PARAMS, step, r, WRITE_SETTINGS, settings, Step::go(S_SAVE));
    const int16_t value = r == Reply::OK ? (int16_t)lastRead[0] : -1;
    switch(step) {
        case S_ZERO_LIMITS:
            if(r != Reply::OK) return Step::fail(0);
            limitFwd = limitRev = 0;
            return Step::next();
        case S_READ_IN1: storedIn1 = value; return Step::next();
        case S_READ_START: storedStart = value; return Step::next();
        case S_READ_FORCED:
            storedForced = value;
            Serial.printf("RT unarmed check: P02.01 IN1 logic %d, P05.25 comm start %d, P01.02 forced enable %d "
                          "(need 0/0/0): %s\n", storedIn1, storedStart, storedForced,
                          armed() ? "ARMED, switching off and saving" : "ok");
            return Step::next();
        case S_DISARM_START:
        case S_DISARM_IN1:
        case S_DISARM_FORCED:
            if(r != Reply::OK) {
                disarmOk = false;
                Serial.println("RT: a switch-off write was refused: not saved");
            } else if(step == S_DISARM_START) commStart = 0;
            else if(step == S_DISARM_IN1) in1 = 0;
            return Step::next();
        case S_SAVE:
            Serial.printf("RT: saved to EEPROM (P12.00)%s\n", r == Reply::OK ? "" : " FAILED");
            return Step::next();
        default:
            return Step::next();
    }
}

void connected() {
    if(settings.restart) error = 8;   // a written setting needs a drive restart ("First use, reboot drive")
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
    S_COUNT, setupRequest, setupReply, connected,
    nullptr, nullptr, nextWrite, written, nextPoll, polled,
    off, nullptr, nullptr, 0, nullptr,   // no Drive reset: only its own run state is ever stored
};
