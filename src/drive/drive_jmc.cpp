// JMC servo drive (original SG98, JAND series) - torque mode with a speed limit, CiA402 control word.
//
// Ported from the original firmware (registers found by trial and error on real drives: keep
// them as they are without a test on a JMC), with these changes:
//  - finding the drive only reads; a drive that powers up servo-enabled (P06-00) or another
//    drive type is reported, not written to
//  - the setup is checked on every connect but only a value that differs is written (the
//    original wrote it once, on first use): a normal connect writes nothing
//  - 0x606C (actual speed) is read as the 32-bit value it is, with 2114 as fallback register
//  - control word goes 0x07 (switch on) before 0x0F (enable)
//  - the stop checks the torque register it actually writes
#include "drive.h"
#include "../main.h"
#include "../display.h"
#include "../pdata.h"

namespace {

// ---------------------------------------------------------------- register map ----
// Parameters at hex address 0x2GII = P0G-II (P05-10 = 0x2510), CiA402 objects at their index.
// 16 bit unless noted. [restart] = takes effect at the drive's next power-up.
namespace R {
constexpr uint16_t CONTROL_MODE     = 0x2101;  // P01-01  2 = torque                              [restart]
constexpr uint16_t TUNING_MODE      = 0x2102;  // P01-02  1 = semi-auto rigidity                 [restart]
constexpr uint16_t RIGIDITY         = 0x2103;  // P01-03  rigidity level = "Motor ramp" 0..12     [restart]
constexpr uint16_t STOP_METHODS     = 0x2120;  // P01-20  stop methods, 4 digits n.3210; .3 = forced (quick) stop  [restart]
constexpr uint16_t QUICKSTOP_TORQUE = 0x2121;  // P01-21  quick stop torque, %
constexpr uint16_t QUICKSTOP_TIME   = 0x2122;  // P01-22  quick stop decel time, ms (reference speed unknown)
constexpr uint16_t VFF_GAIN         = 0x2203;  // P02-03  velocity feed forward gain
constexpr uint16_t VFF_FILTER       = 0x2204;  // P02-04  velocity feed forward filter
constexpr uint16_t TORQUE_SOURCE    = 0x2500;  // P05-00  1 = digital: TORQUE_CMD
constexpr uint16_t SPEED_LIMIT_SRC  = 0x2501;  // P05-01  1 = digital: SPEED_LIMIT
constexpr uint16_t SPEED_LIMIT      = 0x2502;  // P05-02  speed limit, rpm (unsigned)
constexpr uint16_t TORQUE_CMD       = 0x2503;  // P05-03  torque command, % (signed: the sign is the direction)
constexpr uint16_t TORQUE_LIMIT_FWD = 0x2510;  // P05-10  forward torque limit, %
constexpr uint16_t TORQUE_LIMIT_REV = 0x2511;  // P05-11  reverse torque limit, % (negative)
constexpr uint16_t POWERUP_DI       = 0x2600;  // P06-00  power-up active DI functions; bit 0 = servo enable
constexpr uint16_t STORE            = 0x1010;  // CiA "store parameters", 2 words: "Save" = 0x6576 0x6173
constexpr uint16_t CONTROL_WORD     = 0x6040;  // CiA402 control word, see CW_*
constexpr uint16_t MODE             = 0x6060;  // CiA402 mode of operation (3 = speed), "Reset default" only
constexpr uint16_t STATUS_WORD      = 0x6041;  // CiA402 status word
constexpr uint16_t SPEED_ACTUAL     = 0x606C;  // CiA402 actual speed, rpm, I32 (2 words)
constexpr uint16_t SPEED_MONITOR    = 2114;    // d-monitor actual speed, rpm, I16: fallback (silent on some drives)
constexpr uint16_t TORQUE_ACTUAL    = 0x6077;  // CiA402 actual torque, 0.1 %
}
constexpr uint16_t SAVE_HI = 0x6576, SAVE_LO = 0x6173;
// Control word values as the original firmware uses them
constexpr int16_t CW_LOWEST_POWER = 0;     // sleep
constexpr int16_t CW_CONNECT = 1;          // at connect ("disable voltage": servo stays off)
constexpr int16_t CW_SERVO_OFF = 3;        // stopped
constexpr int16_t CW_SWITCH_ON = 0x07;     // before enable
constexpr int16_t CW_ENABLE = 0x0F;        // running

constexpr int16_t MAX_RPM = 2000;          // the backend's maxRpm
// Quick stop (control word 3) on a ramp: P01-20 digit 3 = 2 "decelerate by P01-22". P01-22 is "ms"
// with no reference speed in the manual (absolute, per 1000 rpm, or from rated speed): 300 is at
// most 100 ms per 1000 rpm under each reading (rated speed up to 3000 rpm). tool-jmc-tune-v1 measures
// the real decel and prints the P01-22 for 100 ms per 1000 rpm: put that here.
constexpr int16_t QUICKSTOP_MS = 300;
constexpr uint16_t STOP_DIGIT3_RAMP = 0x2000;   // n.2xxx: digit .3 = highest nibble (panel shows n.3210)
// NVS: the quick-stop settings were written to a drive that doesn't answer reads of them (so they
// aren't rewritten - and stored - at every connect). Cleared when the drive type changes.
constexpr const char* FLAG_QSTOP = JMC_QSTOP_FLAG;
constexpr uint8_t RPM_MAX_MISSES = 3;      // unanswered / refused rpm reads before trying the other register
constexpr uint8_t RAMP_MAX_FAILURES = 3;   // rigidity write refused this often: stop trying until reconnect
constexpr const char* FLAG_P0600 = JMC_P0600_FLAG;   // NVS: P06-00 checked once (read, or not readable)

// ---------------------------------------------------------------- drive reset ----
// Advanced > Drive reset: settings the setup changes whose grinder-factory value is known, back to
// that value. Only P01-01 is known (the original firmware's "Reset default" relied on it): the SG98
// drive comes in speed mode. It must be stored, so the "Save" word goes on first (normally it is
// off, see "Saving" below) and stays on: storing may only happen at power-off. The next connect
// with this controller finds P01-01 different and sets the drive up again. The other setup
// registers (P01-02/03/21, P02-03/04, P05-00..03/10/11) keep the values this firmware wrote: their
// grinder-factory values are unknown, and a manual default may not be what the grinder shipped with.
constexpr DriveDefault DEFAULTS[] = {
    {R::STORE,        2, {SAVE_HI, SAVE_LO}, true, "0x1010 Save on (to store)"},
    {R::CONTROL_MODE, 1, {1},                true, "P01-01 control mode"},
};

// ---------------------------------------------------------------- setup ----
// Saving (TEST BRANCH test/jmc-save-clear). While the 0x1010 "Save" word is set, the drive stores
// every parameter write in its EEPROM: the original firmware left it set for good, so every grind
// (speed limit, torque command, twice each) wore the EEPROM. Now:
//  - the setup is read back and only a value that differs is written (as before)
//  - a setting that must survive a drive restart (store = true: the [restart] ones, the command
//    sources, and the "safe" zeros for speed limit and torque command the drive powers up with) is
//    written with "Save" on: it goes on before the first such write and stays on for the rest of
//    this session (storing may only happen at power-off, so it is not cleared right away)
//  - the other settings are written in RAM at every connect where they differ; nothing stores them
//  - a connect that has nothing to store clears the "Save" word (0x1010 = 0, 0): on the second boot
//    after storing, the setup reads back right and everything from then on is RAM only
//  - "Motor ramp" changed in the menu (P01-03, [restart]): "Save" on before it is written
// The "Save" word is no longer a first-use marker: the read-back decides what is written.
// once = true: not known to be readable. A silent read-back is taken as "written before" once the
// NVS flag says so (otherwise it would be stored again at every connect, and Save never cleared).
struct Setting { uint16_t reg; bool restart; bool store; bool once; };
constexpr Setting SETUP_REGS[] = {
    {R::CONTROL_MODE, true, true}, {R::TUNING_MODE, true, true}, {R::RIGIDITY, true, true},
    {R::STOP_METHODS, true, true, true}, {R::QUICKSTOP_TIME, false, true, true},
    {R::QUICKSTOP_TORQUE, false, false}, {R::VFF_GAIN, false, false}, {R::VFF_FILTER, false, false},
    {R::TORQUE_SOURCE, false, true}, {R::SPEED_LIMIT_SRC, false, true},
    {R::SPEED_LIMIT, false, true}, {R::TORQUE_CMD, false, true},
    {R::TORQUE_LIMIT_FWD, false, false}, {R::TORQUE_LIMIT_REV, false, false},
};
constexpr uint8_t SETUP_REG_COUNT = sizeof(SETUP_REGS) / sizeof(SETUP_REGS[0]);

int32_t stopMethodsRead = -1;   // P01-20 as read at this connect (its other digits are kept), -1 = not read
int16_t ramp() { return Menu4[SETMOTORRAMP].value; }
int16_t torque() { return drive_torque_limit(1); }

int16_t setupValue(uint16_t reg) {
    switch(reg) {
        case R::CONTROL_MODE: return 2;         // torque
        case R::TUNING_MODE: return 1;          // semi-auto
        case R::RIGIDITY: return ramp();
        case R::STOP_METHODS: return (int16_t)((stopMethodsRead >= 0 ? (stopMethodsRead & 0x0FFF) : 0) | STOP_DIGIT3_RAMP);
        case R::QUICKSTOP_TIME: return QUICKSTOP_MS;
        case R::QUICKSTOP_TORQUE: return 30;
        case R::VFF_GAIN: return 0;
        case R::VFF_FILTER: return 2000;
        case R::TORQUE_SOURCE: return 1;
        case R::SPEED_LIMIT_SRC: return 1;
        case R::SPEED_LIMIT: return 0;
        case R::TORQUE_CMD: return 0;
        case R::TORQUE_LIMIT_FWD: return torque();
        case R::TORQUE_LIMIT_REV: return -torque();
        default: return 0;
    }
}

enum SetupStep : uint8_t {
    S_ID_LIMIT_FWD,                                  // identity, reads only: an RT answers every register
    S_ID_LIMIT_REV,                                  // with 0, a JMC's torque limits never are (see below)
    S_ARMED_CHECK,                                   // P06-00, once ever (FLAG_P0600)
    S_CONTROL_WORD,                                  // CW_CONNECT
    S_SAVE_READ,                                     // "Save" word on or off now?
    S_SETUP,                                         // S_SETUP + 2i: read setting i, + 1: write it if it differs
                                                     // (a store setting: "Save" on first, then the step again)
    S_SAVE_CLEAR = S_SETUP + 2 * SETUP_REG_COUNT,    // nothing stored at this connect: "Save" off
    S_RPM_REG,                                       // which rpm register answers -> connected
    S_ARMED_TORQUE,                                  // armed at power-up: torque 0, speed 0, control word, error 10
    S_ARMED_SPEED,
    S_ARMED_CW,
    S_COUNT
};

// ---------------------------------------------------------------- state ----
// What the drive has (as acknowledged), -1 = unknown
int16_t cw = -1;           // CONTROL_WORD
int16_t rigidity = -1;     // RIGIDITY
int16_t speedLimit = -1;   // SPEED_LIMIT
int16_t torqueCmd = -1;    // TORQUE_CMD
int16_t limitFwd = -1;     // TORQUE_LIMIT_FWD
int16_t limitRev = -1;     // TORQUE_LIMIT_REV
uint8_t rampFailures = 0;
enum class Save : uint8_t { UNKNOWN, ON, OFF };
Save save = Save::UNKNOWN;    // the 0x1010 "Save" word as read / last written
bool storedNow = false;       // a store setting was written at this connect: "Save" stays on
// Plain report on serial for the EEPROM test (TEST BRANCH): what a connect found, what a run wrote
Save saveAtBoot = Save::UNKNOWN;
uint8_t storedCount = 0;      // settings stored at this connect
int32_t bootSpeedLimit = -1, bootTorqueCmd = -1;   // P05-02 / P05-03 as the drive powered up (-1 = not read)
uint8_t runWrites = 0;        // writes since the run started (start + stop)
bool runReported = true;
bool restartNeeded = false;   // a [restart] setting was written at this connect
bool fwdLimitZero = false;    // S_ID_LIMIT_FWD read 0
uint16_t rpmReg = R::SPEED_ACTUAL;
uint8_t rpmMisses = 0;
uint8_t pollStep = 0;

void reset() {
    cw = rigidity = speedLimit = torqueCmd = limitFwd = limitRev = -1;
    rampFailures = 0;
    stopMethodsRead = -1;
    save = saveAtBoot = Save::UNKNOWN;
    storedNow = false;
    storedCount = 0;
    bootSpeedLimit = bootTorqueCmd = -1;
    runWrites = 0;
    runReported = true;
    restartNeeded = false;
    fwdLimitZero = false;
    rpmReg = R::SPEED_ACTUAL;
    rpmMisses = 0;
    pollStep = 0;
}

uint16_t rpmRegCount(uint16_t reg) { return reg == R::SPEED_ACTUAL ? 2 : 1; }

// The rpm register gave no (valid) answer: after a few in a row, try the other one
void rpmMiss() {
    if(++rpmMisses >= RPM_MAX_MISSES) {
        rpmReg = rpmReg == R::SPEED_ACTUAL ? R::SPEED_MONITOR : R::SPEED_ACTUAL;
        rpmMisses = 0;
        DBG("JMC: rpm register -> %u\n", rpmReg);
    }
}

// ---------------------------------------------------------------- lifecycle ----
// FIND: the status word (always answers on a working JMC: the run reads it all the time). No longer
// the "Save" word: that is off on a drive set up by this firmware.
Request probe(uint8_t) {
    return rd(R::STATUS_WORD);
}

Ident identify(const Request&) { return Ident::FOUND; }

Request setupRequest(uint8_t step) {
    if(step >= S_SETUP && step < S_SAVE_CLEAR) {
        const Setting& s = SETUP_REGS[(step - S_SETUP) / 2];
        if((step - S_SETUP) % 2 == 0) return rd(s.reg);
        if(s.store && save != Save::ON) return wr2(R::STORE, SAVE_HI, SAVE_LO);   // then this step again
        return wr(s.reg, setupValue(s.reg));
    }
    switch(step) {
        case S_ID_LIMIT_FWD: return rd(R::TORQUE_LIMIT_FWD);
        case S_ID_LIMIT_REV: return rd(R::TORQUE_LIMIT_REV);
        case S_ARMED_CHECK: return pdata_get_flag(FLAG_P0600) ? NO_REQUEST : rd(R::POWERUP_DI);
        case S_CONTROL_WORD: return wr(R::CONTROL_WORD, CW_CONNECT);
        case S_SAVE_READ: return rd(R::STORE, 2);
        case S_SAVE_CLEAR: return storedNow || save == Save::OFF ? NO_REQUEST : wr2(R::STORE, 0, 0);
        case S_RPM_REG: return rd(R::SPEED_ACTUAL, 2);
        case S_ARMED_TORQUE: return wr(R::TORQUE_CMD, 0);
        case S_ARMED_SPEED: return wr(R::SPEED_LIMIT, 0);
        case S_ARMED_CW: return wr(R::CONTROL_WORD, CW_CONNECT);
        default: return NO_REQUEST;
    }
}

Step setupReply(uint8_t step, const Request& q, Reply r) {
    if(step >= S_SETUP && step < S_SAVE_CLEAR) {
        const Setting& s = SETUP_REGS[(step - S_SETUP) / 2];
        if((step - S_SETUP) % 2 == 0) {   // read back: equal = nothing to write. Signed values compare as the 16-bit word.
            if(s.reg == R::STOP_METHODS) stopMethodsRead = r == Reply::OK ? lastRead[0] : -1;
            if(s.reg == R::SPEED_LIMIT && r == Reply::OK) bootSpeedLimit = (int16_t)lastRead[0];
            if(s.reg == R::TORQUE_CMD && r == Reply::OK) bootTorqueCmd = (int16_t)lastRead[0];
            if(s.once && r == Reply::NONE && pdata_get_flag(FLAG_QSTOP)) return Step::go(step + 2);   // written before
            return r == Reply::OK && lastRead[0] == (uint16_t)setupValue(s.reg) ? Step::go(step + 2) : Step::next();
        }
        if(r != Reply::OK) return Step::fail(7);   // "could not write all drive parameters"
        if(q.reg == R::STORE) {
            save = Save::ON;
            Serial.println("JMC: Save word on (storing settings at this connect; cleared at a later connect)");
            return Step::go(step);   // now the setting itself
        }
        Serial.printf("JMC setup: 0x%04X = %d written%s\n", q.reg, q.v1, s.store ? " (stored)" : " (RAM)");
        if(s.store) { storedNow = true; storedCount++; }
        if(s.restart) restartNeeded = true;
        if(s.once) pdata_set_flag(FLAG_QSTOP, 1);
        return Step::next();
    }
    switch(step) {
        // Wrong drive type: an RT (and so the probe) answers every register it doesn't have with 0 and
        // acknowledges writes without keeping them, so it looks like a JMC. P05-10 / P05-11 are 200 / -200
        // from the factory and this firmware writes the torque setting (1..300 %) there, never 0: both
        // reading exactly 0 is not a usable JMC. Silent or refused counts as "JMC" (as before this check).
        case S_ID_LIMIT_FWD:
            fwdLimitZero = r == Reply::OK && lastRead[0] == 0;
            return Step::next();
        case S_ID_LIMIT_REV:
            if(fwdLimitZero && r == Reply::OK && lastRead[0] == 0) {
                Serial.println("JMC: torque limits P05-10 / P05-11 read 0: not a JMC (an RT?), nothing written");
                return Step::fail(9);   // "Wrong drive type selected?"
            }
            return Step::next();
        case S_ARMED_CHECK:
            // Armed at power-up: never run (or save) on top of that. Checked until it reads clear,
            // then never again: not readable (silent) counts as checked too.
            if(r == Reply::OK && (lastRead[0] & 0x0001)) {
                Serial.println("JMC drive enables itself at power-up (P06-00 bit 0): set P06-00 to 0 on the drive");
                return Step::go(S_ARMED_TORQUE);
            }
            pdata_set_flag(FLAG_P0600, 1);
            return Step::next();
        case S_CONTROL_WORD:
            if(r != Reply::OK) return Step::fail(0);
            cw = CW_CONNECT;
            return Step::next();
        case S_SAVE_READ:   // not readable: unknown (switched on before storing, cleared otherwise)
            if(r == Reply::OK && lastRead[0] == SAVE_HI && lastRead[1] == SAVE_LO) save = Save::ON;
            else if(r == Reply::OK && lastRead[0] == 0 && lastRead[1] == 0) save = Save::OFF;
            else save = Save::UNKNOWN;
            saveAtBoot = save;
            Serial.printf("JMC: Save word %s\n", save == Save::ON ? "on" : save == Save::OFF ? "off" : "unknown");
            return Step::next();
        case S_SAVE_CLEAR:   // not acknowledged: tried again at the next connect, nothing else depends on it
            if(r == Reply::OK) save = Save::OFF;
            Serial.printf("JMC: Save word cleared: %s\n", r == Reply::OK ? "ok (writes are RAM only now)" : "no answer");
            return Step::next();
        case S_RPM_REG:
            // Success is a valid answer, not "!= 0xFFFF": that is also the high word of a small
            // negative 0x606C value (standstill jitter), which used to pick the silent 2114.
            rpmReg = r == Reply::OK ? R::SPEED_ACTUAL : R::SPEED_MONITOR;
            return Step::done();
        case S_ARMED_TORQUE:
        case S_ARMED_SPEED:
            return Step::next();
        case S_ARMED_CW:
            return Step::fail(10);   // "drive setup check failed"
        default:
            return Step::next();
    }
}

void connected() {
    rigidity = ramp();   // the setup made sure of these
    speedLimit = 0;
    torqueCmd = 0;
    limitFwd = torque();
    limitRev = -torque();
    if(restartNeeded) error = 8;   // first use / changed: the drive must be restarted
    auto saveName = [](Save v) { return v == Save::ON ? "ON" : v == Save::OFF ? "OFF" : "UNREADABLE"; };
    Serial.printf("JMC EEPROM test: connected, found the Save word %s. Settings stored now: %u. Save word now: %s%s\n",
                  saveName(saveAtBoot), storedCount, saveName(save),
                  save == Save::OFF ? " (grinding writes go to RAM only)" : " (cleared at the next connect)");
    if(bootSpeedLimit >= 0 && bootTorqueCmd >= 0)   // while stopped these hold the grind values, in RAM
        Serial.printf("JMC EEPROM test: the drive powered up with speed limit %ld, torque command %ld: %s\n",
                      (long)bootSpeedLimit, (long)bootTorqueCmd,
                      bootSpeedLimit == 0 && bootTorqueCmd == 0 ? "0 / 0, grinding was not stored (good)"
                                                                : "NOT 0: these were stored");
    if(restartNeeded) Serial.println("JMC EEPROM test: restart the drive now: grinder off, wait 15-20 s, on");
}

// A new run: the enable sequence again. Speed limit and torque command are what the drive has
// (acknowledged): already loaded while stopped, the start is the control word only.
void runStart() {
    cw = -1;
    pollStep = 0;
    runWrites = 0;
    runReported = false;
}

// Start / stop by the control word (TEST BRANCH test/jmc-save-clear):
//  - stop = control word 3 only. In CiA402 that is "quick stop" (bit 2 low), not just servo off: the
//    drive brakes the way its forced-stop setting says: P01-20 digit 3 = 2, the P01-22 ramp (setup).
//    Torque command 0 on its own never braked (the motor coasted).
//  - while stopped the next normal start is loaded: speed limit = the grind rpm (setRPM), torque
//    command = the torque setting in the normal direction. A start at that rpm is then 7 + 0x0F only.
//  - only while the "Save" word is known off (RAM only): with Save on (or unknown) anything written
//    may be stored, and the drive must power up with speed limit 0 and torque command 0. Then the
//    stop zeroes both, as before, also before "Save" goes on for a Motor ramp change.
Request nextWrite(int16_t rpm) {
    const int16_t t = torque();
    if(rpm == 0) {
        if(cw != CW_SERVO_OFF) return wr(R::CONTROL_WORD, CW_SERVO_OFF);   // first: the stop itself
        // Settings changed in the menu (only while stopped)
        const bool rampChange = rigidity != ramp() && rampFailures < RAMP_MAX_FAILURES && (state == IDLE || state == IDLE_GBW);
        const bool mayStore = save != Save::OFF || rampChange;
        if(mayStore) {   // only the safe zeros may end up stored
            if(torqueCmd != 0) return wr(R::TORQUE_CMD, 0);
            if(speedLimit != 0) return wr(R::SPEED_LIMIT, 0);
        }
        if(rampChange)   // [restart]: stored
            return save == Save::ON ? wr(R::RIGIDITY, ramp()) : wr2(R::STORE, SAVE_HI, SAVE_LO);
        if(limitFwd != t) return wr(R::TORQUE_LIMIT_FWD, t);
        if(limitRev != -t) return wr(R::TORQUE_LIMIT_REV, -t);
        if(!mayStore) {   // load the next normal start
            const int16_t speed = min<int16_t>(abs(setRPM), MAX_RPM);
            const int16_t cmd = drive_direction() > 0 ? t : -t;
            if(speedLimit != speed) return wr(R::SPEED_LIMIT, speed);
            if(torqueCmd != cmd) return wr(R::TORQUE_CMD, cmd);
        }
        return NO_REQUEST;
    }
    // Running (forward > 0, reverse < 0): speed limit and torque command (with the direction's sign)
    // first, the enable last - a loaded start skips straight to it.
    const int16_t speed = abs(rpm);
    const int16_t cmd = rpm > 0 ? t : -t;
    if(speedLimit != speed) return wr(R::SPEED_LIMIT, speed);
    if(torqueCmd != cmd) return wr(R::TORQUE_CMD, cmd);
    if(cw != CW_SWITCH_ON && cw != CW_ENABLE) return wr(R::CONTROL_WORD, CW_SWITCH_ON);
    if(cw == CW_SWITCH_ON) return wr(R::CONTROL_WORD, CW_ENABLE);
    return NO_REQUEST;
}

void written(const Request& q, Reply r) {
    if(r != Reply::OK) {
        if((q.reg == R::RIGIDITY || q.reg == R::STORE) && ++rampFailures >= RAMP_MAX_FAILURES)
            Serial.println("JMC drive refuses P01-03 (motor ramp) or the Save word: left as it is");
        return;
    }
    if(q.reg == R::STORE) {   // "Save" on for a [restart] setting, stays on until a later connect clears it
        save = Save::ON;
        Serial.println("JMC: Save word on (motor ramp changed)");
        return;
    }
    pollStep = 0;   // as the original: after a write, telemetry starts over with the status word
    runWrites++;
    if(q.reg == R::CONTROL_WORD && q.v1 == CW_SERVO_OFF && !runReported) {   // the stop of a run
        runReported = true;
        Serial.printf("JMC EEPROM test: run stopped. %u writes for start + stop. Save word %s\n", runWrites,
                      save == Save::OFF ? "OFF: nothing stored" : "ON/unknown: these were stored");
    }
    switch(q.reg) {
        case R::CONTROL_WORD: cw = q.v1; break;
        case R::RIGIDITY: rigidity = q.v1; error = 107; break;   // "Motor ramp" changed: restart the drive
        case R::SPEED_LIMIT: speedLimit = q.v1; break;
        case R::TORQUE_CMD: torqueCmd = q.v1; break;
        case R::TORQUE_LIMIT_FWD: limitFwd = q.v1; break;
        case R::TORQUE_LIMIT_REV: limitRev = q.v1; break;
        default: break;
    }
}

// Telemetry: status word, then rpm and torque in turn (4 each)
Request nextPoll() {
    const uint8_t s = pollStep;
    pollStep = (pollStep + 1) % 9;
    if(s == 0) return rd(R::STATUS_WORD);
    return s % 2 == 1 ? rd(rpmReg, rpmRegCount(rpmReg)) : rd(R::TORQUE_ACTUAL);
}

SYSTEM_STATUS statusFromWord(uint16_t w) {
    switch(w & 0x006F) {   // CiA402 state: bits 0,1,2,3,5,6
        case 0x0000: case 0x0021: return MOTOR_NOT_READY;   // switch on disabled / ready to switch on
        case 0x0023: return MOTOR_READY;                     // switched on
        case 0x0027: return MOTOR_ENABLED;                   // operation enabled
        case 0x0008: case 0x000F: case 0x0007: return MOTOR_FAULT;   // fault / fault reaction / quick stop
        default: return MOTOR_INVALID;
    }
}

uint8_t polled(const Request& q, Reply r) {
    const bool rpmRead = q.reg == R::SPEED_ACTUAL || q.reg == R::SPEED_MONITOR;
    if(r != Reply::OK) {
        if(rpmRead) rpmMiss();                       // register not supported here (or silent)
        else if(r == Reply::EXCEPTION) error = 3;    // a refused read: show it
        return 0;
    }
    if(rpmRead) {
        int16_t rpm = (int16_t)lastRead[0];
        if(q.reg == R::SPEED_ACTUAL) {   // I32
            const int32_t raw = (int32_t)(((uint32_t)lastRead[0] << 16) | lastRead[1]);
            rpm = (int16_t)constrain(raw, (int32_t)INT16_MIN, (int32_t)INT16_MAX);
        }
        motor_currentRPM = drive_to_user(rpm);
        rpmMisses = 0;
        disp_updateRequired = true;
    } else if(q.reg == R::TORQUE_ACTUAL) {
        motor_currentTorque = drive_to_user((int16_t)lastRead[0]);
        newData = true;
    } else if(q.reg == R::STATUS_WORD) {
        const SYSTEM_STATUS s = statusFromWord(lastRead[0]);
        if(s != currentStatus) disp_updateRequired = true;
        currentStatus = s;
    }
    return 0;
}

// ---------------------------------------------------------------- blocking ----
bool off() {
    for(int i = 0; i < 10; i++) {
        if(writeConfirm(R::CONTROL_WORD, CW_SERVO_OFF)) {
            cw = CW_SERVO_OFF;
            return true;
        }
        delay(200);
    }
    return false;
}

void sleep() {
    if(!off()) return;
    for(int i = 0; i < 10; i++) {
        delay(200);
        if(writeConfirm(R::CONTROL_WORD, CW_LOWEST_POWER)) { cw = CW_LOWEST_POWER; return; }
    }
}

}

const DriveBackend DRIVE_BACKEND_JMC = {
    "JMC",
    // baud, framing, reply timeout, min gap after reply, idle poll, run poll (ms)
    {9600, SERIAL_8N1, 200, 10, 400, 40},
    MAX_RPM,
    1,      // torque limit in %
    10,     // 0x6077 is in 0.1 %
    true,   // rigidity level via "Motor ramp"
    false,
    1,
    530,    // GbW start: 98 mm burrs: ~0.53 g/rev at 800 rpm (measured on an RT SG98)
    4500,
    // lifecycle
    false,  // tolerant: lost only after DISCONNECTED_AFTER without any answer
    0,
    reset,
    probe, identify,
    S_COUNT, setupRequest, setupReply, connected,
    nullptr, runStart, nextWrite, written, nextPoll, polled,
    off, sleep, DEFAULTS, sizeof(DEFAULTS) / sizeof(DEFAULTS[0]), nullptr,
};
