#include "drive.h"
#include "../main.h"
#include "../pdata.h"
#include "../display.h"
#include "../io.h"

int16_t motor_setRPM = 0;
int16_t motor_currentRPM = 0;
int16_t motor_currentTorque = 0;
CalPoint calTable[CAL_STEPS] = {};
uint16_t currentCal = 0;
COMM_STATUS commStatus = COMM_DISCONNECTED;
SYSTEM_STATUS currentStatus = MOTOR_NOT_CONNECTED;

namespace {
const DriveBackend* const DRIVES[DRIVE_TYPE_COUNT] = {
    &DRIVE_BACKEND_TSE,   // DRIVE_TSE
    &DRIVE_BACKEND_JMC,   // DRIVE_JMC
    &DRIVE_BACKEND_RT,    // DRIVE_RT
};

DriveType activeType = DRIVE_TSE;
const DriveBackend* active = &DRIVE_BACKEND_TSE;

constexpr uint32_t STALL_GRACE_MS = 1000;  // ignore high torque at standstill while starting up
constexpr int16_t MAX_COMM_BACKLOG = 25;   // requests without reply before "packet loss"

// Shared safety checks, same thresholds as the original firmware.
void safetyChecks() {
    static uint32_t runStartedAt = 0;
    static bool wasRunning = false;
    const bool running = motor_setRPM != 0;
    if(running && !wasRunning) runStartedAt = millis();
    wasRunning = running;

    // Unstable connection
    if(commStatus == COMM_CONNECTED && commCounter > MAX_COMM_BACKLOG) {
        commCounter = 0;
        abort_run(4);
    }

    // Motor stall: high torque but not turning
    if(running && millis() - runStartedAt > STALL_GRACE_MS &&
       drive_torque_percent() > 90 && abs(motor_currentRPM) < rpm_scalar) {
        abort_run(6);
    }
}
}

// ---------------------------------------------------------------- connection engine ----
// The lifecycle described at the top of drive.h. One request on the bus at a time; the main loop
// never waits for an answer here (only off / sleep / reset block).
namespace {
enum Phase : uint8_t { FIND, SETUP, RUN };
enum Purpose : uint8_t { IDLE_BUS, PROBE, SETUP_STEP, WRITE, POLL };   // what the request on the bus is for

constexpr uint8_t WRONG_TYPE_AFTER = 3;   // probes answered with an error frame in a row: another drive type

Phase phase = FIND;
Purpose purpose = IDLE_BUS;
Request pending;               // the request on the bus
uint8_t probeAttempt = 0;
uint8_t probeExceptions = 0;
uint8_t setupStep = 0;
bool everConnected = false;
uint32_t retryAt = 0;          // FIND: no probe before this
uint32_t lastProbeAt = 0;
uint32_t lastReplyAt = 0;      // RUN: last answer of any kind (also an error frame)
uint32_t lastPollAt = 0;
int16_t lastRpm = 0;

bool send(const Request& q, Purpose p) {
    bool sent = false;
    switch(q.op) {
        case Request::READ: sent = readRegister(q.reg, q.count); break;
        case Request::WRITE: sent = writeSingleRegister(q.reg, (uint16_t)q.v1); break;
        case Request::WRITE2: sent = writeMultipleRegisters(q.reg, 2, (uint16_t)q.v1, (uint16_t)q.v2); break;
        default: break;
    }
    if(sent) {
        pending = q;
        purpose = p;
    }
    return sent;
}

// What receive() returned, for the request on the bus: OK only for exactly its answer
Reply classify(int16_t received) {
    if(received == MODBUS_EXCEPTION) return Reply::EXCEPTION;
    if(received != (int16_t)pending.reg) return Reply::NONE;
    switch(pending.op) {
        case Request::READ: return lastRequestType == 100 + pending.count ? Reply::OK : Reply::NONE;
        case Request::WRITE: return lastRequestType == 0 ? Reply::OK : Reply::NONE;
        case Request::WRITE2: return lastRequestType == 202 ? Reply::OK : Reply::NONE;
        default: return Reply::NONE;
    }
}

void startFind(uint32_t delayMs) {
    phase = FIND;
    purpose = IDLE_BUS;
    probeAttempt = 0;
    setupStep = 0;
    commStatus = COMM_DISCONNECTED;
    currentStatus = MOTOR_NOT_CONNECTED;
    motor_currentRPM = 0;
    motor_currentTorque = 0;
    retryAt = millis() + delayMs;
    lastRpm = 0;
    active->reset();
    disp_updateRequired = true;
}

// Link lost, or the setup failed: stop whatever runs, show why, look for the drive again
void linkLost(uint8_t code) {
    if(code == LINK_LOST) code = everConnected ? 2 : (millis() > DISCONNECTED_AFTER ? 1 : 0);
    if(active->lost && phase != FIND) active->lost();   // best effort, the drive may be gone
    DBG("drive: link lost (error %u)\n", code);
    abort_run(code);
    startFind(RECONNECT_INTERVAL);
}

void wrongType() {
    if(error != 9) {
        error = 9;   // "Wrong drive type selected?" - keeps looking, nothing is written
        disp_updateRequired = true;
    }
}

void connected() {
    phase = RUN;
    commStatus = COMM_CONNECTED;
    currentStatus = MOTOR_NOT_READY;
    everConnected = true;
    probeExceptions = 0;
    if(error == 1 || error == 2 || error == 9 || error == 10) error = 0;
    commCounter = 0;
    lastReplyAt = millis();
    lastPollAt = millis() - 60000;   // telemetry right away
    lastRpm = 0;
    if(active->connected) active->connected();
    disp_updateRequired = true;
    DBG("drive: %s connected\n", active->name);
}

void applyStep(const Step& s) {
    switch(s.kind) {
        case Step::NEXT: setupStep++; break;
        case Step::GOTO: setupStep = s.value; break;
        case Step::DONE: connected(); return;
        case Step::FAIL: linkLost(s.value); return;
    }
    if(setupStep >= active->setupSteps) connected();
}

#ifdef DEBUG
// Debug builds: every request and answer while finding and setting up a drive, values included.
// Shows what a drive of another type answers (e.g. an RT to the JMC registers).
void logReply(const char* what, const Request& q, Reply r) {
    static const char* const OPS[] = {"-", "rd", "wr", "wr2"};
    char line[160];
    int n = snprintf(line, sizeof(line), "drive %s: %s %u (0x%04X)", what, OPS[q.op], q.reg, q.reg);
    auto add = [&](const char* fmt, auto... v) {
        if(n >= 0 && n < (int)sizeof(line)) n += snprintf(line + n, sizeof(line) - n, fmt, v...);
    };
    if(q.op == Request::READ) add(" x%u", q.count);
    if(q.op == Request::WRITE || q.op == Request::WRITE2) add(" = %d", q.v1);
    if(q.op == Request::WRITE2) add(", %d", q.v2);
    if(r == Reply::NONE) add(" -> no answer");
    else if(r == Reply::EXCEPTION) add(" -> error frame, code %u", errorCode);
    else if(q.op != Request::READ) add(" -> ack");
    else {
        add(" ->");
        for(uint8_t i = 0; i < q.count; i++) add(" 0x%04X (%d)", lastRead[i], (int16_t)lastRead[i]);
    }
    Serial.printf("%s\n", line);
}
#endif

// The request on the bus ended with r
void answered(Reply r) {
    const Request q = pending;
    const Purpose p = purpose;
    purpose = IDLE_BUS;
    const DriveBackend& d = *active;
    if(r != Reply::NONE) lastReplyAt = millis();
    if(r == Reply::EXCEPTION && d.strict) error = 3;
#ifdef DEBUG
    if(p == PROBE || p == SETUP_STEP) logReply(p == PROBE ? "probe" : "setup", q, r);
#endif   // shown unless the link loss reports 1 / 2

    switch(p) {
        case PROBE:
            if(r == Reply::OK) {
                probeExceptions = 0;
                const Ident id = d.identify(q);
                if(id == Ident::FOUND) {
                    phase = SETUP;
                    setupStep = 0;
                } else if(id == Ident::WRONG_TYPE) wrongType();
            } else if(r == Reply::EXCEPTION) {
                // Something answers, but not to this drive's registers
                if(++probeExceptions >= WRONG_TYPE_AFTER) wrongType();
            }
            break;
        case SETUP_STEP:
            applyStep(d.setupReply(setupStep, q, r));
            break;
        case WRITE:
            d.written(q, r);
            if(r == Reply::EXCEPTION) error = 3;   // a refused write: show it
            if(r != Reply::OK && d.strict) linkLost(LINK_LOST);
            break;
        case POLL: {
            const uint8_t err = d.polled(q, r);
            if(err) linkLost(err);
            else if(r != Reply::OK && d.strict) linkLost(LINK_LOST);
            break;
        }
        default: break;
    }
}

// Before a blocking call: let the request on the bus end. Its answer is not waited for: a
// write counts as not done (NONE), a poll is dropped.
void quiet() {
    if(purpose == IDLE_BUS) return;
    modbus_wait_idle();
    const Request q = pending;
    const Purpose p = purpose;
    purpose = IDLE_BUS;
    if(p == WRITE) active->written(q, Reply::NONE);
}
}

void motor_init(DriveType type) {
    if(type >= DRIVE_TYPE_COUNT) type = DRIVE_TSE;
    activeType = type;
    active = DRIVES[type];
    motor_setRPM = 0;
    currentCal = 0;
    everConnected = false;
    probeExceptions = 0;
    // RS485 lines swapped (Advanced, V2 board + TSE only): RX/TX inverted. Any other drive: normal lines,
    // whatever the setting says (it is kept for when the TSE is selected again).
    modbus_set_lines_swapped(drive_link_swap_supported(type) && Menu4[RS485_LINES].value == 1);
    modbus_init(active->bus);
    startFind(0);
    DBG("drive: %s, %lu baud\n", active->name, (unsigned long)active->bus.baud);
}

bool drive_running_state() {
    return state == GRINDING || state == PURGING || state == GRINDING_GBW || state == CALIBRATING;
}

bool do_comm() {
    safetyChecks();
    const DriveBackend& d = *active;
    const uint32_t now = millis();
    newData = false;

    if(phase != RUN) {
        motor_setRPM = 0;   // nothing runs before the drive is found and set up
        if(!everConnected && now > DISCONNECTED_AFTER && error == 0) {   // never connected
            error = 1;
            disp_updateRequired = true;
        }
    } else if(now - lastReplyAt > DISCONNECTED_AFTER) {   // nothing heard for too long
        linkLost(2);
        return false;
    }

    int16_t rpm = 0;
    if(phase == RUN) {
        if(d.mayRun && !d.mayRun()) motor_setRPM = 0;
        rpm = drive_command_rpm();
        if(rpm != 0 && lastRpm == 0 && d.runStart) d.runStart();
        // A run that ends needs nothing special: at 0 rpm the stop writes come before anything
        // else (nextWrite before telemetry) and repeat until the drive acknowledges them.
        lastRpm = rpm;
    }

    // An answer to wait for
    if(purpose != IDLE_BUS) {
        const int16_t received = receive();
        if(received == 0 && modbus_busy()) return false;
        const Reply r = classify(received);
        answered(r);
        return r != Reply::NONE;
    }

    // Ask the drive description for its next request only when it can go out right away (its
    // poll rotation advances when asked)
    if(!modbus_ready()) return false;

    switch(phase) {
        case FIND:
            if((int32_t)(now - retryAt) < 0) return false;
            if(probeAttempt > 0 && now - lastProbeAt < RECONNECT_INTERVAL) return false;
            if(send(d.probe(probeAttempt), PROBE)) {
                probeAttempt++;
                lastProbeAt = now;
            }
            return false;

        case SETUP:
            for(uint8_t guard = 0; guard < 64; guard++) {   // skipped steps follow each other
                if(setupStep >= d.setupSteps) { connected(); return false; }
                const Request q = d.setupRequest(setupStep);
                if(q.op != Request::NONE) { send(q, SETUP_STEP); return false; }
                setupStep++;
            }
            return false;

        case RUN: {
            const bool running = rpm != 0 || drive_running_state();
            // Telemetry first when it has waited too long (a drive that must be watched while running)
            if(rpm != 0 && d.maxPollGapMs && now - lastPollAt >= d.maxPollGapMs) {
                if(send(d.nextPoll(), POLL)) lastPollAt = now;
                return false;
            }
            const Request w = d.nextWrite(rpm);
            if(w.op != Request::NONE) { send(w, WRITE); return false; }
            const uint16_t interval = running ? d.bus.activeIntervalMs : d.bus.idleIntervalMs;
            if(now - lastPollAt >= interval && send(d.nextPoll(), POLL)) lastPollAt = now;
            return false;
        }
    }
    return false;
}

// Blocking. Only while connected: nothing is written to a drive that isn't (the connect zeroes
// speed and torque again before anything else).
bool motorOff() {
    quiet();
    if(commStatus != COMM_CONNECTED) return false;
    lastRpm = 0;
    const bool ok = active->off();
    if(!ok && active->strict) linkLost(LINK_LOST);
    return ok;
}

void motorSleep() {
    quiet();
    if(commStatus == COMM_CONNECTED && active->sleep) active->sleep();
}

// ---------------------------------------------------------------- settings check ----
Request drive_param_request(const DriveParam* params, uint8_t first, uint8_t step, bool writeAllowed) {
    const DriveParam& p = params[(step - first) / 2];
    if((step - first) % 2 == 0) return rd(p.reg);
    return writeAllowed ? wr(p.reg, p.value) : NO_REQUEST;   // only reached for a wrong setting
}

Step drive_param_reply(const char* drive, const DriveParam* params, uint8_t count, uint8_t first, uint8_t step,
                       Reply r, bool writeAllowed, ParamCheck& check, Step whenDone) {
    const uint8_t i = (step - first) / 2;
    const DriveParam& p = params[i];
    const bool required = p.need != ParamNeed::INFO;
    auto finished = [&]() {   // after setting i: the next one, or at the end the verdict
        if(i + 1 < count) return Step::go(first + 2 * (i + 1));
        if(check.wrong) {
            Serial.printf("%s: settings marked NEEDS / WIRING / NO ANSWER: not controlled\n", drive);
            return Step::fail(10);   // "Drive setup check failed"
        }
        return whenDone;
    };
    if((step - first) % 2 == 1) {   // written: read it back
        if(r != Reply::OK) {
            Serial.printf("%s   %s: write of %d refused\n", drive, p.name, p.value);
            check.wrong = true;
            return finished();
        }
        Serial.printf("%s   %s: %d written\n", drive, p.name, p.value);
        check.written |= 1UL << i;
        if(p.restart) check.restart = true;
        return Step::go(step - 1);
    }
    if(i == 0 && check.written == 0) Serial.printf("%s settings:\n", drive);
    if(r != Reply::OK) {
        Serial.printf("%s   %-40s     -  %s\n", drive, p.name, required ? "NO ANSWER" : "no answer");
        if(required) check.wrong = true;
        return finished();
    }
    const int16_t v = (int16_t)lastRead[0];
    bool ok = true;
    switch(p.need) {
        case ParamNeed::EQUAL:
        case ParamNeed::WIRING: ok = v == p.value; break;
        case ParamNeed::AT_LEAST: ok = v >= p.value; break;
        default: break;
    }
    if(!required) Serial.printf("%s   %-40s %6d\n", drive, p.name, v);
    else if(ok) Serial.printf("%s   %-40s %6d  ok\n", drive, p.name, v);
    else if(p.need == ParamNeed::WIRING) Serial.printf("%s   %-40s %6d  WIRING: must be %d\n", drive, p.name, v, p.value);
    else Serial.printf("%s   %-40s %6d  NEEDS %s%d\n", drive, p.name, v, p.need == ParamNeed::AT_LEAST ? ">= " : "", p.value);
    if(ok) return finished();
    if(p.need != ParamNeed::WIRING && writeAllowed && !(check.written & (1UL << i))) return Step::next();   // write it
    check.wrong = true;
    return finished();
}

const DriveBackend& drive() {
    return *active;
}

DriveType drive_type() {
    return activeType;
}

const DriveBackend& drive_backend(DriveType type) {
    return *DRIVES[type < DRIVE_TYPE_COUNT ? type : DRIVE_TSE];
}

int8_t drive_direction() {
    const int8_t sign = active->normalDirection < 0 ? -1 : 1;
    return Menu4[SETMOTORDIR].value ? -sign : sign;
}

int16_t drive_command_rpm() {
    return motor_setRPM * drive_direction();
}

int16_t drive_torque_limit(int8_t sign) {
    const int32_t value = (int32_t)Menu4[SETMOTORTORQUE].value * active->torqueScale;
    return (int16_t)(sign < 0 ? -value : value);
}

int16_t drive_torque_percent() {
    const int16_t menuTorque = Menu4[SETMOTORTORQUE].value;
    if(menuTorque <= 0) return 0;
    return (int16_t)(((int32_t)active->torquePercentNum * motor_currentTorque) / menuTorque);
}

uint16_t drive_calibration_steps() {
    return (active->maxRpm + CAL_RPM_STEP - 1) / CAL_RPM_STEP + 1;   // incl. step 0 (standstill)
}

uint32_t drive_calibration_seconds() {
    return (uint32_t)(drive_calibration_steps() - 1) * CAL_TIME / 1000;   // step 0 is not measured
}

float drive_torque_units_per_percent() {
    return 100.0f / active->torquePercentNum;   // TSE/RT: 1 unit = 1 %, JMC: 0.1 %
}

float cal_idle_at(int16_t rpm, float* noise) {
    rpm = abs(rpm);
    int i = rpm / CAL_RPM_STEP;
    float f = (float)(rpm - i * CAL_RPM_STEP) / CAL_RPM_STEP;
    if(i >= CAL_STEPS - 1) { i = CAL_STEPS - 2; f = 1.0f; }
    const CalPoint& a = calTable[i];
    const CalPoint& b = calTable[i + 1];
    if(noise) *noise = (a.noise10 + (b.noise10 - a.noise10) * f) / 10.0f;
    return (a.idle10 + (b.idle10 - a.idle10) * f) / 10.0f;
}

// Shared by all drives: step through CAL_RPM_STEP .. maxRpm. Per step, wait until the rpm has
// settled, then record mean and standard deviation of the torque (no load). checkPurge() derives
// its grinding / empty levels from this table.
bool Calibrate() {
    static unsigned long lastCall = 0;
    static unsigned long stepStart = 0;
    static unsigned long measureStart = 0;
    static float sum = 0, sumSq = 0;
    static uint16_t sumCount = 0;
    const uint16_t lastStep = drive_calibration_steps() - 1;

    if(millis() - lastCall > 3000) {   // (re)start
        currentCal = 0;
        sum = sumSq = 0;
        sumCount = 0;
    }
    lastCall = millis();

    if(commStatus != COMM_CONNECTED) {   // drive lost during the run: main screen + error
        menu1Selected = EXITMENU;
        abort_run(101);
        io_ignore_held_buttons();
        return false;
    }

    if(currentCal == 0) {              // nothing to measure at standstill
        currentCal = 1;
        stepStart = millis();
        measureStart = 0;
    }

    const int16_t target = min<int16_t>(currentCal * CAL_RPM_STEP, active->maxRpm);
    motor_setRPM = target;

    if(measureStart == 0) {            // settling: minimum time, then until the rpm is on target
        const unsigned long t = millis() - stepStart;
        const int16_t tol = max<int16_t>(target * PURGE_RPM_TOL_PCT / 100, PURGE_RPM_TOL_MIN);
        if(t > CAL_SETTLE_MAX_MS || (t > CAL_SETTLE_MS && abs(abs(motor_currentRPM) - target) <= tol)) {
            measureStart = millis();
            sum = sumSq = 0;
            sumCount = 0;
        }
        return false;
    }

    if(newData) {
        const float v = abs(motor_currentTorque);
        sum += v;
        sumSq += v * v;
        sumCount++;
    }

    if(millis() - measureStart > CAL_MEASURE_MS && sumCount > 0) {
        const float mean = sum / sumCount;
        const float var = max(0.0f, sumSq / sumCount - mean * mean);
        calTable[currentCal].idle10 = (int16_t)lroundf(mean * 10);
        calTable[currentCal].noise10 = (int16_t)lroundf(sqrtf(var) * 10);
#ifdef DEBUG_CALIB
        Serial.printf("cal %u: %d rpm -> idle %.2f noise %.2f (%u samples)\n", currentCal, target, mean,
                      sqrtf(var), sumCount);
#endif
        stepStart = millis();
        measureStart = 0;
        disp_updateRequired = true;

        if(currentCal >= lastStep) {   // done
            calTable[0] = calTable[1];   // below the first step: use its values
            for(uint16_t i = currentCal + 1; i < CAL_STEPS; i++) calTable[i] = calTable[currentCal];
            motor_setRPM = 0;
            pdata_write(1);
            pdata_set_calibration_valid(true);
            state = IDLE;
            enterMenu = false;
            menu1Selected = EXITMENU;
            return true;
        }
        currentCal++;
    }
    return false;
}
