// Drive HAL: one shared connection engine (drive.cpp), one description per servo drive family.
//
// Every drive goes through the same lifecycle, run by the engine, never blocking the main loop:
//   FIND   one READ every RECONNECT_INTERVAL until the drive answers. Nothing is written to a
//          drive before that: not to a missing one, and not to one of another type (the boxes are
//          wired for one drive each). Error frames to the probe = another drive type (error 9);
//          so is a failed identity check (TSE model, JMC torque limits - an RT reads 0 everywhere).
//   SETUP  the drive's own steps, one request at a time: identify it, put it in a safe state,
//          check and write the configuration. A step can fail with an error (7, 9, 10).
//   RUN    each pass: first whatever write the drive still needs for the current command
//          (nextWrite), otherwise telemetry (nextPoll). At 0 rpm nextWrite gives the stop writes
//          first; they repeat until acknowledged.
//   LOST   back to FIND (error 2): after DISCONNECTED_AFTER without any answer, or - for a
//          "strict" drive - after the first request that got no valid answer.
// Blocking calls (writeConfirm & co.) are only used by off / sleep / reset / lost.
//
// A backend fills in a DriveBackend with its register map, its pieces of that lifecycle and the
// shared motor_* variables it produces:
//   motor_setRPM        (in)  requested speed, signed, 0 = stop
//   motor_currentRPM    (out) measured speed
//   motor_currentTorque (out) measured load, magnitude, drive units
//   currentStatus / newData (out); commStatus is the engine's
//
// To add a drive: copy drive_tse.cpp, fill in the registers and steps, add a DriveType and a line
// in the DRIVES table in drive.cpp, and add its name to OPT_DRIVE in main.cpp.
#pragma once
#include <Arduino.h>
#include "modbus.h"
#include "../definitions.h"
#include "../boards/board.h"

// A drive setting with the value it had before this firmware first set the drive up. Hardcoded
// (from the manuals / a factory drive), never read from the drive: it may already be changed.
// Written back by Advanced > Drive reset (drive_reset_run).
struct DriveDefault {
    uint16_t reg;
    uint8_t count;        // words: 1 or 2
    uint16_t value[2];
    bool readable;        // false: write only (no read-before / read-back)
    const char* name;
};

// Settings check at connect: a drive setting, read and printed on serial (one line each).
//   INFO      printed only
//   EQUAL     must be `value`; AT_LEAST: must be >= `value`. Different: the drive is refused
//             (error 10), or - when the backend allows writing - `value` is written once and read
//             back; `restart` = the drive must be restarted for it (error 8 after connecting)
//   WIRING    must be `value`, nothing to write (an input wired active)
// A backend lists them and runs them as setup steps with drive_param_request / drive_param_reply:
// step first + 2i reads setting i, first + 2i + 1 writes it (only reached for a wrong one).
enum class ParamNeed : uint8_t { INFO, EQUAL, AT_LEAST, WIRING };
struct DriveParam {
    uint16_t reg;
    const char* name;
    ParamNeed need;
    int16_t value;
    bool restart;
};
struct ParamCheck {
    bool wrong = false;      // a needed setting is different (refused at the end)
    bool restart = false;    // a written setting needs a drive restart
    uint32_t written = 0;    // bit i: setting i written at this connect
};

// Order = value stored in the "Drive type" menu item. Append only.
enum DriveType : uint8_t { DRIVE_TSE = 0, DRIVE_JMC = 1, DRIVE_RT = 2, DRIVE_TYPE_COUNT };

enum COMM_STATUS { COMM_DISCONNECTED, COMM_CONNECTED, COMM_INVALID_STATUS };
enum SYSTEM_STATUS { MOTOR_NOT_CONNECTED, MOTOR_NOT_READY, MOTOR_READY, MOTOR_ENABLED, MOTOR_FAULT, MOTOR_INVALID };

// One Modbus request
struct Request {
    enum Op : uint8_t { NONE, READ, WRITE, WRITE2 };
    Op op = NONE;
    uint16_t reg = 0;
    uint16_t count = 1;          // READ: number of registers
    int16_t v1 = 0, v2 = 0;      // WRITE: v1; WRITE2: v1, v2 (two consecutive registers)
    bool is(Op o, uint16_t r) const { return op == o && reg == r; }
};
inline Request rd(uint16_t reg, uint16_t count = 1) { Request q; q.op = Request::READ; q.reg = reg; q.count = count; return q; }
inline Request wr(uint16_t reg, int16_t v) { Request q; q.op = Request::WRITE; q.reg = reg; q.v1 = v; return q; }
inline Request wr2(uint16_t reg, int16_t a, int16_t b) { Request q; q.op = Request::WRITE2; q.reg = reg; q.count = 2; q.v1 = a; q.v2 = b; return q; }
constexpr Request NO_REQUEST{};

// How a request ended: a valid answer (READ: values in lastRead[]), an error frame, or nothing
// (silence, a damaged frame, or discarded because a stop went first).
enum class Reply : uint8_t { OK, EXCEPTION, NONE };

// Probe answer
enum class Ident : uint8_t { FOUND, WRONG_TYPE, UNKNOWN };

// What follows a setup step
constexpr uint8_t LINK_LOST = 0xFF;   // Step::fail(LINK_LOST): no error of its own, "lost" (1 / 2)

// NVS flag: JMC P06-00 checked (once per drive). Cleared when the drive type changes: another drive,
// or a check that ran against the wrong drive (an RT answers the JMC reads and writes).
constexpr const char* JMC_P0600_FLAG = "jmcP0600";
// NVS flag: JMC quick-stop settings (P01-20 / P01-22) written to a drive that doesn't answer reads of them
constexpr const char* JMC_QSTOP_FLAG = "jmcQstop";
struct Step {
    enum Kind : uint8_t { NEXT, GOTO, DONE, FAIL };
    Kind kind;
    uint8_t value;   // GOTO: step number; FAIL: error to show (0 = none)
    static Step next() { return {NEXT, 0}; }
    static Step go(uint8_t step) { return {GOTO, step}; }
    static Step done() { return {DONE, 0}; }
    static Step fail(uint8_t error) { return {FAIL, error}; }
};

struct DriveBackend {
    const char* name;
    BusProfile bus;
    int16_t maxRpm;
    int16_t torqueScale;         // drive torque-limit units per menu % (RT works in 0.1 %)
    int16_t torquePercentNum;    // shown torque % = torquePercentNum * motor_currentTorque / menu torque
    bool supportsRamp;           // shows the "Motor ramp" menu item
    bool supportsAccel;          // shows the "Motor acceleration" menu item
    int8_t normalDirection;      // sign of a "Normal" (forward grind) speed command on this drive
    // GbW starting values for the grinder this drive comes on, until learned from shots
    int16_t gbwMgPerRev;         // bulk grams per revolution (mg)
    int16_t gbwSlowMg;           // "GbW Slow mg" default

    // ---- lifecycle pieces (see the top of this file) ----
    bool strict;                 // true: the first request without a valid answer = link lost
    uint16_t maxPollGapMs;       // while running, telemetry goes before writes after this long (0 = never)
    void (*reset)();             // forget everything known about the drive (init, link lost)
    // FIND
    Request (*probe)(uint8_t attempt);              // READ only
    Ident (*identify)(const Request& probe);        // probe answered: is it this drive?
    // SETUP: steps 0 .. setupSteps - 1, then connected (a step can also end it early: DONE / FAIL)
    uint8_t setupSteps;
    Request (*setupRequest)(uint8_t step);          // NO_REQUEST = step skipped (NEXT)
    Step (*setupReply)(uint8_t step, const Request& q, Reply r);
    void (*connected)();                            // setup done (commStatus is CONNECTED now)
    // RUN
    bool (*mayRun)();                               // false: motor_setRPM is forced to 0 (nullptr = always)
    void (*runStart)();                             // a run begins (motor_setRPM was 0); nullptr = nothing
    Request (*nextWrite)(int16_t driveRpm);         // next write for this command, NO_REQUEST = all in place
    void (*written)(const Request& q, Reply r);     // a write ended (r = OK: the drive has it now)
    Request (*nextPoll)();                          // telemetry
    uint8_t (*polled)(const Request& q, Reply r);   // its answer; != 0 = error, link lost (strict drives)
    // Blocking, only while connected
    bool (*off)();                                  // stop, servo off
    void (*sleep)();                                // before deep sleep (after off); nullptr = nothing
    const DriveDefault* defaults;                   // Drive reset: original values, in write order
    uint8_t defaultCount;                           // 0 = no Drive reset for this drive
    void (*lost)();                                 // link lost: best-effort stop (nullptr = nothing)
};

extern const DriveBackend DRIVE_BACKEND_TSE;
extern const DriveBackend DRIVE_BACKEND_JMC;
extern const DriveBackend DRIVE_BACKEND_RT;

extern int16_t motor_setRPM;
extern int16_t motor_currentRPM;
extern int16_t motor_currentTorque;
// Calibration: idle (no load) torque and its noise every CAL_RPM_STEP rpm, in 0.1 drive units.
struct CalPoint { int16_t idle10; int16_t noise10; };
extern CalPoint calTable[CAL_STEPS];
extern uint16_t currentCal;
extern COMM_STATUS commStatus;
extern SYSTEM_STATUS currentStatus;

void motor_init(DriveType type);  // selects the backend and opens the bus
bool do_comm();                    // engine: call every loop; true when an answer was processed
bool motorOff();
void motorSleep();
bool Calibrate();                  // call continuously while CALIBRATING; true when finished

const DriveBackend& drive();
DriveType drive_type();
// RS485 lines swapped (Advanced > RS485 lines) offered for this drive: V2 board + TSE only (its cable)
inline bool drive_link_swap_supported(DriveType type) { return BOARD_RS485_SWAP && type == DRIVE_TSE; }
const DriveBackend& drive_backend(DriveType type);
bool drive_running_state();                // grinding / purging / GbW / calibrating: fast telemetry
// Direction: the firmware works in "user" rpm (positive = grind direction). The backends
// convert with these, so the drive's own direction parameters are never touched.
int8_t drive_direction();                  // +1 / -1: drive normal direction x menu setting
int16_t drive_command_rpm();               // motor_setRPM in drive direction
inline int16_t drive_to_user(int16_t driveValue) { return driveValue * drive_direction(); }
int16_t drive_torque_limit(int8_t sign);   // menu torque converted to drive units, signed
int16_t drive_torque_percent();
Request drive_param_request(const DriveParam* params, uint8_t first, uint8_t step, bool writeAllowed);
Step drive_param_reply(const char* drive, const DriveParam* params, uint8_t count, uint8_t first, uint8_t step,
                       Reply r, bool writeAllowed, ParamCheck& check, Step whenDone);            // live torque as % of the configured limit
uint16_t drive_calibration_steps();        // number of calibration points for this drive
uint32_t drive_calibration_seconds();      // how long a full calibration run takes
// Idle torque at |rpm| (linear between calibration points), noise (std dev) in *noise. Drive units.
float cal_idle_at(int16_t rpm, float* noise);
float drive_torque_units_per_percent();   // live torque units per 1 % of rated torque
