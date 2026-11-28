// Drive HAL: one table entry per servo drive family.
//
// A backend implements init/tick/off/sleep/reset and works on the shared motor_* variables:
//   motor_setRPM        (in)  requested speed, signed, 0 = stop
//   motor_currentRPM    (out) measured speed
//   motor_currentTorque (out) measured load, magnitude, drive units
//   commStatus / currentStatus / newData (out)
//
// To add a drive: copy drive_tse.cpp, fill in the registers, add a DriveType and
// a line in the DRIVES table in drive.cpp, and add its name to OPT_DRIVE in main.cpp.
#pragma once
#include <Arduino.h>
#include "modbus.h"
#include "../definitions.h"

// Order = value stored in the "Drive type" menu item. Append only.
enum DriveType : uint8_t { DRIVE_TSE = 0, DRIVE_JMC = 1, DRIVE_RT = 2, DRIVE_TYPE_COUNT };

enum COMM_STATUS { COMM_DISCONNECTED, COMM_CONNECTED, COMM_INVALID_STATUS };
enum SYSTEM_STATUS { MOTOR_NOT_CONNECTED, MOTOR_NOT_READY, MOTOR_READY, MOTOR_ENABLED, MOTOR_FAULT, MOTOR_INVALID };

struct DriveBackend {
    const char* name;
    BusProfile bus;
    int16_t maxRpm;
    int16_t torqueScale;         // drive torque-limit units per menu % (RT works in 0.1 %)
    int16_t torquePercentNum;    // shown torque % = torquePercentNum * motor_currentTorque / menu torque
    bool supportsRamp;           // shows the "Motor ramp" menu item
    bool supportsAccel;          // shows the "Motor acceleration" menu item
    void (*init)();
    bool (*tick)();              // called every loop, returns true when a reply was processed
    bool (*off)();               // blocking stop
    void (*sleep)();             // before deep sleep
    void (*reset)();             // "Reset default"
    int8_t normalDirection;      // sign of a "Normal" (forward grind) speed command on this drive
    // GbW starting values for the grinder this drive comes on, until learned from shots
    int16_t gbwMgPerRev;         // bulk grams per revolution (mg)
    int16_t gbwSlowMg;           // "GbW Slow mg" default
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
bool do_comm();
bool motorOff();
void motorSleep();
void motorReset();
bool Calibrate();                  // call continuously while CALIBRATING; true when finished

const DriveBackend& drive();
DriveType drive_type();
const DriveBackend& drive_backend(DriveType type);
// Direction: the firmware works in "user" rpm (positive = grind direction). The backends
// convert with these, so the drive's own direction parameters are never touched.
int8_t drive_direction();                  // +1 / -1: drive normal direction x menu setting
int16_t drive_command_rpm();               // motor_setRPM in drive direction
inline int16_t drive_to_user(int16_t driveValue) { return driveValue * drive_direction(); }
int16_t drive_torque_limit(int8_t sign);   // menu torque converted to drive units, signed
int16_t drive_torque_percent();            // live torque as % of the configured limit
uint16_t drive_calibration_steps();        // number of calibration points for this drive
uint32_t drive_calibration_seconds();      // how long a full calibration run takes
// Idle torque at |rpm| (linear between calibration points), noise (std dev) in *noise. Drive units.
float cal_idle_at(int16_t rpm, float* noise);
float drive_torque_units_per_percent();   // live torque units per 1 % of rated torque
