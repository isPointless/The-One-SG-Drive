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

void motor_init(DriveType type) {
    if(type >= DRIVE_TYPE_COUNT) type = DRIVE_TSE;
    activeType = type;
    active = DRIVES[type];
    motor_setRPM = 0;
    motor_currentRPM = 0;
    motor_currentTorque = 0;
    currentCal = 0;
    commStatus = COMM_DISCONNECTED;
    currentStatus = MOTOR_NOT_CONNECTED;
    modbus_init(active->bus);
    active->init();
    DBG("drive: %s, %lu baud\n", active->name, (unsigned long)active->bus.baud);
}

bool do_comm() {
    safetyChecks();
    return active->tick();
}

bool motorOff() {
    return active->off();
}

void motorSleep() {
    if(active->sleep) active->sleep();
}

void motorReset() {
    if(active->reset) active->reset();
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
