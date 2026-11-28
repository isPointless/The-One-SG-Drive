// Firmware settings and defaults. Pins live in src/boards/.
#pragma once
#include <Arduino.h>

// DEBUG FLAGS (DEBUG is set by the sg-drive-v2-debug / sg-drive-v1-debug envs)
// #define DEBUG
#ifdef DEBUG
#define DEBUG_SCALE true           // debug build: scale events, every write, a summary every 5 s
#else
#define DEBUG_SCALE false
#endif
// #define DEBUG_COMM
// #define DEBUG_GBW
// #define DEBUG_CALIB

#ifdef DEBUG
#define DBG(...) Serial.printf(__VA_ARGS__)
#else
#define DBG(...) do {} while(0)
#endif

// Settings layout version: change it (by hand) only when stored settings must be reset to
// defaults on the next boot. Not the build ID: that one is automatic (FW_BUILD_ID, build_id.h)
// and changes with every source change, which must not wipe settings and calibration.
#define SETTINGS_VERSION "2002"

// RPM
#define absolute_min_rpm 0
#define ABS_MAX_RPM 3000           // highest max RPM of any supported drive
#define rpm_scalar 25              // RPM per encoder click
#define CAL_RPM_STEP 100           // calibration measures idle torque every 100 rpm (interpolated in between)
#define CAL_STEPS (ABS_MAX_RPM / CAL_RPM_STEP + 1)  // calibration table: 0, 100, 200 ... rpm

// Manual: Menu > Manual shows this link as a QR code (generated on the device) and as text.
// Length (QR at 150 px, error correction M): up to 84 characters = 4 px per module, up to 152
// = 3 px (both easy to scan), up to 180 = 2 px (scan up close); longer = build error.
// Shown below the code without "https://".
// A file in a repo fits: https://github.com/<user>/<repo>/blob/main/MANUAL.md
#define MANUAL_URL "https://github.com/isPointless/The-One-SG-Drive/blob/main/MANUAL.md"

// GbW: no weight from the scale for this long while grinding = stop, "Scale connection lost".
// All supported scales send several weights per second.
#define GBW_WEIGHT_TIMEOUT_MS 1000
#define GBW_WEIGHT_STALE_MS 1500    // status shows "Lost.." when idle
#ifdef DEBUG
#define GBW_LOG                     // debug build: GbW shot trace + learning summary on the serial port
#endif

// UI
#define LONGPRESS 500              // ms before an encoder press counts as long
#define DISP_REFRESH_RATE 50       // Hz, value updates
#define DIM_AFTER_MIN 15           // dim the display after X minutes of no activity

// COMM
#define DISCONNECTED_AFTER 10000   // ms without a reply before "connection lost"
#define RECONNECT_INTERVAL 1000    // ms between connection attempts while disconnected

// LED behaviour
#define fadeTime 2500
#define flashTime 250
#define fastFlashTime 150
#define fastestFlashTime 75

// Defaults
#define default_sleepTime 120      // min
#define CAL_TIME 2000              // ms per calibration step (nominal: settle + measure)
#define CAL_SETTLE_MS 750          // per step: wait this long (and until the rpm is on target) ...
#define CAL_SETTLE_MAX_MS 3000     // ... but never longer than this
#define CAL_MEASURE_MS (CAL_TIME - CAL_SETTLE_MS)  // then average torque (and its noise) this long
#define default_setRPM 1000
#define BRIGHTNESS_LEVELS 30        // display brightness setting 1..30 (perceptual, see display.cpp)
#define default_brightness 28      // ~ PWM 184 of 255
#define THEME_COUNT 7              // UI accent colours (Menu > Theme)
#define default_maxRPM 2000
#define default_minRPM 100
#define default_motor_torque 100
#define default_led_brightness BRIGHTNESS_LEVELS   // full
#define default_motor_ramp 1
// RT: spin-up / stop ramp (P05.21 / P05.22, torque mode acceleration / deceleration time constant, ms).
// Level 4 = the drive's stock values; every level lower doubles both times (slower), level 5 halves them.
#define default_rt_accel 4
#define RT_ACCEL_LEVELS 5
#define RT_ACCEL_STOCK_MS 100      // P05.21 as read from an SG98 RT drive after power-up (= manual factory value)
#define RT_DECEL_STOCK_MS 100      // P05.22, same
#define default_motor_direction 0  // 0 = normal, 1 = reversed
#define default_drive_type BOARD_DEFAULT_DRIVE   // per board header: 0 = TSE, 1 = JMC, 2 = RT

#define default_setWeight 18000
#define default_max_weight 99900
#define default_min_weight 6000
#define default_GBWRPM 800
#define default_slow_mg 4500
#define default_slow_rpm 300
#define default_speedModifier 2500
#define default_start_delay 100
#define default_gbw_lag 400         // ms the scale runs behind the burrs (learned)

#define default_autoPurgeEnabled 1
#define default_buttonPurge 1
#define default_purgeSensitivity 5  // 1..10, 5 = the PURGE_* margins below as they are
#define default_auto_off_time 60

#define default_purgeDuration 3000
#define default_purgeDelay 2000
#define default_purgeForwardRPM 2000
#define default_reverseRotation 0
#define default_purge_off_time 1000

// Grinding / empty detection (main.cpp checkPurge), margins at sensitivity 5, all relative to the calibrated idle torque
// at the current rpm. "noise" is the standard deviation measured during calibration.
// Grinding = filtered torque above idle + max(GRIND_K * noise, GRIND_PCT % of idle, GRIND_MIN %rated)
// Empty    = filtered torque below idle + max(EMPTY_K * noise, EMPTY_PCT % of idle, EMPTY_MIN %rated)
#define PURGE_FILTER_MS 150        // torque low-pass time constant
#define PURGE_RPM_TOL_PCT 6        // rpm counts as settled within this % of the set rpm (calibration, GbW) ...
#define PURGE_RPM_TOL_MIN 40       // ... or this many rpm, whichever is larger
#define PURGE_SPINUP_TOL_PCT 5     // run start / rpm change: once the rpm is within this % of the set rpm (or PURGE_RPM_TOL_MIN) ...
#define PURGE_SPINUP_MS 1000       // ... torque is ignored for this long (spin-up torque lingers); rpm dips after that are ignored
#define PURGE_GRIND_K 4.0f
#define PURGE_GRIND_PCT 30
#define PURGE_GRIND_MIN 4.0f       // % of rated torque
#define PURGE_GRIND_CONFIRM_MS 300 // above the grinding level this long = grinding
#define PURGE_EMPTY_K 3.0f
#define PURGE_EMPTY_PCT 20
#define PURGE_EMPTY_MIN 3.0f       // % of rated torque
// Wide on purpose: idle ~7-13 %, grinding 20-70 % (RT); a noisy drive must still count as empty
#define PURGE_DRIFT_GAIN 0.3f      // share of a measured idle deviation taken over per run
#define PURGE_DRIFT_MIN 0.5f       // idle correction limits (x calibrated idle)
#define PURGE_DRIFT_MAX 1.5f
#define PURGE_DRIFT_SAMPLE_MS 500  // empty-running time needed for an idle measurement
