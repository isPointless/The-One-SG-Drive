#pragma once
#include "definitions.h"

// Append only: IDLE/IDLE_GBW are stored in NVS by value.
enum States { SLEEPING, IDLE, IDLE_GBW, GRINDING, PURGING, GRINDING_GBW, MENU1, MENU2, MENU3, CALIBRATING,
              CAL_PROMPT,     // first connection to an uncalibrated drive: ask to calibrate
              MENU4 };        // Advanced

// Main menu. Items are stored in NVS by key (prefUID), so moving them between menus keeps them.
enum Menu1Items {
    EXITMENU,
    AUTO_PURGE_ENABLED,
    PURGESETTINGS,
    GBWSETTINGS,
    SETSLEEP,
    DISP_BRIGHTNESS,  // 1..30, perceptual: see display_brightness_pwm()
    THEME,            // UI accent colour (display.cpp THEMES)
    LED_BRIGHTNESS,   // 0..30 (0 = off), same perceptual scale as the display
    INVERT_SCROLL,
    CALIBRATE,
    MANUAL,           // QR code to the manual
    ABOUT,            // PCB, build ID, self-test result; option 1 = re-run the self-test
    ADVANCED,
    NUM_MENU1_ITEMS
};

enum Menu2Items {
    RETURN_FROM_PURGE,
    SETPURGESENS,     // 1 = least sensitive .. 10 = most (scales the grinding / empty margins)
    SETBUTTONPURGE,
    SETPURGERPM,
    SETPURGEREVERSE,
    SETPURGEDELAY,
    SETPURGETIME,
    SETPURGEOFFTIME,
    AUTO_OFF_TIME,
    NUM_MENU2_ITEMS
};

enum Menu3Items {
    RETURN_FROM_GBW,
    GBW_RPM_SET,
    GBW_SLOW_RPM,
    GBW_SLOW_MG,
    GBW_BUTTON_DELAY,
    GBW_SPEEDMOD,
    GBW_OFFSET,       // "Lag time": how far the scale runs behind the burrs (learned)
    SAVE_SCALE,
    NUM_MENU3_ITEMS
};

enum Menu4Items {     // Advanced
    RETURN_FROM_ADV,
    SETMAX,
    SETMIN,
    SETMOTORTORQUE,
    SETMOTORRAMP,     // only shown for drives that support it (JMC)
    SETMOTORACCEL,    // spin-up / stop ramp, 1..5 (4 = drive stock), only shown for drives that support it (RT)
    SETMOTORDIR,      // 0 = normal, 1 = reversed (sign of every speed command, not a drive register)
    SETDRIVETYPE,
    RS485_LINES,      // 0 = normal, 1 = A/B swapped in the cable (RX/TX inverted). V2 + TSE only;
                      // confirming 1 runs the link test (drive_link_test_run)
    DRIVE_RECOVERY,   // action: find a drive other firmware set to another baud rate (JMC, TSE only)
    DRIVE_RESET,      // action: drive settings back to their original values (JMC, TSE only)
    RESET,
    NUM_MENU4_ITEMS
};

struct menuEntry {
    const char* name;
    int16_t value;
    int16_t minValue;
    int16_t maxValue;
    int16_t scalar;
    const char* prefUID;          // NVS key (max 15 chars)
    const char* unit;
    const char* const* options;   // labels for value minValue..maxValue, nullptr = numeric
};

extern menuEntry Menu1[NUM_MENU1_ITEMS];
extern menuEntry Menu2[NUM_MENU2_ITEMS];
extern menuEntry Menu3[NUM_MENU3_ITEMS];
extern menuEntry Menu4[NUM_MENU4_ITEMS];

menuEntry* menu_by_num(int menuNum);
int menu_size(int menuNum);
bool menu_item_visible(int menuNum, int idx);
int menu_step(int menuNum, int idx, int steps);   // move through visible items, wraps around

extern bool firstBootFlag;
extern volatile States state;
extern States calPromptReturn;   // where "not now" on the calibration prompt goes back to
extern int8_t menu1Selected;
extern int8_t menu2Selected;
extern int8_t menu3Selected;
extern int8_t menu4Selected;
extern bool enterMenu;

extern int16_t setRPM;
extern uint32_t setWeight;   // mg (18 g = 18000)
extern unsigned long lastActivity;
void markActivity(const char* why);   // restarts the sleep/dim timer; debug builds log why
extern bool ready_purge;

/* errors: 0 = no error
FATAL (cleared with an encoder press):
1 = can't connect to drive
2 = connection was present but lost
3 = error frame received / drive fault (errorCode)
4 = comm discrepancy (too many unanswered requests)
6 = motor stalled
7 = could not write all drive parameters
8 = first boot, reboot drive (JMC)
9 = connected drive does not match the selected drive type
10 = drive setup check failed (TSE input configuration / settings lost)

NON FATAL (disappear after 5 s):
101 = calibration couldn't start
102 = calibration cancelled
104 = GbW scale disconnected during grinding
105 = GbW not producing any grounds after 3s
106 = GbW couldn't start -> no scale connected
107 = rigidity level changed, reboot drive (JMC)
*/
extern volatile uint8_t error;
extern volatile bool newData;   // new torque sample this loop

// In idle, an encoder click first acknowledges (clears) an error, the next click opens the menu.
// 1/2/9/10 keep coming back until the cause is fixed, so they never block the menu
// (the drive type may have to be changed there).
inline bool error_needs_ack(uint8_t e) {
    return e > 2 && e != 9 && e != 10;
}

bool isMenuState(States s);
void abort_run(uint8_t err);    // stop a running state (grinding/purge/GbW/calibration) and show err
float idle_torque_at(int16_t rpm, float* noise = nullptr);   // calibrated idle torque x warm-up drift, drive units
void sleep_init();
