#include <Preferences.h>
#include <nvs_flash.h>
#include "pdata.h"
#include "main.h"
#include "gbw.h"
#include "drive/drive.h"
#include "boards/board.h"
#if BOARD_SELFTEST
#include "selftest.h"
#endif
#include "display.h"

int16_t storedSetRPM = 0;
uint32_t storedSetWeight = 0;

static Preferences preferences;

namespace {
template <size_t N>
void forEachMenu(menuEntry (&menu)[N], void (*fn)(menuEntry&)) {
    for(size_t i = 0; i < N; i++) fn(menu[i]);
}

bool clampEntry(menuEntry& entry) {
    const int16_t original = entry.value;
    entry.value = constrain(entry.value, entry.minValue, entry.maxValue);
    return entry.value != original;
}

void putEntry(menuEntry& e) { preferences.putShort(e.prefUID, e.value); }
void getEntry(menuEntry& e) { e.value = preferences.getShort(e.prefUID, e.value); }

template <size_t N>
void clampAndPersist(menuEntry (&menu)[N], bool persist) {
    for(size_t i = 0; i < N; i++) {
        if(clampEntry(menu[i]) && persist) putEntry(menu[i]);
    }
}
}

void pdata_init() {
    preferences.begin("settings", false);
    if(preferences.getString("build_id", "") != SETTINGS_VERSION) {   // NVS key name kept for existing boards
        // First boot or new settings version: start from scratch
        firstBootFlag = true;
#if BOARD_SELFTEST
        const SelftestRecord pcbTest = selftest_load();   // the erase wipes all of NVS: keep this one
#endif
        preferences.end();
        nvs_flash_erase();
        nvs_flash_init();
#if BOARD_SELFTEST
        if(pcbTest.status || pcbTest.summary.length()) selftest_store(pcbTest);
#endif
        preferences.begin("settings", false);
        DBG("first boot, writing defaults\n");
    } else {
        firstBootFlag = false;
        // Left over from the 25 rpm calibration and the frame/scalar purge settings
        static const char* const OBSOLETE[] = {"calibrateArray", "calDrive", "PURGESTABILT", "PURGEFRH",
                                               "PURGEFRL", "PURGESCLRH", "PURGESCLRL",
                                               "TIMEOFFSET"};   // old GbW offset, now "Lag time" (GBWLAG)
        for(const char* key : OBSOLETE)
            if(preferences.isKey(key)) preferences.remove(key);
    }
}

void pdata_read() {
    storedSetRPM = preferences.getShort("setRPM", default_setRPM);
    storedSetWeight = preferences.getULong("setWeight", default_setWeight);
    const int16_t idleState = preferences.getShort("idleState", IDLE);
    state = idleState == IDLE_GBW ? IDLE_GBW : IDLE;

    forEachMenu(Menu1, getEntry);
    forEachMenu(Menu2, getEntry);
    forEachMenu(Menu3, getEntry);
    forEachMenu(Menu4, getEntry);

    // Brightness used to be a raw PWM value 1..255 ("BRIGHTNESS"); now a perceptual level 1..30
    if(!preferences.isKey("BRIGHTLVL") && preferences.isKey("BRIGHTNESS")) {
        const int16_t pwm = preferences.getShort("BRIGHTNESS", 200);
        Menu1[DISP_BRIGHTNESS].value = max(perceptual_level(pwm, 255), 1);
        putEntry(Menu1[DISP_BRIGHTNESS]);
        preferences.remove("BRIGHTNESS");
    }
    // LED max brightness used to be 0..100 % ("LEDPRCT"); now the same perceptual levels 0..30
    if(!preferences.isKey("LEDLVL") && preferences.isKey("LEDPRCT")) {
        const int16_t pct = preferences.getShort("LEDPRCT", 100);
        Menu1[LED_BRIGHTNESS].value = pct <= 0 ? 0 : max(perceptual_level(lroundf(pct * 10.23f), 1023), 1);
        putEntry(Menu1[LED_BRIGHTNESS]);
        preferences.remove("LEDPRCT");
    }

    preferences.getBytes("calTable", calTable, sizeof(calTable));

    scale_connect_name = preferences.getString("SCALE_NAME", "");
    scale_connect_mac = preferences.getString("SCALE_MAC", "");

    setRPM = storedSetRPM;
    setWeight = storedSetWeight;
}

// Keep all values inside their limits (after loading, or after a limit changed).
void pdata_normalize(bool persist) {
    clampAndPersist(Menu1, persist);
    clampAndPersist(Menu2, persist);
    clampAndPersist(Menu3, persist);
    clampAndPersist(Menu4, persist);

    if(Menu4[SETMIN].value > Menu4[SETMAX].value) {
        Menu4[SETMIN].value = Menu4[SETMAX].value;
        if(persist) putEntry(Menu4[SETMIN]);
    }
    if(Menu3[GBW_SLOW_RPM].value > Menu3[GBW_RPM_SET].value) {
        Menu3[GBW_SLOW_RPM].value = Menu3[GBW_RPM_SET].value;
        if(persist) putEntry(Menu3[GBW_SLOW_RPM]);
    }

    const int16_t rpm = constrain(setRPM, Menu4[SETMIN].value, Menu4[SETMAX].value);
    if(rpm != setRPM) {
        setRPM = rpm;
        if(persist) preferences.putShort("setRPM", setRPM);
    }
    const uint32_t weight = constrain(setWeight, (uint32_t)default_min_weight, (uint32_t)default_max_weight);
    if(weight != setWeight) {
        setWeight = weight;
        if(persist) preferences.putULong("setWeight", setWeight);
    }
}

void pdata_write(uint8_t what) {
    switch(what) {
        case 0:   // all defaults (first boot)
            forEachMenu(Menu1, putEntry);
            forEachMenu(Menu2, putEntry);
            forEachMenu(Menu3, putEntry);
            forEachMenu(Menu4, putEntry);
            preferences.putShort("setRPM", default_setRPM);
            preferences.putULong("setWeight", default_setWeight);
            preferences.putString("SCALE_NAME", "");
            preferences.putString("SCALE_MAC", "");
            memset(calTable, 0, sizeof(calTable));
            preferences.putBytes("calTable", calTable, sizeof(calTable));
            pdata_set_calibration_valid(false);
            preferences.putString("build_id", SETTINGS_VERSION);
            break;

        case 1:
            preferences.putBytes("calTable", calTable, sizeof(calTable));
            break;

        case 2:
            if(state == MENU1) putEntry(Menu1[menu1Selected]);
            if(state == MENU2) putEntry(Menu2[menu2Selected]);
            if(state == MENU3) putEntry(Menu3[menu3Selected]);
            if(state == MENU4) putEntry(Menu4[menu4Selected]);
            break;

        case 3:
            if(state == IDLE) preferences.putShort("setRPM", setRPM);
            if(state == IDLE_GBW) preferences.putULong("setWeight", setWeight);
            break;

        case 4:
            putEntry(Menu3[GBW_SPEEDMOD]);
            putEntry(Menu3[GBW_OFFSET]);
            break;

        case 5:
            if(state == IDLE || state == IDLE_GBW) preferences.putShort("idleState", state);
            break;

        case 6:
            preferences.putString("SCALE_NAME", "");
            preferences.putString("SCALE_MAC", "");
            break;

        case 7: {
            String mac, name;
            if(xSemaphoreTake(scaleMutex, portMAX_DELAY)) {
                mac = scale_connect_mac;
                name = scale_connect_name;
                xSemaphoreGive(scaleMutex);
            }
            preferences.putString("SCALE_NAME", name);
            preferences.putString("SCALE_MAC", mac);
            break;
        }

        case 8:
            preferences.putString("build_id", "RESET");
            break;

        case 9:   // GbW starting values for a (new) drive type: learned values start over
            putEntry(Menu3[GBW_SPEEDMOD]);
            putEntry(Menu3[GBW_OFFSET]);
            putEntry(Menu3[GBW_SLOW_MG]);
            pdata_set_gbw_k(0);
            break;
    }
}

// GbW: grams per torque work unit, learned per drive type (torque units differ between drives)
static String gbwKKey() { return String("GBWK") + Menu4[SETDRIVETYPE].value; }
float pdata_gbw_k() { return preferences.getFloat(gbwKKey().c_str(), 0.0f); }
void pdata_set_gbw_k(float k) { preferences.putFloat(gbwKKey().c_str(), k); }

// Stored as drive type + 1 (0 = not calibrated). A drive type change makes it invalid by itself;
// it is also cleared explicitly when the type is changed in the menu.
// "calDrive2": the 100 rpm idle + noise table. Boards with only the old 25 rpm table ("calDrive",
// "calibrateArray") count as uncalibrated and get the calibration prompt once.
static int16_t calDrive = -1;   // RAM copy, -1 = not loaded yet

bool pdata_calibration_valid() {
    if(calDrive < 0) calDrive = preferences.getShort("calDrive2", 0);
    return calDrive == Menu4[SETDRIVETYPE].value + 1;
}

void pdata_set_calibration_valid(bool valid) {
    calDrive = valid ? Menu4[SETDRIVETYPE].value + 1 : 0;
    preferences.putShort("calDrive2", calDrive);
}

uint8_t pdata_get_flag(const char* key) {
    return preferences.getUChar(key, 0);
}

void pdata_set_flag(const char* key, uint8_t value) {
    if(preferences.getUChar(key, 0) != value) preferences.putUChar(key, value);
}

