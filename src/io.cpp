// Buttons, encoder and button LED. Controls are identical to the original SG98 firmware:
//
// IDLE / IDLE_GBW: turn = RPM / weight, start = grind, encoder click = menu,
//                  encoder long press = switch between RPM and GbW mode
// GRINDING:        turn = RPM, start = stop (or purge), encoder = stop
// MENU:            turn = scroll / change value, encoder = enter / confirm,
//                  start = back (or cancel the edit)
// Calibrate:       long press the encoder on "Calibrate"
#include <math.h>
#include <JC_Button.h>
#include "io.h"
#include "pong.h"
#include "snake.h"
#include "main.h"
#include "boards/board.h"
#include "drive/drive.h"
#include "drive/drive_recovery.h"
#include "display.h"
#include "encoder.h"
#include "gbw.h"
#include "pdata.h"
#if BOARD_SELFTEST
#include "selftest.h"
#endif

// The board has 10k pull-ups and RC debounce on every input: no internal pull-ups.
static Button enc_button(PIN_ENC_BTN, 25, false);
static Button start_button(PIN_BTN, 25, false);
static QuadEncoder encoder;
Pong pong;
Snake snake;
Game game = Game::Select;
int gameChoice = 0;

static bool longPress = false;

// A button still held at startup is the press that woke the controller (or was held
// while powering on): it must not also act as a click, long press or grind start.
static bool ignoreEncPress = false;
static bool ignoreStartPress = false;

static int16_t encoder_change();
static bool START_BUTTON();
static bool ENC_BUTTON();
static bool pressedLong();
static void menu_edit_value(menuEntry& item);

// Menu wheel direction: turning counter-clockwise (raw count up, encoder_change() < 0) rolls
// the wheel down, so the item ABOVE comes into the highlight. "Invert scrolling" flips it.
static int16_t menuScroll(int16_t steps) {
    return Menu1[INVERT_SCROLL].value ? -steps : steps;
}

// Calibration needs a drive. Without one: back to the main screen, which shows the error,
// and swallow the long press that is still held (its release must not open the menu).
static bool calibrationPossible(bool toIdle) {
    if(commStatus == COMM_CONNECTED) return true;
    error = 101;   // "No drive connection" in the error bar
    state = toIdle ? IDLE : IDLE_GBW;
    enterMenu = false;
    menu1Selected = EXITMENU;
    ignoreEncPress = true;
    disp_updateRequired = true;
    return false;
}

void io_ignore_held_buttons() {
    enc_button.read();
    start_button.read();
    if(enc_button.isPressed()) ignoreEncPress = true;
    if(start_button.isPressed()) ignoreStartPress = true;
}

void io_init() {
    enc_button.begin();
    start_button.begin();
    ignoreEncPress = enc_button.isPressed();
    ignoreStartPress = start_button.isPressed();

    if(!encoder.begin(PIN_ENC_A, PIN_ENC_B)) DBG("encoder: pulse counter init failed\n");

    ledcAttach(PIN_BTN_LED, 2000, 10);
    ledcWrite(PIN_BTN_LED, 0);
}

void do_io() {
    static bool lastIdle = true;          // true = came from IDLE, false = from IDLE_GBW
    static int16_t originalValue = 0;     // value before editing, restored on cancel
    static bool notReleasedYet = false;

    if(display_starting()) {
        // Consume activity behind the splash, including releases after it ends.
        enc_button.read();
        start_button.read();
        ignoreEncPress = enc_button.isPressed();
        ignoreStartPress = start_button.isPressed();
        encoder_change();
        return;
    }

    if(state == IDLE) {
        ledAction(3);
        setRPM += encoder_change() * rpm_scalar;
        setRPM = constrain(setRPM, Menu4[SETMIN].value, Menu4[SETMAX].value);

        if(START_BUTTON() && !longPress && !dimmed) state = GRINDING;

        if(ENC_BUTTON() && !dimmed) {
            notReleasedYet = false;
            if(!longPress) {
                if(!error_needs_ack(error)) state = MENU1;
                lastIdle = true;
                if(error_needs_ack(error)) {   // first click acknowledges the error
                    error = 0;
                    commCounter = 0;
                }
                disp_updateRequired = true;
            }
        } else if(longPress && !notReleasedYet) {   // still holding: switch mode
            state = IDLE_GBW;
            disp_updateRequired = true;
            notReleasedYet = true;
            pdata_write(5);
        }
        longPress = pressedLong();

        if(setRPM != storedSetRPM && millis() - lastActivity > 10000) {
            storedSetRPM = setRPM;
            pdata_write(3);
        }
    }

    if(state == IDLE_GBW) {
        ledAction(3);
        int32_t w = (int32_t)setWeight + encoder_change() * 100;
        setWeight = constrain(w, default_min_weight, default_max_weight);

        if(START_BUTTON() && !longPress) state = GRINDING_GBW;

        if(ENC_BUTTON() && !dimmed) {
            notReleasedYet = false;
            if(!longPress) {
                if(!error_needs_ack(error)) state = MENU1;
                lastIdle = false;
                if(error_needs_ack(error)) {
                    error = 0;
                    commCounter = 0;
                }
                disp_updateRequired = true;
            }
        } else if(longPress && !notReleasedYet) {
            state = IDLE;
            disp_updateRequired = true;
            notReleasedYet = true;
            pdata_write(5);
        }
        longPress = pressedLong() && !dimmed;

        if(setWeight != storedSetWeight && millis() - lastActivity > 10000) {
            storedSetWeight = setWeight;
            pdata_write(3);
        }
    }

    if(state == GRINDING) {
        ledAction(ready_purge ? 4 : 2);   // flash faster once grinding is detected
        setRPM += encoder_change() * rpm_scalar;
        setRPM = constrain(setRPM, Menu4[SETMIN].value, Menu4[SETMAX].value);

        if(START_BUTTON()) state = Menu2[SETBUTTONPURGE].value ? PURGING : IDLE;
        if(ENC_BUTTON()) {
            state = IDLE;
            motor_setRPM = 0;
        }
    }

    if(state == PURGING) {
        ledAction(1);
        setRPM += encoder_change() * rpm_scalar;
        setRPM = constrain(setRPM, Menu4[SETMIN].value, Menu4[SETMAX].value);
        if(START_BUTTON() || ENC_BUTTON()) {
            state = IDLE;
            motor_setRPM = 0;
        }
    }

    if(state == GRINDING_GBW) {
        if(START_BUTTON() || ENC_BUTTON()) {
            state = IDLE_GBW;
            motor_setRPM = 0;
        }
    }

    if(state == MENU1) {
        if(enterMenu && menu1Selected == GAMES) {
            // Stay in MENU1 with a zero motor command. Consume both releases here.
            const bool back = START_BUTTON();
            const bool click = ENC_BUTTON();
            const int steps = encoder_change();
            if(back) {
                if(game == Game::Select) enterMenu = false;
                game = Game::Select;
            } else if(game == Game::Select) {
                if(steps) gameChoice = menuScroll(steps) > 0 ? 1 : 0;
                if(click) {
                    game = gameChoice ? Game::Snake : Game::Pong;
                    snake = Snake{};
                    pong = Pong{};
                    if(game == Game::Snake) snake.tick(millis(), 0, true);
                    else pong.tick(millis(), 0, true);
                }
            } else if(game == Game::Snake ? snake.tick(millis(), steps, click) : pong.tick(millis(), steps, click)) {
                disp_updateRequired = true;
            }
            longPress = false;
            return;
        }
        if(!enterMenu) {
            const int16_t steps = encoder_change();
            if(steps) menu1Selected = menu_step(1, menu1Selected, menuScroll(steps));
            ledAction(0);
        } else {
            menuEntry& item = Menu1[menu1Selected];
            menu_edit_value(item);
            if(menu1Selected == CALIBRATE) ledAction(2);
            else if(menu1Selected == LED_BRIGHTNESS) ledAction(1);   // full on, at the level being set
            else ledAction(0);
        }

        if(START_BUTTON()) {
            if(!enterMenu) {
                menu1Selected = EXITMENU;
                state = lastIdle ? IDLE : IDLE_GBW;
            } else {   // cancel the edit (stay on the item)
                enterMenu = false;
                Menu1[menu1Selected].value = originalValue;
            }
        }

        if(ENC_BUTTON()) {
            if(!enterMenu) {
                if(menu1Selected == PURGESETTINGS) state = MENU2;
                else if(menu1Selected == GBWSETTINGS) state = MENU3;
                else if(menu1Selected == ADVANCED) state = MENU4;
                else if(menu1Selected == EXITMENU) state = lastIdle ? IDLE : IDLE_GBW;
                else enterMenu = true;
                if(menu1Selected == GAMES) game = Game::Select;
                originalValue = Menu1[menu1Selected].value;
            } else {   // confirm
                enterMenu = false;
                if(menu1Selected == ABOUT) {
#if BOARD_SELFTEST
                    const bool rerun = Menu1[ABOUT].value == 1;
#endif
                    Menu1[ABOUT].value = 0;   // an action, not a setting
#if BOARD_SELFTEST
                    if(rerun) {
                        motorOff();
                        selftest_request_rerun();
                        ESP.restart();        // the self-test runs before the app starts
                    }
#endif
                } else if(menu1Selected == MANUAL || menu1Selected == CALIBRATE) {
                    // nothing to store: the manual is just shown, calibrate needs a long press
                } else {
                    pdata_write(2);
                    pdata_normalize();
                }
            }
        } else if(longPress && menu1Selected == CALIBRATE) {
            if(calibrationPossible(lastIdle)) {
                state = CALIBRATING;
                enterMenu = false;
                disp_updateRequired = true;
                notReleasedYet = true;
            }
        }

        longPress = pressedLong();
    }

    if(state == MENU4) {   // Advanced
        ledAction(0);
        if(!enterMenu) {
            const int16_t steps = encoder_change();
            if(steps) menu4Selected = menu_step(4, menu4Selected, menuScroll(steps));
        } else {
            menu_edit_value(Menu4[menu4Selected]);
            if(menu4Selected == SETMAX && Menu4[SETMAX].value < Menu4[SETMIN].value) Menu4[SETMAX].value = Menu4[SETMIN].value;
            if(menu4Selected == SETMIN && Menu4[SETMIN].value > Menu4[SETMAX].value) Menu4[SETMIN].value = Menu4[SETMAX].value;
        }

        if(START_BUTTON()) {
            if(!enterMenu) {
                menu4Selected = RETURN_FROM_ADV;
                state = MENU1;
            } else {
                enterMenu = false;
                Menu4[menu4Selected].value = originalValue;
            }
        }

        if(ENC_BUTTON()) {
            if(!enterMenu) {
                if(menu4Selected == RETURN_FROM_ADV) state = MENU1;
                else enterMenu = true;
                originalValue = Menu4[menu4Selected].value;
            } else {   // confirm
                enterMenu = false;
                if(menu4Selected == RESET) {
                    if(Menu4[RESET].value == 1) {   // controller settings only (the drive: Drive reset)
                        pdata_write(8);   // settings version check on next boot = all defaults
                        motorOff();
                        delay(1000);
                        ESP.restart();
                    }
                } else if(menu4Selected == DRIVE_RESET) {
                    const bool start = Menu4[DRIVE_RESET].value == 1;
                    Menu4[DRIVE_RESET].value = 0;   // an action, not a setting
                    if(start && commStatus == COMM_CONNECTED && drive_reset_supported(drive_type())) {
                        drive_reset_run();   // takes over screen and bus, stays until the power goes
                    }
                } else if(menu4Selected == DRIVE_RECOVERY) {
                    const bool start = Menu4[DRIVE_RECOVERY].value == 1;
                    Menu4[DRIVE_RECOVERY].value = 0;   // an action, not a setting
                    // Only for a drive this firmware can't reach: a connected drive is fine as it is
                    if(start && commStatus != COMM_CONNECTED && drive_recovery_supported(drive_type())) {
                        drive_recovery_run();   // takes over screen and bus, restarts when done
                    }
                } else if(menu4Selected == SETDRIVETYPE) {
                    if(Menu4[SETDRIVETYPE].value != originalValue) {
                        pdata_write(2);
                        pdata_set_calibration_valid(false);   // new drive: calibrate again (asked at first connect)
                        gbw_apply_drive_defaults();           // other grinder: GbW starts over from its best guess
                        pdata_set_flag(JMC_P0600_FLAG, 0);    // JMC P06-00 check: once more, on the new drive
                        motorOff();
                        ESP.restart();    // clean start with the new drive
                    }
                } else {
                    pdata_write(2);
                    pdata_normalize();
                }
            }
        }
    }

    if(state == MENU2) {
        if(!enterMenu) {
            const int16_t steps = encoder_change();
            if(steps) menu2Selected = menu_step(2, menu2Selected, menuScroll(steps));
            ledAction(0);
        } else {
            menu_edit_value(Menu2[menu2Selected]);
            ledAction(menu2Selected == SETBUTTONPURGE && Menu2[SETBUTTONPURGE].value ? 2 : 0);
        }

        if(START_BUTTON()) {
            if(!enterMenu) {
                menu2Selected = RETURN_FROM_PURGE;
                state = MENU1;
            } else {
                enterMenu = false;
                Menu2[menu2Selected].value = originalValue;
            }
        }

        if(ENC_BUTTON()) {
            if(!enterMenu) {
                if(menu2Selected == RETURN_FROM_PURGE) state = MENU1;
                else enterMenu = true;
                originalValue = Menu2[menu2Selected].value;
            } else {
                enterMenu = false;
                pdata_write(2);
            }
        }
    }

    if(state == MENU3) {
        ledAction(0);
        if(!enterMenu) {
            const int16_t steps = encoder_change();
            if(steps) menu3Selected = menu_step(3, menu3Selected, menuScroll(steps));
        } else {
            menu_edit_value(Menu3[menu3Selected]);
            if(menu3Selected == GBW_RPM_SET) {
                const int16_t slowLimit = min(Menu3[GBW_SLOW_RPM].value, Menu4[SETMAX].value);
                Menu3[GBW_RPM_SET].value = constrain(Menu3[GBW_RPM_SET].value, slowLimit, Menu4[SETMAX].value);
            }
            if(menu3Selected == GBW_SLOW_RPM) {
                Menu3[GBW_SLOW_RPM].value = min(Menu3[GBW_SLOW_RPM].value, min(Menu4[SETMAX].value, Menu3[GBW_RPM_SET].value));
            }
        }

        if(START_BUTTON()) {
            if(!enterMenu) {
                menu3Selected = RETURN_FROM_GBW;
                state = MENU1;
            } else {
                enterMenu = false;
                Menu3[menu3Selected].value = originalValue;
            }
        }

        if(ENC_BUTTON()) {
            if(!enterMenu) {
                if(menu3Selected == RETURN_FROM_GBW) state = MENU1;
                else enterMenu = true;
                originalValue = Menu3[menu3Selected].value;
            } else {
                enterMenu = false;
                if(menu3Selected == SAVE_SCALE) {
                    if(Menu3[SAVE_SCALE].value == 0) {   // forget the stored scale
                        pdata_write(6);
                        if(xSemaphoreTake(scaleMutex, portMAX_DELAY)) {
                            scale_connect_mac = "";
                            scale_connect_name = "";
                            xSemaphoreGive(scaleMutex);
                        }
                    } else {                             // only connect to this scale from now on
                        if(xSemaphoreTake(scaleMutex, portMAX_DELAY)) {
                            if(scale_mac != "") {
                                scale_connect_mac = scale_mac;
                                scale_connect_name = scale_name;
                            }
                            xSemaphoreGive(scaleMutex);
                        }
                        pdata_write(7);
                    }
                } else {
                    pdata_write(2);
                }
                pdata_normalize();
            }
        }
    }

    if(state == CAL_PROMPT) {
        ledAction(2);
        if(START_BUTTON()) {           // not now: asked again at the next boot
            state = calPromptReturn;
            lastIdle = state == IDLE;
            disp_updateRequired = true;
        } else if(ENC_BUTTON()) {
            // a short click does nothing: starting needs a deliberate long press
        } else if(longPress) {
            lastIdle = calPromptReturn == IDLE;
            if(calibrationPossible(lastIdle)) {
                state = CALIBRATING;
                enterMenu = false;
                notReleasedYet = true;     // its release must not cancel the run
                disp_updateRequired = true;
            }
        }
        longPress = pressedLong();
    }

    if(state == CALIBRATING) {
        longPress = false;
        if(ENC_BUTTON()) {
            if(notReleasedYet) notReleasedYet = false;   // release of the long press that started it
            else {
                motorOff();
                error = 102;
                state = lastIdle ? IDLE : IDLE_GBW;
                enterMenu = false;
            }
        }
        if(START_BUTTON()) {
            motorOff();
            error = 102;
            state = lastIdle ? IDLE : IDLE_GBW;
            enterMenu = false;
        }
        ledAction(1);
    }
}

static void menu_edit_value(menuEntry& item) {
    const int32_t v = item.value + (int32_t)encoder_change() * item.scalar;
    item.value = constrain(v, item.minValue, item.maxValue);
}

static bool pressedLong() {
    if(ignoreEncPress) return false;
    return enc_button.pressedFor(LONGPRESS);
}

// Encoder clicks since the last call (positive = original SG98 direction).
static int16_t encoder_change() {
    static int32_t base = 0;   // raw count of the last registered click
    // A click counts once the knob is a whole detent away from the last one: a contact that
    // chatters by a count or so at rest never registers. (Rounding to the nearest detent put
    // the step only 1 count from a rest position on 2-count encoders (V1), so chatter flipped
    // the value back and forth and every flip counted as activity: the sleep timer never ran out.)
    const int32_t detents = (encoder.count() - base) / ENC_COUNTS_PER_DETENT;   // toward zero
    if(detents == 0) return 0;
    base += detents * ENC_COUNTS_PER_DETENT;
    markActivity("knob turned");
    disp_updateRequired = true;
    return (int16_t)(-detents * ENC_DIRECTION);
}

// Edge detection on release, like the original: each call reads the button once.
static bool ENC_BUTTON() {
    enc_button.read();
    if(enc_button.wasReleased()) {
        markActivity("knob pressed");
        if(ignoreEncPress) { ignoreEncPress = false; return false; }
        disp_updateRequired = true;
        return true;
    }
    return false;
}

static bool START_BUTTON() {
    start_button.read();
    if(start_button.wasReleased()) {
        markActivity("START pressed");
        if(ignoreStartPress) { ignoreStartPress = false; return false; }
        disp_updateRequired = true;
        return true;
    }
    return false;
}

void ledAction(uint8_t type) {
    static uint8_t lastType = 0;
    static unsigned long lastFlash = 0;
    static uint16_t lastLedValue = 0xFFFF;
    static bool ledOn = true;
    static float cosValue = 0;
    uint16_t ledValue = 0;

    if(type == 1) ledValue = 1023;

    if(type == 2 || type == 4 || type == 5) {   // flashing
        const unsigned long period = type == 2 ? flashTime : (type == 4 ? fastFlashTime : fastestFlashTime);
        if(lastType != type) {
            ledOn = true;
            lastFlash = millis();
        }
        if(millis() - lastFlash > period) {
            ledOn = !ledOn;
            lastFlash = millis();
        }
        ledValue = ledOn ? 1023 : 0;
    }

    if(type == 3) {   // fading
        if(lastType != type) {
            cosValue = lastType == 1 ? 2 * PI : PI;   // continue from the current brightness
            lastFlash = millis();
        }
        if(cosValue > 3 * PI) cosValue = PI;
        cosValue += ((millis() - lastFlash) / (float)fadeTime) * PI;
        ledValue = ((cos(cosValue) + 1) * 1023) / 2;
        lastFlash = millis();
    }

    if(type >= 100 && type <= 200) ledValue = (type - 100) * 10;   // direct %

    // ledValue 0..1023 is the pattern; the setting scales it on the perceptual curve. Compared
    // after scaling, so a changed setting shows at once (also while it is being edited).
    const float maxShare = perceptual_pwm(Menu1[LED_BRIGHTNESS].value, 1023) / 1023.f;
    const uint16_t pwm = (uint16_t)lroundf(ledValue * maxShare);
    if(pwm != lastLedValue) {
        ledcWrite(PIN_BTN_LED, pwm);
        lastLedValue = pwm;
    }
    lastType = type;
}
