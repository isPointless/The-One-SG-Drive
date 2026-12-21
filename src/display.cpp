// Screens (LVGL). Same screens and layout ideas as the original 280x240 version, fitted to 320x170:
//
//   +--------------------------------------------+
//   |  [error bar]                               |
//   |        1000  RPM          (or gauge right) |
//   |  ================ divider ================ |
//   |  Drive                              Purge  |
//   |  Connected                        Enabled  |
//   +--------------------------------------------+
//
// Each screen is built once when it is entered; after that only label texts/values are
// changed when they differ, so LVGL redraws just those small areas. No theme. A few short,
// cheap animations (positions/widths only, no opacity layers): the menu wheel, the option
// selector and the progress bars.
//
// Menu: a wheel. The items sit on the left arc of a circle whose centre is ~20 mm from the
// left edge of the active area; the selected item is the leftmost point, inside a fixed
// highlight, the others curve away to the right and fade out. Turning rolls the wheel.
#include "display.h"
#include "pong.h"
#include "snake.h"
#include <lvgl.h>
#include <stdio.h>
#include "lcd.h"
#include "main.h"
#include "gbw.h"
#include "drive/drive.h"
#include "boards/board.h"
#include "definitions.h"
#include "ui_safe.h"
#if BOARD_SELFTEST
#include "selftest.h"
#endif
#include "pdata.h"
#include "build_id.h"

bool dimmed = false;
volatile bool disp_updateRequired = true;

namespace {
// ---- look ----
#define FONT_S   (&lv_font_montserrat_14)
#define FONT_M   (&lv_font_montserrat_16)
#define FONT_L   (&lv_font_montserrat_20)
#define FONT_XL  (&lv_font_montserrat_24)
#define FONT_BIG (&lv_font_montserrat_48)
#define FONT_XS  (&lv_font_montserrat_12)

lv_color_t WHITE, BLACK, GREEN, RED, YELLOW, NAVY, GRAY, DARK, LIGHT;

// Theme = the UI accent only (highlight, selected values, bars, divider). Status colours
// (connected / fault / imminent) keep their meaning in every theme. Changing it costs one
// screen rebuild, nothing else. Order = OPT_THEME in main.cpp.
const uint32_t THEMES[THEME_COUNT] = {0x4AFF4A, 0x3FA9FF, 0x2EE6D6, 0xFFB020, 0xFF5C8A, 0xB57CFF, 0xE8E8E8};
lv_color_t ACCENT, ACCENT_BG, ACCENT_FADE;   // accent, highlight fill (~20 %), divider ends (70 %)
int appliedTheme = -1;

void applyTheme(int t) {
    t = constrain(t, 0, THEME_COUNT - 1);
    ACCENT = lv_color_hex(THEMES[t]);
    ACCENT_BG = lv_color_mix(ACCENT, lv_color_hex(0x000000), 51);     // solid: no blending at runtime
    ACCENT_FADE = lv_color_mix(ACCENT, lv_color_hex(0x000000), 179);
    appliedTheme = t;
}

void initColors() {
    WHITE = lv_color_hex(0xFFFFFF);
    BLACK = lv_color_hex(0x000000);
    GREEN = lv_color_hex(0x4AFF4A);   // original COLOR_GREEN 0x4fe9
    RED = lv_color_hex(0xEF0018);     // original COLOR_RED 0xe803
    YELLOW = lv_color_hex(0xE7FF00);  // original COLOR_YELLOW 0xe7e0
    NAVY = lv_color_hex(0x000084);    // original COLOR_NAVY 0x0010
    GRAY = lv_color_hex(0x848484);    // faded menu items
    DARK = lv_color_hex(0x303030);    // gauge background, tracks
    LIGHT = lv_color_hex(0xC8C8C8);   // unselected text
}

// ---- layout (pixels) ----
// Designed on the V2 panel (320x170); other panels (V1: 280x240) keep the same rhythm: the
// footer stays at the same distance from the bottom, everything above it is centred in the
// extra height (UI_DY) and horizontal positions scale with the width.
constexpr lv_coord_t UI_DY = (LCD_HEIGHT - 170) / 2;   // 0 on V2
// Vertical rhythm of the main screens: error bar (when shown) 3..33, main value 38..~88,
// divider at 107, statuses below. The main value sits centred in the space above the line.
constexpr lv_coord_t BIG_Y = 38 + UI_DY;  // main value
constexpr lv_coord_t BIG_RIGHT = LCD_WIDTH * 196 / 320;   // right edge of right-aligned main values
constexpr lv_coord_t DIVIDER_Y = LCD_HEIGHT - 63;         // room between the line and the statuses
constexpr lv_coord_t FOOT_TITLE_Y = DIVIDER_Y + 14;
constexpr lv_coord_t FOOT_VALUE_Y = DIVIDER_Y + 32;
constexpr lv_coord_t WIDE = LCD_WIDTH - 20;               // widest centred controls
// The bezel rounds the panel corners: anything near a corner keeps this much extra distance
constexpr lv_coord_t FOOT_X = 22;
constexpr lv_coord_t GBW_VALUE_Y = 34 + UI_DY;     // GbW idle: target + scale values ...
constexpr lv_coord_t GBW_CAPTION_Y = 86 + UI_DY;   // ... and their captions, clear of the divider
// Running screens: gauge centred in the right half (and above the divider); a taller panel
// gets a bigger gauge
constexpr lv_coord_t GAUGE_SIZE = LCD_HEIGHT > 200 ? 116 : 96;
constexpr lv_coord_t GAUGE_X = LCD_WIDTH * 3 / 4 - GAUGE_SIZE / 2;
constexpr lv_coord_t GAUGE_Y = LCD_HEIGHT > 200 ? (DIVIDER_Y - GAUGE_SIZE) / 2 : 6;

// Menu wheel. Centre per board (UI_WHEEL_CX; V2: 1.9" 170x320, 0.1335 mm/px -> 20 mm = 150 px).
constexpr float WHEEL_CX = UI_WHEEL_CX;
constexpr float WHEEL_CY = LCD_HEIGHT / 2.0f;
constexpr float WHEEL_R = WHEEL_CX - 14.0f;         // selected item starts at x = 14
constexpr float WHEEL_STEP = 14.5f * PI / 180.0f;   // angle between two items
constexpr bool WHEEL_TALL = LCD_HEIGHT > 200;       // taller panel: one more item each side
constexpr int WHEEL_ROWS = WHEEL_TALL ? 11 : 9;     // items around the selected one
constexpr float WHEEL_VISIBLE = WHEEL_TALL ? 4.2f : 3.2f;   // further away = hidden
constexpr uint16_t WHEEL_ANIM_MS = 170;
constexpr lv_coord_t PILL_H = 36;
constexpr uint16_t SLIDE_MS = 160;                  // option selector / bars

enum Screen { SCR_NONE, SCR_IDLE, SCR_GBW_IDLE, SCR_GRIND, SCR_GRIND_GBW, SCR_CAL, SCR_MENU, SCR_VALUE, SCR_CAL_PROMPT };

struct Widgets {
    lv_obj_t* big;        // main value
    lv_obj_t* unit;
    lv_obj_t* side;       // secondary value
    lv_obj_t* gauge;
    lv_obj_t* gaugeText;
    lv_obj_t* gaugeCaption;
    float gaugeShown;     // smoothed gauge value (display only)
    lv_obj_t* footL;      // status below "Drive"
    lv_obj_t* footR;      // status below "Purge"/"Scale"/"Step"
    lv_obj_t* batt;       // scale battery icon left of the "Scale" title (GbW screens)
    lv_obj_t* battFill;
    int battShown;        // level the icon shows (-1 = hidden)
    uint32_t battAt;      // when it was last redrawn
    lv_obj_t* carName;    // option carousel (lists with more than 3 options, e.g. Theme)
    lv_obj_t* carDots[THEME_COUNT];
    int carCount;
    int carSel;
    lv_obj_t* rows[WHEEL_ROWS];   // menu wheel, [WHEEL_ROWS / 2] = selected
    lv_obj_t* pillValue;  // value of the selected menu item, inside the highlight
    lv_obj_t* header;     // menu name + position, top right
    lv_obj_t* seg;        // option selector: track, sliding thumb, labels
    lv_obj_t* thumb;
    lv_obj_t* segLabels[3];
    lv_coord_t segW;
    int segCount;
    int segSel;
    lv_obj_t* barFill;    // progress / value bar
    lv_coord_t barW;
    lv_obj_t* info1;
    lv_obj_t* info2;
};

lv_obj_t* screen = nullptr;
lv_obj_t* host = nullptr;   // where label() & co. create objects: the screen, or the hero panel

// Menu wheel state (the animation variable is a plain int, not an object: deleted by hand)
int wheelMenu = 0, wheelSel = -1;
float wheelOffset = 0;        // in items: 0 = at rest, +1 = drawn one item further down
int32_t wheelAnimVar = 0;
lv_obj_t* errorBar = nullptr;
Widgets w = {};
Screen current = SCR_NONE;
int currentKey = -1;

// ---- helpers ----
void noScroll(lv_obj_t* o) {
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
}

lv_obj_t* label(const lv_font_t* font, lv_color_t color, const char* text = "") {
    lv_obj_t* l = lv_label_create(host ? host : screen);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, color, 0);
    lv_label_set_text(l, text);
    return l;
}

// Width that fits a row from y to y + h between the rounded corners, keeping at least
// minSide px from each side edge (V2, square corners: always LCD_WIDTH - 2 * minSide)
lv_coord_t safeWidth(lv_coord_t y, lv_coord_t h, lv_coord_t minSide) {
    return LCD_WIDTH - 2 * max<lv_coord_t>(minSide, ui_row_inset(y, h) + 3);
}

// Text centred near the top edge (offset from the top) or the bottom edge (offset from the
// bottom): as wide as the rounded corners allow there, wrapped rather than cut off.
lv_obj_t* edgeText(lv_obj_t* l, bool bottom, lv_coord_t offset) {
    const lv_coord_t h = lv_font_get_line_height(lv_obj_get_style_text_font(l, 0));
    const lv_coord_t y = bottom ? LCD_HEIGHT - offset - h : offset;
    lv_label_set_long_mode(l, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(l, safeWidth(y, h, 6));
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(l, bottom ? LV_ALIGN_BOTTOM_MID : LV_ALIGN_TOP_MID, 0, bottom ? -offset : offset);
    return l;
}

void setText(lv_obj_t* l, const char* text) {
    if(strcmp(lv_label_get_text(l), text) != 0) lv_label_set_text(l, text);
}

void setColor(lv_obj_t* l, lv_color_t c) {
    if(lv_obj_get_style_text_color(l, 0).full != c.full) lv_obj_set_style_text_color(l, c, 0);
}

void setFont(lv_obj_t* l, const lv_font_t* f) {
    if(lv_obj_get_style_text_font(l, 0) != f) lv_obj_set_style_text_font(l, f, 0);
}

// ---- small animation helpers (one property, ease-out) ----
void animTo(void* var, lv_anim_exec_xcb_t exec, int32_t from, int32_t to, uint16_t ms) {
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, var);
    lv_anim_set_exec_cb(&a, exec);
    lv_anim_set_values(&a, from, to);
    lv_anim_set_time(&a, ms);
    lv_anim_set_path_cb(&a, lv_anim_path_ease_out);
    lv_anim_start(&a);   // replaces a running animation of the same property
}

void setObjX(void* o, int32_t v) { lv_obj_set_x((lv_obj_t*)o, v); }
void setObjW(void* o, int32_t v) { lv_obj_set_width((lv_obj_t*)o, v); }

lv_obj_t* box(lv_obj_t* parent, lv_coord_t x, lv_coord_t y, lv_coord_t wdt, lv_coord_t h, lv_color_t bg) {
    lv_obj_t* o = lv_obj_create(parent);
    noScroll(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, wdt, h);
    lv_obj_set_style_bg_color(o, bg, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(o, h / 2, 0);
    return o;
}

// ---- progress / value bar: dark track with a green fill that slides ----
void bar(lv_coord_t x, lv_coord_t y, lv_coord_t wdt, lv_coord_t h) {
    lv_obj_t* track = box(screen, x, y, wdt, h, DARK);
    w.barFill = box(track, 0, 0, 0, h, ACCENT);
    w.barW = wdt;
}

void setBar(float frac) {
    const lv_coord_t target = (lv_coord_t)(constrain(frac, 0.0f, 1.0f) * w.barW);
    const lv_coord_t now = lv_obj_get_style_width(w.barFill, 0);
    if(target != now) animTo(w.barFill, setObjW, now, target, SLIDE_MS);
}

// ---- option selector: segments in a dark track, a green thumb slides to the chosen one ----
void segments(lv_coord_t y, lv_coord_t wdt, lv_coord_t h, int count, const char* const* names, const lv_font_t* font) {
    w.segCount = min(count, 3);
    w.segW = wdt / w.segCount;
    w.segSel = -1;
    w.seg = box(screen, 0, y, w.segW * w.segCount, h, DARK);
    lv_obj_align(w.seg, LV_ALIGN_TOP_MID, 0, y);
    w.thumb = box(w.seg, 3, 3, w.segW - 6, h - 6, ACCENT);
    for(int i = 0; i < w.segCount; i++) {
        lv_obj_t* l = lv_label_create(w.seg);
        lv_obj_set_style_text_font(l, font, 0);
        lv_obj_set_style_text_color(l, LIGHT, 0);
        lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_set_width(l, w.segW - 8);
        lv_label_set_long_mode(l, LV_LABEL_LONG_DOT);
        lv_label_set_text(l, names[i]);
        lv_obj_align(l, LV_ALIGN_LEFT_MID, i * w.segW + 4, 0);
        w.segLabels[i] = l;
    }
}

void setSegment(int sel) {
    if(sel == w.segSel || sel < 0 || sel >= w.segCount) return;
    const lv_coord_t x = 3 + sel * w.segW;
    if(w.segSel < 0) lv_obj_set_x(w.thumb, x);   // first show: no slide
    else animTo(w.thumb, setObjX, lv_obj_get_style_x(w.thumb, 0), x, SLIDE_MS);
    for(int i = 0; i < w.segCount; i++) {
        lv_obj_set_style_text_color(w.segLabels[i], i == sel ? BLACK : LIGHT, 0);
    }
    w.segSel = sel;
}

// ---- option carousel (more than 3 options): name in the middle, arrows, a dot per option ----
void carousel(lv_coord_t y, int count, const char* const* names) {
    w.carCount = min(count, THEME_COUNT);
    w.carSel = -1;
    w.carName = label(FONT_XL, ACCENT);
    lv_obj_set_width(w.carName, 200);
    lv_obj_set_style_text_align(w.carName, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(w.carName, LV_ALIGN_TOP_MID, 0, y);
    lv_obj_align(label(FONT_L, GRAY, LV_SYMBOL_LEFT), LV_ALIGN_TOP_LEFT, 34, y + 2);
    lv_obj_align(label(FONT_L, GRAY, LV_SYMBOL_RIGHT), LV_ALIGN_TOP_RIGHT, -34, y + 2);
    constexpr lv_coord_t DOT = 8, GAP = 10;
    const lv_coord_t x0 = (LCD_WIDTH - (w.carCount * DOT + (w.carCount - 1) * GAP)) / 2;
    for(int i = 0; i < w.carCount; i++) w.carDots[i] = box(screen, x0 + i * (DOT + GAP), y + 40, DOT, DOT, DARK);
}

void setCarousel(int sel, const char* const* names) {
    if(sel == w.carSel || sel < 0 || sel >= w.carCount) return;
    setText(w.carName, names[sel]);
    for(int i = 0; i < w.carCount; i++) lv_obj_set_style_bg_color(w.carDots[i], i == sel ? ACCENT : DARK, 0);
    w.carSel = sel;
}

lv_obj_t* hint(const char* text) {
    return edgeText(label(FONT_XS, GRAY, text), true, 6);
}

// Places `unit` so its baseline lines up with the baseline of `value`.
lv_coord_t baselineY(lv_coord_t valueY, const lv_font_t* valueFont, const lv_font_t* unitFont) {
    return valueY + (valueFont->line_height - valueFont->base_line) - (unitFont->line_height - unitFont->base_line);
}

// Big right-aligned value with a unit after it (RPM / weight)
void bigValueWithUnit(const char* unitText, lv_coord_t right = BIG_RIGHT) {
    w.big = label(FONT_BIG, WHITE);
    lv_obj_set_width(w.big, right);
    lv_obj_set_style_text_align(w.big, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_pos(w.big, 0, BIG_Y);
    w.unit = label(FONT_XL, GRAY, unitText);
    lv_obj_set_pos(w.unit, right + 10, baselineY(BIG_Y, FONT_BIG, FONT_XL));
}

// Accent line with two status columns below it (titles grey, statuses in their colour).
// The line is full accent colour in the middle and fades out towards both ends: two halves
// with a horizontal gradient each. Drawn once per screen, so the gradient costs nothing later.
// Idle/running screens: one value column (big value + small "g", caption below), centred at
// screen centre + dx. Flex keeps the pair centred whatever the number of digits.
lv_obj_t* valueColumn(lv_coord_t dx, const char* caption, lv_color_t color, const char* unitText = "g",
                      lv_coord_t valueY = GBW_VALUE_Y, lv_coord_t captionY = GBW_CAPTION_Y) {
    lv_obj_t* row = lv_obj_create(host ? host : screen);
    noScroll(row);
    lv_obj_set_size(row, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    lv_obj_set_style_pad_column(row, 5, 0);
    lv_obj_align(row, LV_ALIGN_TOP_MID, dx, valueY);
    lv_obj_t* value = lv_label_create(row);
    lv_obj_set_style_text_font(value, FONT_BIG, 0);
    lv_obj_set_style_text_color(value, color, 0);
    lv_label_set_text(value, "");
    lv_obj_t* unit = lv_label_create(row);
    lv_obj_set_style_text_font(unit, FONT_L, 0);
    lv_obj_set_style_text_color(unit, GRAY, 0);
    lv_obj_set_style_pad_bottom(unit, FONT_BIG->base_line - FONT_L->base_line, 0);
    lv_label_set_text(unit, unitText);
    lv_obj_align(label(FONT_XS, GRAY, caption), LV_ALIGN_TOP_MID, dx, captionY);
    return value;
}

// Scale battery icon: outline + fill + terminal nub, like a phone. Only redrawn when the level
// changed noticeably, at most every BATT_REDRAW_MS - not with every weight message.
constexpr lv_coord_t BATT_W = 21, BATT_H = 11, BATT_FILL_MAX = BATT_W - 4;   // fill: 1 px border + 1 px gap each side
constexpr uint32_t BATT_REDRAW_MS = 10000;
constexpr int BATT_STEP = 5;   // % change that counts as "noticeable"

void batteryIcon(lv_coord_t rightEdge, lv_coord_t y) {
    w.batt = lv_obj_create(screen);
    noScroll(w.batt);
    lv_obj_set_size(w.batt, BATT_W + 2, BATT_H);
    lv_obj_set_pos(w.batt, rightEdge - (BATT_W + 2), y);
    lv_obj_t* body = box(w.batt, 0, 0, BATT_W, BATT_H, BLACK);
    lv_obj_set_style_radius(body, 2, 0);
    lv_obj_set_style_border_width(body, 1, 0);
    lv_obj_set_style_border_color(body, GRAY, 0);
    // Children are placed from INSIDE the parent's border: (1, 1) = 1 px gap after the 1 px border
    w.battFill = box(body, 1, 1, 1, BATT_H - 4, GREEN);
    lv_obj_set_style_radius(w.battFill, 1, 0);
    lv_obj_t* nub = box(w.batt, BATT_W, (BATT_H - 5) / 2, 2, 5, GRAY);
    lv_obj_set_style_radius(nub, 1, 0);
    lv_obj_add_flag(w.batt, LV_OBJ_FLAG_HIDDEN);
    w.battShown = -1;
}

void updateBatteryIcon() {
    if(!w.batt) return;
    const int level = scaleStatus == SCALE_CONNECTED ? scale.getBatteryLevel() : -1;
    if(level < 0) {
        if(w.battShown >= 0) {
            lv_obj_add_flag(w.batt, LV_OBJ_FLAG_HIDDEN);
            w.battShown = -1;
        }
        return;
    }
    const bool first = w.battShown < 0;
    if(!first && (abs(level - w.battShown) < BATT_STEP || millis() - w.battAt < BATT_REDRAW_MS)) return;
    w.battShown = level;
    w.battAt = millis();
    const lv_color_t c = level > 50 ? GREEN : level > 20 ? YELLOW : RED;
    lv_obj_set_width(w.battFill, max<lv_coord_t>(1, BATT_FILL_MAX * level / 100));
    lv_obj_set_style_bg_color(w.battFill, c, 0);
    if(first) lv_obj_clear_flag(w.batt, LV_OBJ_FLAG_HIDDEN);
}

void footer(const char* leftTitle, const char* rightTitle, bool scaleBattery = false) {
    constexpr lv_coord_t LINE_W = LCD_WIDTH * 9 / 10, LINE_H = 3;
    const lv_coord_t x0 = (LCD_WIDTH - LINE_W) / 2;
    // Both halves have round caps; they overlap by one cap in the middle, so the inner caps
    // are covered and the line looks like one piece with round ends.
    for(int half = 0; half < 2; half++) {
        const lv_coord_t x = half ? x0 + LINE_W / 2 - LINE_H : x0;
        lv_obj_t* seg = box(screen, x, DIVIDER_Y, LINE_W / 2 + LINE_H, LINE_H, half ? ACCENT : ACCENT_FADE);
        lv_obj_set_style_radius(seg, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_grad_color(seg, half ? ACCENT_FADE : ACCENT, 0);
        lv_obj_set_style_bg_grad_dir(seg, LV_GRAD_DIR_HOR, 0);
    }

    lv_obj_align(label(FONT_S, GRAY, leftTitle), LV_ALIGN_TOP_LEFT, FOOT_X, FOOT_TITLE_Y);
    w.footL = label(FONT_M, LIGHT);   // auto size: never wraps
    lv_obj_align(w.footL, LV_ALIGN_TOP_LEFT, FOOT_X, FOOT_VALUE_Y);
    if(rightTitle) {
        lv_obj_align(label(FONT_S, GRAY, rightTitle), LV_ALIGN_TOP_RIGHT, -FOOT_X, FOOT_TITLE_Y);
        w.footR = label(FONT_M, LIGHT);
        lv_obj_align(w.footR, LV_ALIGN_TOP_RIGHT, -FOOT_X, FOOT_VALUE_Y);
        if(scaleBattery) {   // left of the title, vertically centred on it
            lv_point_t size;
            lv_txt_get_size(&size, rightTitle, FONT_S, 0, 0, LV_COORD_MAX, LV_TEXT_FLAG_NONE);
            const lv_coord_t titleY = FOOT_TITLE_Y + (lv_font_get_line_height(FONT_S) - BATT_H) / 2;
            batteryIcon(LCD_WIDTH - FOOT_X - size.x - 6, titleY);
        }
    }
}

// Ring gauge in the right half: themed track (like the menu highlight), rounded indicator,
// value in the middle and a small caption inside the opening at the bottom.
void gauge(const char* caption) {
    w.gauge = lv_arc_create(screen);
    lv_obj_clear_flag(w.gauge, LV_OBJ_FLAG_CLICKABLE);
    noScroll(w.gauge);
    lv_obj_set_size(w.gauge, GAUGE_SIZE, GAUGE_SIZE);
    lv_obj_set_pos(w.gauge, GAUGE_X, GAUGE_Y);
    lv_arc_set_bg_angles(w.gauge, 135, 45);   // 270 degrees, open at the bottom
    lv_arc_set_range(w.gauge, 0, 100);
    lv_arc_set_value(w.gauge, 0);
    const lv_part_t parts[] = {LV_PART_MAIN, LV_PART_INDICATOR};
    for(lv_part_t part : parts) {
        lv_obj_set_style_arc_width(w.gauge, 9, part);
        lv_obj_set_style_arc_opa(w.gauge, LV_OPA_COVER, part);
        lv_obj_set_style_arc_rounded(w.gauge, true, part);
    }
    lv_obj_set_style_arc_color(w.gauge, ACCENT_BG, LV_PART_MAIN);
    lv_obj_set_style_arc_color(w.gauge, ACCENT, LV_PART_INDICATOR);

    w.gaugeText = lv_label_create(w.gauge);
    lv_obj_set_style_text_font(w.gaugeText, FONT_XL, 0);
    lv_obj_set_style_text_color(w.gaugeText, WHITE, 0);
    lv_label_set_text(w.gaugeText, "");
    lv_obj_align(w.gaugeText, LV_ALIGN_CENTER, 0, -4);

    w.gaugeCaption = lv_label_create(w.gauge);
    lv_obj_set_style_text_font(w.gaugeCaption, FONT_XS, 0);
    lv_obj_set_style_text_color(w.gaugeCaption, GRAY, 0);
    lv_label_set_text(w.gaugeCaption, caption);
    lv_obj_align(w.gaugeCaption, LV_ALIGN_CENTER, 0, 22);
}

// Left half: big live value with caption, thin line between the halves (as on the GbW screen).
// No error bar while running, so the rpm sits level with the gauge: its caption on the gauge
// caption's line, the digits raised to leave the same gap above it as the gauge value has,
// the separator centred on the gauge.
void runningLayout(const char* gaugeCaption) {
    constexpr lv_coord_t GAUGE_CY = GAUGE_Y + GAUGE_SIZE / 2;
    w.big = valueColumn(-LCD_WIDTH / 4, "RPM", WHITE, "", GAUGE_CY - 38, GAUGE_CY + 22 - 7);
    box(screen, LCD_WIDTH / 2 - 1, GAUGE_CY - 23, 2, 46, DARK);
    gauge(gaugeCaption);
}

void setGauge(int16_t value, lv_color_t color) {
    value = constrain(value, 0, 100);
    if(lv_arc_get_value(w.gauge) != value) lv_arc_set_value(w.gauge, value);
    if(lv_obj_get_style_arc_color(w.gauge, LV_PART_INDICATOR).full != color.full) {
        lv_obj_set_style_arc_color(w.gauge, color, LV_PART_INDICATOR);
    }
}

// ---- texts ----
const char* commStatusText(SYSTEM_STATUS s) {
    switch(s) {
        case MOTOR_NOT_CONNECTED: return "Disconnected";
        case MOTOR_NOT_READY: return "Starting up..";
        case MOTOR_READY: return "Connected";
        case MOTOR_ENABLED: return "Enabled";
        case MOTOR_FAULT: return "Fault";
        default: return "UNKNOWN";
    }
}

lv_color_t commStatusColor(SYSTEM_STATUS s) {
    switch(s) {
        case MOTOR_NOT_READY: return YELLOW;
        case MOTOR_READY:
        case MOTOR_ENABLED: return GREEN;
        case MOTOR_NOT_CONNECTED:
        case MOTOR_FAULT: return RED;
        default: return WHITE;
    }
}

const char* scaleStatusText(SCALE_STATUS s) {
    switch(s) {
        case SCALE_DISCONNECTED: return "Disconnected";
        case SCALE_CONNECTED: return "Connected";
        case SCALE_CONNECTING: return "Connecting..";
        case SCALE_LOST: return "Lost..";
        default: return "UNKNOWN";
    }
}

lv_color_t scaleStatusColor(SCALE_STATUS s) {
    switch(s) {
        case SCALE_CONNECTED: return GREEN;
        case SCALE_DISCONNECTED: return RED;
        case SCALE_CONNECTING:
        case SCALE_LOST: return YELLOW;
        default: return WHITE;
    }
}

const char* errorText(uint8_t e) {
    switch(e) {
        case 1: return "Drive connection failed";
        case 2: return "Drive connection lost";
        case 3: return "Drive fault";
        case 4: return "Drive packet loss";
        case 6: return "Motor stalled..";
        case 7: return "Write error, please reboot all";
        case 8: return "First use, reboot drive";
        case 9: return "Wrong drive type selected?";
        case 10: return "Drive setup check failed";
        case 101: return "No drive connection";
        case 102: return "Calibration cancelled";
        case 104: return "Scale connection lost";
        case 105: return "No output after 3s";
        case 106: return "No scale connected";
        case 107: return "Please Reboot Drive";
        case 108: return "Out of beans: START adds rest";   // click = cancel
        default: return "Unknown Error";
    }
}

void footDrive() {
    setText(w.footL, commStatusText(currentStatus));
    setColor(w.footL, commStatusColor(currentStatus));
}

void footScale() {
    setText(w.footR, scaleStatusText(scaleStatus));
    setColor(w.footR, scaleStatusColor(scaleStatus));
    updateBatteryIcon();   // battery as an icon next to the title, redrawn rarely
}

// ---- menu wheel ----
const char* menuTitle(int menuNum) {
    switch(menuNum) {
        case 2: return "PURGE";
        case 3: return "GRIND BY WEIGHT";
        case 4: return "ADVANCED";
        default: return "SETTINGS";
    }
}

// Settings where 0 means "not used": shown as "off" everywhere, not as 0
bool showsOff(int menuNum, int idx, int value) {
    return value == 0 && ((menuNum == 1 && (idx == SETSLEEP || idx == LED_BRIGHTNESS)) ||
                          (menuNum == 2 && (idx == AUTO_OFF_TIME || idx == SETPURGERPM || idx == SETPURGEREVERSE)));
}

bool isBackItem(int menuNum, int idx) {
    return (menuNum == 1 && idx == EXITMENU) || (menuNum == 2 && idx == RETURN_FROM_PURGE) ||
           (menuNum == 3 && idx == RETURN_FROM_GBW) || (menuNum == 4 && idx == RETURN_FROM_ADV);
}

// Short value shown next to the selected item (empty = nothing to show)
void itemValueText(int menuNum, int idx, char* buf, size_t n, lv_color_t* color) {
    const menuEntry& it = menu_by_num(menuNum)[idx];
    buf[0] = 0;
    *color = ACCENT;
    if(menuNum == 1 && (idx == PURGESETTINGS || idx == GBWSETTINGS || idx == ADVANCED || idx == GAMES)) { snprintf(buf, n, LV_SYMBOL_RIGHT); *color = LIGHT; return; }
    if(isBackItem(menuNum, idx)) { snprintf(buf, n, LV_SYMBOL_LEFT); *color = LIGHT; return; }
    if(menuNum == 1 && idx == CALIBRATE) {
        const bool ok = pdata_calibration_valid();
        snprintf(buf, n, "%s", ok ? "done" : "needed");
        *color = ok ? ACCENT : YELLOW;
        return;
    }
    if((menuNum == 1 && (idx == ABOUT || idx == MANUAL)) || (menuNum == 4 && (idx == RESET || idx == DRIVE_RECOVERY || idx == DRIVE_RESET)) ||
       (menuNum == 3 && idx == SAVE_SCALE)) return;
    if(it.options) {
        const int i = it.value - it.minValue;
        if(i >= 0 && i <= it.maxValue - it.minValue) snprintf(buf, n, "%s", it.options[i]);
        return;
    }
    if(showsOff(menuNum, idx, it.value)) {
        snprintf(buf, n, "off");
        return;
    }
    if(it.unit && *it.unit) snprintf(buf, n, "%d %s", it.value, it.unit);
    else snprintf(buf, n, "%d", it.value);
}

// Places every row on the arc for the current wheelOffset: position, colour and fade.
void layoutWheel() {
    const lv_coord_t lineH = lv_font_get_line_height(FONT_L);
    for(int i = 0; i < WHEEL_ROWS; i++) {
        const float p = (i - WHEEL_ROWS / 2) + wheelOffset;   // distance from the selected slot, in items
        const float d = fabsf(p);
        lv_obj_t* row = w.rows[i];
        if(d >= WHEEL_VISIBLE) {
            lv_obj_add_flag(row, LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_clear_flag(row, LV_OBJ_FLAG_HIDDEN);
        const float a = p * WHEEL_STEP;
        lv_obj_set_pos(row, (lv_coord_t)lroundf(WHEEL_CX - WHEEL_R * cosf(a)),
                       (lv_coord_t)lroundf(WHEEL_CY + WHEEL_R * sinf(a)) - lineH / 2);
        const float t = d > 1.0f ? 1.0f : d;
        lv_obj_set_style_text_color(row, lv_color_mix(LIGHT, WHITE, (uint8_t)(t * 255)), 0);
        lv_obj_set_style_text_opa(row, (lv_opa_t)(255 - d * (215.0f / WHEEL_VISIBLE)), 0);
    }
}

void wheelAnimCb(void*, int32_t v) {
    wheelOffset = v / 1000.0f;
    layoutWheel();
}

void wheelTexts(int menuNum, int selected) {
    const menuEntry* menu = menu_by_num(menuNum);
    for(int i = 0; i < WHEEL_ROWS; i++) {
        const int k = i - WHEEL_ROWS / 2;
        setText(w.rows[i], menu[k == 0 ? selected : menu_step(menuNum, selected, k)].name);
    }
}

void buildMenu(int menuNum) {
    // Fixed highlight: the wheel rolls through it
    // Solid dark green (= green at 20 % on black): no blending while the wheel rolls through it
    lv_obj_t* pill = box(screen, 4, (lv_coord_t)WHEEL_CY - PILL_H / 2, LCD_WIDTH - 8, PILL_H, ACCENT_BG);
    lv_obj_set_style_border_width(pill, 2, 0);
    lv_obj_set_style_border_color(pill, ACCENT, 0);

    for(int i = 0; i < WHEEL_ROWS; i++) w.rows[i] = label(FONT_L, WHITE);

    w.pillValue = label(FONT_M, ACCENT);
    lv_obj_set_width(w.pillValue, 130);
    lv_obj_set_style_text_align(w.pillValue, LV_TEXT_ALIGN_RIGHT, 0);
    lv_label_set_long_mode(w.pillValue, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(w.pillValue, LCD_WIDTH - 18 - 130, (lv_coord_t)WHEEL_CY - lv_font_get_line_height(FONT_M) / 2);

    w.header = label(FONT_XS, GRAY);
    lv_obj_set_width(w.header, 110);
    lv_obj_set_style_text_align(w.header, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_align(w.header, LV_ALIGN_TOP_RIGHT, -max<lv_coord_t>(26, ui_row_inset(8, 14) + 4), 8);   // clear of the rounded corner

    wheelMenu = menuNum;
    wheelSel = -1;
    wheelOffset = 0;
}

// ---- value screens ----
constexpr int COURT_X = LCD_WIDTH / 2, COURT_Y = LCD_HEIGHT / 2 - 3;

// Render the whole board with one LVGL object to keep heap use constant.
void drawBlocks(lv_event_t* e) {
    const lv_color_t colors[] = {YELLOW, WHITE, ACCENT};
    lv_draw_rect_dsc_t fill;
    lv_draw_rect_dsc_init(&fill);
    fill.radius = 2;
    for(int i = 0; i < Pong::count; ++i) {
        if(!(pong.blocks & (1u << i))) continue;
        lv_coord_t x = COURT_X + Pong::left(i), y = COURT_Y + Pong::top(i);
        lv_area_t brick = {x, y, lv_coord_t(x + Pong::width - 1), lv_coord_t(y + Pong::height - 1)};
        fill.bg_color = colors[i / Pong::cols];
        lv_draw_rect(lv_event_get_draw_ctx(e), &fill, &brick);
    }
}

void drawSnake(lv_event_t* e) {
    lv_area_t bounds;
    lv_obj_get_coords(lv_event_get_target(e), &bounds);
    lv_draw_rect_dsc_t fill;
    lv_draw_rect_dsc_init(&fill);
    fill.radius = 2;
    auto cell = [&](int pos, lv_color_t color) {
        lv_coord_t x = bounds.x1 + 1 + pos % Snake::cols * 10;
        lv_coord_t y = bounds.y1 + 1 + pos / Snake::cols * 10;
        lv_area_t tile = {x, y, lv_coord_t(x + 7), lv_coord_t(y + 7)};
        fill.bg_color = color;
        lv_draw_rect(lv_event_get_draw_ctx(e), &fill, &tile);
    };
    for(int i = 0; i < snake.length; ++i) cell(snake.body[i], i ? ACCENT : WHITE);
    fill.radius = LV_RADIUS_CIRCLE;
    if(snake.food >= 0) cell(snake.food, YELLOW);
}

void buildValue(int menuNum, int idx) {
    if(menuNum == 1 && idx == GAMES) {
        if(game == Game::Select) {
            static const char* const names[] = {"Pong", "Snake"};
            edgeText(label(FONT_L, WHITE, "Games"), false, 8);
            segments(56 + UI_DY, 230, 44, 2, names, FONT_M);
            hint("Press to play    START to exit");
            return;
        }
        w.header = label(FONT_M, WHITE);
        lv_obj_align(w.header, LV_ALIGN_TOP_MID, 0, 7);
        w.info1 = label(FONT_XS, LIGHT);
        lv_obj_align(w.info1, LV_ALIGN_BOTTOM_MID, 0, -8);
        if(game == Game::Snake) {
            w.big = box(screen, COURT_X - 110, COURT_Y - 50, 220, 100, DARK);
            lv_obj_set_style_radius(w.big, 0, 0);
            lv_obj_add_event_cb(w.big, drawSnake, LV_EVENT_DRAW_MAIN, nullptr);
            return;
        }
        const int left = COURT_X - Pong::halfWidth, top = COURT_Y - Pong::halfHeight;
        box(screen, left - 2, top - 2, Pong::halfWidth * 2 + 4, 2, GRAY);
        for(int x : {left - 2, left + 2 * Pong::halfWidth})
            box(screen, x, top, 2, 2 * Pong::halfHeight, GRAY);
        w.gauge = box(screen, left, top, 2 * Pong::halfWidth, 32, BLACK);
        lv_obj_add_event_cb(w.gauge, drawBlocks, LV_EVENT_DRAW_MAIN, nullptr);
        w.big = box(screen, 0, 0, 6, 6, WHITE);
        w.side = box(screen, 0, 0, Pong::paddleRadius * 2, 5, ACCENT);
        return;
    }
    const menuEntry& item = menu_by_num(menuNum)[idx];

    if(menuNum == 1 && idx == CALIBRATE) {
        edgeText(label(FONT_XL, WHITE, "Calibrate"), false, 10);
        const bool ok = pdata_calibration_valid();
        lv_obj_t* status = label(FONT_S, ok ? GREEN : YELLOW, ok ? "Calibrated for this drive" : "Not calibrated yet");
        lv_obj_align(status, LV_ALIGN_TOP_MID, 0, 42);
        char text[120];
        snprintf(text, sizeof(text), "Hold the encoder pressed to start.\nThe grinder runs empty through all\nspeeds, about %lu seconds.",
                 (unsigned long)drive_calibration_seconds());
        lv_obj_t* body = label(FONT_S, WHITE, text);
        lv_obj_set_style_text_align(body, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_align(body, LV_ALIGN_TOP_MID, 0, 70);
        hint("Hold encoder = start      START = back");
        return;
    }

    if(menuNum == 1 && idx == MANUAL) {
        // QR code (generated from MANUAL_URL in definitions.h) as large as the screen allows,
        // on a white card for the quiet zone; on the right "Scan for manual" and the link.
        // As tall as the screen allows, leaving at least 150 px for the text column
        constexpr lv_coord_t CARD = (LCD_HEIGHT - 8) < (LCD_WIDTH - 150) ? (LCD_HEIGHT - 8) : (LCD_WIDTH - 150);
        constexpr lv_coord_t QR = CARD - 12, CARD_X = 4;
        lv_obj_t* card = box(screen, CARD_X, (LCD_HEIGHT - CARD) / 2, CARD, CARD, WHITE);
        lv_obj_set_style_radius(card, 8, 0);
        static_assert(sizeof(MANUAL_URL) - 1 <= 180, "MANUAL_URL too long for a readable QR code at this size");
        lv_obj_t* qr = lv_qrcode_create(card, QR, BLACK, WHITE);
        lv_qrcode_update(qr, MANUAL_URL, strlen(MANUAL_URL));
        lv_obj_center(qr);

        const lv_coord_t x = CARD_X + CARD + 12;
        const lv_coord_t textW = LCD_WIDTH - x - 14;   // clear of the right edge / bezel
        lv_obj_t* title = label(FONT_L, WHITE, "Scan for\nmanual");
        lv_obj_set_pos(title, x, 30);
        const char* shown = MANUAL_URL;   // without "https://": shorter, same meaning
        if(strncmp(shown, "https://", 8) == 0) shown += 8;
        lv_obj_t* url = label(FONT_XS, ACCENT, shown);
        lv_label_set_long_mode(url, LV_LABEL_LONG_WRAP);   // a long link wraps in its column
        lv_obj_set_width(url, textW);
        lv_obj_set_pos(url, x, 84);
        return;
    }

    if(menuNum == 4 && idx == DRIVE_RESET) {
        // Rebuilt when the connection state changes (see refresh): it needs the connected drive
        edgeText(label(FONT_L, WHITE, item.name), false, 8);
        const bool connected = commStatus == COMM_CONNECTED;
        lv_obj_t* body = label(FONT_S, connected ? WHITE : YELLOW,
                               connected ? "Puts the drive's original settings\nback, then stops here. Switch the\ngrinder off after."
                                         : "Connect the drive first.");
        lv_obj_set_style_text_align(body, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_align(body, LV_ALIGN_TOP_MID, 0, 40 + UI_DY);
        if(!connected) {
            hint("Press or START = back");
            return;
        }
        segments(LCD_HEIGHT - 6 - 32 - 18, safeWidth(LCD_HEIGHT - 6 - 32 - 18, 32, 10), 32, 2, item.options, FONT_M);
        hint("Turn = choose      Press = confirm      START = cancel");
        return;
    }

    if(menuNum == 4 && idx == DRIVE_RECOVERY) {
        // Rebuilt when the connection state changes (see refresh): a connected drive needs no recovery
        edgeText(label(FONT_L, WHITE, item.name), false, 8);
        const bool connected = commStatus == COMM_CONNECTED;
        lv_obj_t* body = label(FONT_S, connected ? GREEN : WHITE,
                               connected ? "The drive is connected:\nnothing to recover."
                                         : "For a drive that other firmware set to\nanother baud rate: finds it and sets\nit back to 9600. Takes about 15 s.");
        lv_obj_set_style_text_align(body, LV_TEXT_ALIGN_CENTER, 0);
        lv_obj_align(body, LV_ALIGN_TOP_MID, 0, 40 + UI_DY);
        if(connected) {
            hint("Press or START = back");
            return;
        }
        segments(LCD_HEIGHT - 6 - 32 - 18, safeWidth(LCD_HEIGHT - 6 - 32 - 18, 32, 10), 32, 2, item.options, FONT_M);
        hint("Turn = choose      Press = confirm      START = cancel");
        return;
    }

    if(menuNum == 1 && idx == ABOUT) {
        // Rows: grey caption, value in the normal 16 px font. The self-test as a short verdict
        // (all checks are listed in NVS/serial; the first problem is shown here).
        constexpr lv_coord_t CAP_X = 18, VAL_X = 118, ROW_H = 22, TOP = 8;
        int row = 0;
        auto addRow = [&](const char* caption, const char* value, lv_color_t color) {
            const lv_coord_t y = TOP + row * ROW_H;
            lv_obj_set_pos(label(FONT_S, GRAY, caption), CAP_X, y + 1);
            lv_obj_t* v = label(FONT_M, color, value);
            lv_label_set_long_mode(v, LV_LABEL_LONG_DOT);
            lv_obj_set_size(v, LCD_WIDTH - VAL_X - 18, lv_font_get_line_height(FONT_M));
            lv_obj_set_pos(v, VAL_X, y);
            row++;
        };
        addRow("PCB", BOARD_PCB_VERSION, WHITE);
        addRow("Firmware", FW_BUILD_ID, WHITE);
        addRow("Settings", "v" SETTINGS_VERSION, WHITE);

#if BOARD_SELFTEST
        const SelftestRecord rec = selftest_load();
        int okCount = 0, total = 0;
        String problem;   // first failed / skipped check
        for(int from = 0; from < (int)rec.summary.length();) {
            int end = rec.summary.indexOf('\n', from);
            if(end < 0) end = rec.summary.length();
            const String line = rec.summary.substring(from, end);
            from = end + 1;
            if(line.startsWith("ok ")) { okCount++; total++; }
            else if(line.startsWith("FAIL ") || line.startsWith("skip ")) {
                total++;
                if(!problem.length()) problem = line;
            }
        }
        char verdict[32];
        lv_color_t vColor = GRAY;
        if(rec.status == 1) { snprintf(verdict, sizeof(verdict), "Passed  %d/%d", okCount, total); vColor = GREEN; }
        else if(rec.status == 2) { snprintf(verdict, sizeof(verdict), "Accepted (override)"); vColor = YELLOW; }
        else if(total) { snprintf(verdict, sizeof(verdict), "Failed  %d/%d", okCount, total); vColor = RED; }
        else snprintf(verdict, sizeof(verdict), "Not run");
        addRow("Self-test", verdict, vColor);
        if(problem.length()) {
            lv_obj_t* p = label(FONT_S, YELLOW, problem.c_str());
            lv_label_set_long_mode(p, LV_LABEL_LONG_DOT);
            lv_obj_set_size(p, LCD_WIDTH - VAL_X - 18, lv_font_get_line_height(FONT_S));
            lv_obj_set_pos(p, VAL_X, TOP + row * ROW_H);
        }
#endif
        segments(LCD_HEIGHT - 6 - 32, safeWidth(LCD_HEIGHT - 6 - 32, 32, 10), 32, item.maxValue - item.minValue + 1, item.options, FONT_S);
        return;
    }

    edgeText(label(FONT_L, WHITE, item.name), false, 8);

    if(item.options) {
        const int count = item.maxValue - item.minValue + 1;
        if(count > 3) carousel(60 + UI_DY, count, item.options);
        else segments(56 + UI_DY, count >= 3 ? min<lv_coord_t>(294, WIDE) : min<lv_coord_t>(270, WIDE), 44, count, item.options, FONT_M);
        if(menuNum == 4 && idx == SETDRIVETYPE) {
            // Boxes are not electrically the same: the setting must match the box, the box the drive
            lv_obj_t* note = label(FONT_XS, YELLOW, "Each box is wired for one drive type. Select that type "
                                                    "and connect the box only to that drive.");
            lv_label_set_long_mode(note, LV_LABEL_LONG_WRAP);
            lv_obj_set_width(note, safeWidth(108 + UI_DY, 32, 14));
            lv_obj_set_style_text_align(note, LV_TEXT_ALIGN_CENTER, 0);
            lv_obj_align(note, LV_ALIGN_TOP_MID, 0, 108 + UI_DY);
        }
        if(menuNum == 3 && idx == SAVE_SCALE) {
            String mac, name;
            if(xSemaphoreTake(scaleMutex, portMAX_DELAY)) {
                mac = scale_mac != "" ? scale_mac : scale_connect_mac;
                name = scale_mac != "" ? scale_name : scale_connect_name;
                xSemaphoreGive(scaleMutex);
            }
            w.info1 = label(FONT_S, WHITE, ("Scale: " + (name.length() ? name : String("none"))).c_str());
            lv_obj_align(w.info1, LV_ALIGN_TOP_MID, 0, 110 + UI_DY);
            w.info2 = label(FONT_XS, GRAY, mac.c_str());
            lv_obj_align(w.info2, LV_ALIGN_TOP_MID, 0, 130 + UI_DY);
        }
        hint("Turn = choose      Press = save      START = cancel");
        return;
    }

    // Numeric value + unit, centred as a pair, with a bar showing where it sits in its range
    lv_obj_t* row = lv_obj_create(screen);
    noScroll(row);
    lv_obj_set_size(row, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_set_flex_flow(row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_END);
    lv_obj_set_style_pad_column(row, 10, 0);
    lv_obj_align(row, LV_ALIGN_TOP_MID, 0, 40 + UI_DY);
    w.big = lv_label_create(row);
    lv_obj_set_style_text_font(w.big, FONT_BIG, 0);
    lv_obj_set_style_text_color(w.big, ACCENT, 0);
    lv_label_set_text(w.big, "");
    w.unit = lv_label_create(row);
    lv_obj_set_style_text_font(w.unit, FONT_XL, 0);
    lv_obj_set_style_text_color(w.unit, WHITE, 0);
    lv_obj_set_style_pad_bottom(w.unit, FONT_BIG->base_line - FONT_XL->base_line, 0);
    lv_label_set_text(w.unit, item.unit ? item.unit : "");

    bar(30, 110 + UI_DY, LCD_WIDTH - 60, 6);
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", item.minValue);
    lv_obj_set_pos(label(FONT_XS, GRAY, showsOff(menuNum, idx, item.minValue) ? "off" : buf), 30, 120 + UI_DY);
    snprintf(buf, sizeof(buf), "%d", item.maxValue);
    lv_obj_t* maxLabel = label(FONT_XS, GRAY, buf);
    lv_obj_set_width(maxLabel, 80);
    lv_obj_set_style_text_align(maxLabel, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_pos(maxLabel, LCD_WIDTH - 30 - 80, 120 + UI_DY);
    hint("Turn = change      Press = save      START = cancel");
}

// The part above the divider of the two idle screens lives in one panel ("hero"), so the
// switch between normal and GbW mode can slide it in as a whole, like turning a page.
lv_obj_t* hero() {
    lv_obj_t* p = lv_obj_create(screen);
    noScroll(p);
    lv_obj_set_pos(p, 0, 0);
    lv_obj_set_size(p, LCD_WIDTH, DIVIDER_Y);   // children are clipped to it while it moves
    return p;
}

constexpr uint16_t PAGE_SLIDE_MS = 220;

void build(Screen s, int key) {
    lv_anim_del(&wheelAnimVar, nullptr);   // its target labels are about to be deleted
    lv_obj_clean(screen);
    const Screen previous = current;
    w = {};
    current = s;
    currentKey = key;
    lv_obj_t* page = nullptr;

    switch(s) {
        case SCR_IDLE:
            host = page = hero();
            bigValueWithUnit("RPM");
            host = nullptr;
            footer("Drive", "Purge");
            break;
        case SCR_GBW_IDLE:
            // Target and live scale weight side by side, as equals: same size, each centred
            // in its half with a caption below, a thin line between them.
            host = page = hero();
            w.big = valueColumn(-LCD_WIDTH / 4, "Target", WHITE);
            w.side = valueColumn(LCD_WIDTH / 4, "Scale", ACCENT);
            box(page, LCD_WIDTH / 2 - 1, GBW_VALUE_Y + 10, 2, 46, DARK);
            host = nullptr;
            footer("Drive", "Scale", true);
            break;
        case SCR_GRIND:   // live rpm | torque gauge
            runningLayout("Torque");
            footer("Drive", "Purge");
            break;
        case SCR_GRIND_GBW: {   // live rpm | weight gauge ("of 18.0 g")
            char cap[24];
            snprintf(cap, sizeof(cap), "of %.1f g", setWeight / 1000.0);
            runningLayout(cap);
            footer("Drive", "Scale", true);
            break;
        }
        case SCR_CAL:
            edgeText(label(FONT_XL, WHITE, "Calibrating.."), false, 4);
            w.big = label(FONT_BIG, WHITE);
            lv_obj_set_pos(w.big, 12, 44 + UI_DY);
            w.side = label(FONT_XL, WHITE);
            lv_obj_align(w.side, LV_ALIGN_TOP_MID, LCD_WIDTH * 90 / 320, 62 + UI_DY);
            bar(12, DIVIDER_Y - 11, LCD_WIDTH - 24, 5);   // above the divider
            footer("Drive", "Step");
            break;
        case SCR_CAL_PROMPT: {
            edgeText(label(FONT_L, YELLOW, "Calibration needed"), false, 6);
            char text[120];
            snprintf(text, sizeof(text), "NOTE: GRINDER WILL SPIN AT VARIOUS RPM, CALIBRATION TAKES %lu SECONDS, PROCEED?",
                     (unsigned long)drive_calibration_seconds());
            lv_obj_t* body = label(FONT_M, WHITE, text);
            lv_label_set_long_mode(body, LV_LABEL_LONG_WRAP);
            lv_obj_set_width(body, WIDE);
            lv_obj_set_style_text_align(body, LV_TEXT_ALIGN_CENTER, 0);
            lv_obj_align(body, LV_ALIGN_TOP_MID, 0, 40);
            edgeText(label(FONT_S, GRAY, "Long press encoder = YES     START = not now"), true, 8);
            break;
        }
        case SCR_MENU:
            buildMenu(key);
            break;
        case SCR_VALUE:
            buildValue((key % 1000) / 100, key % 100);
            break;
        default:
            break;
    }

    // Normal <-> GbW: slide the new page in (GbW from the right, normal from the left).
    // Only on that switch; the animation is deleted with the panel if the screen changes.
    if(page && (previous == SCR_IDLE || previous == SCR_GBW_IDLE) && previous != s) {
        const lv_coord_t from = s == SCR_GBW_IDLE ? LCD_WIDTH : -LCD_WIDTH;
        lv_obj_set_x(page, from);
        animTo(page, setObjX, from, 0, PAGE_SLIDE_MS);
    }
}

// ---- screens: update ----
void updateIdle() {
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", setRPM);
    setText(w.big, buf);
    footDrive();
    const bool on = Menu1[AUTO_PURGE_ENABLED].value;
    const bool cal = pdata_calibration_valid();
    setText(w.footR, !on ? "Disabled" : cal ? "Enabled" : "Not calibrated");
    setColor(w.footR, !on ? GRAY : cal ? GREEN : YELLOW);
}

void updateGbwIdle() {
    char buf[16];
    snprintf(buf, sizeof(buf), "%.1f", setWeight / 1000.0);
    setText(w.big, buf);
    // Scale: 0.1 g like the target (doses go up to 99.9 g), whole grams above that (a cup on
    // the scale): keeps the column as wide as the target's. "--" while there is no scale.
    if(scaleStatus == SCALE_CONNECTED) {
        const float scaleG = currentWeight / 1000.0f;
        snprintf(buf, sizeof(buf), fabsf(scaleG) < 99.95f ? "%.1f" : "%.0f", scaleG);
        setText(w.side, buf);
        setColor(w.side, ACCENT);
    } else {
        setText(w.side, "--");
        setColor(w.side, GRAY);
    }
    footDrive();
    footScale();
}

// Theme colour while the load is normal, warming to yellow and then red towards the limit
lv_color_t torqueColor(int16_t pct) {
    pct = constrain(abs(pct), 0, 100);
    if(pct <= 60) return ACCENT;
    if(pct <= 85) return lv_color_mix(YELLOW, ACCENT, (uint8_t)((pct - 60) * 255 / 25));
    return lv_color_mix(RED, YELLOW, (uint8_t)((pct - 85) * 255 / 15));
}

// Gauges follow the value with a little smoothing (display only): no jitter, still quick
float smoothGauge(float target) {
    w.gaugeShown += (target - w.gaugeShown) * 0.35f;
    if(fabsf(target - w.gaugeShown) < 0.5f) w.gaugeShown = target;
    return w.gaugeShown;
}

void updateGrind() {
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", motor_currentRPM);
    setText(w.big, buf);

    const int16_t pct = (int16_t)lroundf(smoothGauge(abs(drive_torque_percent())));
    setGauge(pct, torqueColor(pct));
    snprintf(buf, sizeof(buf), "%d%%", pct);
    setText(w.gaugeText, buf);

    footDrive();
    if(state == PURGING) {
        setText(w.footR, "Purging");
        setColor(w.footR, WHITE);
    } else if(!Menu1[AUTO_PURGE_ENABLED].value) {
        setText(w.footR, "Disabled");
        setColor(w.footR, GRAY);
    } else if(!pdata_calibration_valid()) {
        setText(w.footR, "Not calibrated");
        setColor(w.footR, YELLOW);
    } else {
        setText(w.footR, ready_purge ? "Imminent!" : "Detecting..");
        setColor(w.footR, ready_purge ? GREEN : YELLOW);
    }
}

void updateGrindGbw() {
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", motor_currentRPM);   // live, like the normal running screen
    setText(w.big, buf);

    const int32_t weight = currentWeight;
    const float progress = constrain(float(weight) / float(setWeight ? setWeight : 1), 0.0f, 1.0f);
    const lv_color_t color = progress >= 1.0f ? WHITE : ACCENT;   // white = target reached
    setGauge((int16_t)lroundf(smoothGauge(progress * 100)), color);
    snprintf(buf, sizeof(buf), "%.1f", weight / 1000.0);   // grams: the caption says "of 18.0 g"
    setText(w.gaugeText, buf);

    footDrive();
    footScale();
}

void updateCal() {
    char buf[16];
    snprintf(buf, sizeof(buf), "%d", motor_currentRPM);
    setText(w.big, buf);
    snprintf(buf, sizeof(buf), "%d", motor_currentTorque);
    setText(w.side, buf);
    footDrive();
    const unsigned steps = drive_calibration_steps() - 1;
    snprintf(buf, sizeof(buf), "%u / %u", currentCal, steps);
    setText(w.footR, buf);
    setBar(steps ? (float)currentCal / steps : 0.0f);
}

void updateMenu(int menuNum, int selected) {
    if(wheelSel < 0) {   // just built: no roll-in
        wheelTexts(menuNum, selected);
        wheelOffset = 0;
        layoutWheel();
    } else if(selected != wheelSel) {
        // How far did it move? (wraps around, skips hidden items)
        int moved = 0;
        for(int d = 1; d <= 3 && !moved; d++) {
            if(menu_step(menuNum, wheelSel, d) == selected) moved = d;
            else if(menu_step(menuNum, wheelSel, -d) == selected) moved = -d;
        }
        wheelTexts(menuNum, selected);
        if(moved) {
            // Draw the new selection where it was, then roll it into the highlight
            const float from = constrain(wheelOffset + moved, -2.5f, 2.5f);
            wheelOffset = from;
            layoutWheel();
            animTo(&wheelAnimVar, wheelAnimCb, (int32_t)(from * 1000), 0, WHEEL_ANIM_MS);
        } else {
            lv_anim_del(&wheelAnimVar, nullptr);
            wheelOffset = 0;
            layoutWheel();
        }
    }
    wheelSel = selected;

    char buf[32];
    lv_color_t color;
    itemValueText(menuNum, selected, buf, sizeof(buf), &color);
    setText(w.pillValue, buf);
    setColor(w.pillValue, color);

    int pos = 0, count = 0;
    for(int i = 0; i < menu_size(menuNum); i++) {
        if(!menu_item_visible(menuNum, i)) continue;
        count++;
        if(i == selected) pos = count;
    }
    snprintf(buf, sizeof(buf), "%s  %d/%d", menuTitle(menuNum), pos, count);
    setText(w.header, buf);
}

void updateValue(int menuNum, int idx) {
    if(menuNum == 1 && idx == GAMES) {
        if(game == Game::Select) {
            setSegment(gameChoice);
            return;
        }
        char title[32];
        if(game == Game::Snake) {
            snprintf(title, sizeof(title), "%s   %d", snake.length == Snake::capacity ? "YOU WIN" : "SNAKE", snake.length - 3);
            lv_label_set_text(w.header, title);
            lv_label_set_text(w.info1, snake.playing ? "Turn to steer    START to exit" : "Click to retry    START to exit");
            lv_obj_invalidate(w.big);
            return;
        }
        if(!pong.blocks) snprintf(title, sizeof(title), "YOU WIN");
        else if(!pong.lives) snprintf(title, sizeof(title), "GAME OVER   %u/24", pong.score);
        else snprintf(title, sizeof(title), "PONG   %u/24    Lives %u", pong.score, pong.lives);
        if(strcmp(lv_label_get_text(w.header), title)) {
            lv_label_set_text(w.header, title);
            lv_obj_invalidate(w.gauge);
        }
        const char* hint = pong.playing ? "Turn to move    START to exit" :
                           pong.lives && pong.blocks ? "Click to serve    START to exit" : "Click to retry    START to exit";
        if(strcmp(lv_label_get_text(w.info1), hint)) lv_label_set_text(w.info1, hint);
        lv_obj_set_pos(w.big, COURT_X + pong.x - 3, COURT_Y + pong.y - 3);
        lv_obj_set_pos(w.side, COURT_X + pong.paddle - Pong::paddleRadius, COURT_Y + Pong::halfHeight);
        return;
    }
    const menuEntry& item = menu_by_num(menuNum)[idx];
    if(menuNum == 1 && (idx == CALIBRATE || idx == MANUAL)) return;

    if(item.options) {
        if(w.carName) setCarousel(item.value - item.minValue, item.options);
        else setSegment(item.value - item.minValue);
        return;
    }
    char buf[16];
    const bool off = showsOff(menuNum, idx, item.value);
    snprintf(buf, sizeof(buf), "%d", item.value);
    setText(w.big, off ? "off" : buf);
    setText(w.unit, off || !item.unit ? "" : item.unit);
    const int range = item.maxValue - item.minValue;
    setBar(range > 0 ? (float)(item.value - item.minValue) / range : 0.0f);
}

// ---- error bar (idle screens only, like the original) ----
void updateErrorBar(bool allowed) {
    static uint8_t drawnError = 0;
    static unsigned long drawnAt = 0;

    if(allowed && error != 0) {
        if(error != drawnError) {
            drawnError = error;
            drawnAt = millis();
            char buf[48];
            if(error == 3) snprintf(buf, sizeof(buf), "Drive fault: 0x%02X", errorCode);
            else snprintf(buf, sizeof(buf), "%s", errorText(error));
            lv_label_set_text(errorBar, buf);
        }
        lv_obj_clear_flag(errorBar, LV_OBJ_FLAG_HIDDEN);
        // Non-fatal errors fade out. "Out of beans" stays while START can still add the rest (a click
        // clears it = cancels that), and goes when that times out.
        if(error == 108 ? !gbw_resume_pending() : (error > 100 && millis() - drawnAt > 5000)) error = 0;
    } else {
        lv_obj_add_flag(errorBar, LV_OBJ_FLAG_HIDDEN);
        if(error == 0) drawnError = 0;
    }
}

#if BOARD_BOOT_ANIMATION
// ---- boot animation ----
// A seam in the theme colour grows from the centre, then the screen splits there and both
// halves slide open (up / down) to reveal the main screen, while the backlight fades in along
// the perceptual brightness curve. Two plain black panels on the top layer, moved by position
// only; they are deleted when done, so nothing of it is left afterwards.
constexpr uint16_t SEAM_MS = 260, OPEN_DELAY_MS = 200, OPEN_MS = 480, FADE_MS = 680;
bool bootAnim = false;
lv_obj_t* curtain[2];   // top, bottom
lv_obj_t* seam[2];      // the accent edge of each half
int32_t bootVarSeam, bootVarOpen, bootVarFade;   // animation handles (values unused)

void seamCb(void*, int32_t v) {
    for(lv_obj_t* l : seam) {
        lv_obj_set_width(l, v);
        lv_obj_set_x(l, (LCD_WIDTH - v) / 2);
    }
}

void openCb(void*, int32_t v) {
    lv_obj_set_y(curtain[0], -v);
    lv_obj_set_y(curtain[1], LCD_HEIGHT / 2 + v);
}

void fadeCb(void*, int32_t level) {
    lcd_backlight(level <= 0 ? 0 : display_brightness_pwm(level));
}

void bootDone(lv_anim_t*) {
    lv_obj_del(curtain[0]);
    lv_obj_del(curtain[1]);
    bootAnim = false;   // setBrightness() takes over (same level: no jump)
}

// Seven pieces of the supplied 364 x 369 DUERLIS emblem. The curved edges
// are sampled at display resolution. Split the stem into two convex polygons.
struct LogoPart {
    uint8_t order, count;
    lv_point_t points[6];
};
constexpr LogoPart logo[] = {
    {0, 4, {{0,0},{88,0},{88,369},{0,369}}},
    {0, 3, {{88,0},{157,0},{88,130}}},
    {1, 5, {{186,0},{219,4},{252,14},{283,32},{119,110}}},
    {2, 5, {{304,48},{326,75},{344,104},{357,135},{177,99}}},
    {3, 5, {{362,165},{364,199},{358,234},{345,266},{232,124}}},
    {4, 5, {{256,183},{329,292},{308,317},{283,337},{256,352}}},
    {5, 5, {{238,247},{230,362},{201,367},{171,369},{122,369}}},
    {6, 5, {{100,293},{127,287},{154,283},{182,280},{100,353}}},
};
lv_obj_t *splash, *credit;
constexpr int REVEAL_MS = 1550, TEXT_ONLY_MS = 300, FADE_OUT_MS = 140;
int32_t elapsedMs;

int revealOpacity() {
    return min(255, (REVEAL_MS - int(elapsedMs)) * 255 / FADE_OUT_MS);
}

void drawLogo(lv_event_t* e) {
    lv_draw_rect_dsc_t fill;
    lv_draw_rect_dsc_init(&fill);
    fill.bg_color = WHITE;
    for(const auto& part : logo) {
        const int age = elapsedMs - TEXT_ONLY_MS - part.order * 69;
        if(age <= 0) continue;
        const int travel = max(0, 180 - age);
        fill.bg_opa = (180 - travel) * revealOpacity() / 180;
        lv_point_t points[6];
        for(int i = 0; i < part.count; ++i) {
            const auto p = part.points[i];
            points[i].x = LCD_WIDTH / 2 + (p.x - 182) / 4 + (p.x - 182) * travel / 1800;
            points[i].y = 16 + p.y / 4 + (p.y - 185) * travel / 1800;
        }
        lv_draw_polygon(lv_event_get_draw_ctx(e), &fill, points, part.count);
    }
}

void revealCb(void*, int32_t ms) {
    elapsedMs = ms;
    lv_obj_set_style_text_opa(credit, revealOpacity(), 0);
    lv_obj_invalidate(splash);
}

void revealDone(lv_anim_t*) {
    lv_obj_del(splash);
    bootAnim = false;
}

void bootAnimStart() {
    if(Menu1[STARTUP_ANIM].value == 2) {
        fadeCb(nullptr, Menu1[DISP_BRIGHTNESS].value);
        return;
    }
    auto run = [](int32_t* var, lv_anim_exec_xcb_t cb, int32_t from, int32_t to, uint16_t ms, uint16_t delay,
                  lv_anim_path_cb_t path, lv_anim_ready_cb_t done) {
        lv_anim_t a;
        lv_anim_init(&a);
        lv_anim_set_var(&a, var);
        lv_anim_set_exec_cb(&a, cb);
        lv_anim_set_values(&a, from, to);
        lv_anim_set_time(&a, ms);
        lv_anim_set_delay(&a, delay);
        lv_anim_set_path_cb(&a, path);
        if(done) lv_anim_set_ready_cb(&a, done);
        lv_anim_start(&a);
    };
    if(Menu1[STARTUP_ANIM].value == 0) {
        bootAnim = true;
        splash = box(lv_layer_top(), 0, 0, LCD_WIDTH, LCD_HEIGHT, BLACK);
        lv_obj_set_style_radius(splash, 0, 0);
        lv_obj_add_event_cb(splash, drawLogo, LV_EVENT_DRAW_MAIN, nullptr);
        credit = lv_label_create(splash);
        lv_label_set_text(credit, "Duerlis x itsPointless");
        lv_obj_set_style_text_font(credit, FONT_L, 0);
        lv_obj_set_style_text_color(credit, WHITE, 0);
        fadeCb(nullptr, Menu1[DISP_BRIGHTNESS].value);
        lv_obj_align(credit, LV_ALIGN_BOTTOM_MID, 0, -22);
        run(&elapsedMs, revealCb, 0, REVEAL_MS, REVEAL_MS, 0, lv_anim_path_linear, revealDone);
        return;
    }
    constexpr lv_coord_t HALF = LCD_HEIGHT / 2, SEAM_H = 2;
    for(int i = 0; i < 2; i++) {
        const lv_coord_t h = i ? LCD_HEIGHT - HALF : HALF;
        curtain[i] = box(lv_layer_top(), 0, i ? HALF : 0, LCD_WIDTH, h, BLACK);
        lv_obj_set_style_radius(curtain[i], 0, 0);
        seam[i] = box(curtain[i], LCD_WIDTH / 2, i ? 0 : h - SEAM_H, 0, SEAM_H, ACCENT);
        lv_obj_set_style_radius(seam[i], 0, 0);
    }
    bootAnim = true;
    lcd_backlight(0);

    run(&bootVarSeam, seamCb, 0, LCD_WIDTH, SEAM_MS, 0, lv_anim_path_ease_out, nullptr);
    run(&bootVarOpen, openCb, 0, HALF + 2, OPEN_MS, OPEN_DELAY_MS, lv_anim_path_ease_in_out, bootDone);
    run(&bootVarFade, fadeCb, 0, Menu1[DISP_BRIGHTNESS].value, FADE_MS, 0, lv_anim_path_linear, nullptr);
}

#endif  // BOARD_BOOT_ANIMATION

void setBrightness() {
#if BOARD_BOOT_ANIMATION
    if(bootAnim) return;   // the boot animation fades the backlight in
#endif
    static int last = -1;
    int level;
    if(millis() - lastActivity > DIM_AFTER_MIN * 60000UL) {
        level = 1;
        dimmed = true;
    } else {
        level = display_brightness_pwm(Menu1[DISP_BRIGHTNESS].value);
        dimmed = false;
    }
    if(level != last) {
        lcd_backlight(level);
        last = level;
    }
}

void refresh() {
    Screen want = SCR_NONE;
    int key = 0;
    int menuNum = 0, selected = 0;
    switch(state) {
        case IDLE: want = SCR_IDLE; break;
        case IDLE_GBW: want = SCR_GBW_IDLE; break;
        case GRINDING:
        case PURGING: want = SCR_GRIND; break;
        case GRINDING_GBW: want = SCR_GRIND_GBW; break;
        case CALIBRATING: want = SCR_CAL; break;
        case CAL_PROMPT: want = SCR_CAL_PROMPT; break;
        case MENU1: menuNum = 1; selected = menu1Selected; break;
        case MENU2: menuNum = 2; selected = menu2Selected; break;
        case MENU3: menuNum = 3; selected = menu3Selected; break;
        case MENU4: menuNum = 4; selected = menu4Selected; break;
        default: return;   // sleeping
    }
    if(menuNum) {
        want = enterMenu ? SCR_VALUE : SCR_MENU;
        key = enterMenu ? menuNum * 100 + selected : menuNum;
        if(enterMenu && menuNum == 1 && selected == GAMES) key += 1000 * int(game);
        if(enterMenu && menuNum == 4 && (selected == DRIVE_RECOVERY || selected == DRIVE_RESET) &&
           commStatus == COMM_CONNECTED) key += 10000;
    }
    const bool themeChanged = Menu1[THEME].value != appliedTheme;
    if(themeChanged) applyTheme(Menu1[THEME].value);   // live preview while choosing it
    if(themeChanged || want != current || key != currentKey) build(want, key);

    switch(want) {
        case SCR_IDLE: updateIdle(); break;
        case SCR_GBW_IDLE: updateGbwIdle(); break;
        case SCR_GRIND: updateGrind(); break;
        case SCR_GRIND_GBW: updateGrindGbw(); break;
        case SCR_CAL: updateCal(); break;
        case SCR_MENU: updateMenu(menuNum, selected); break;
        case SCR_VALUE: updateValue(menuNum, selected); break;
        default: break;
    }
    updateErrorBar(want == SCR_IDLE || want == SCR_GBW_IDLE);
}
}

// Brightness levels -> PWM (display and button LED), see display.h. Levels 1..10 are the
// first PWM steps (fine control where it matters, in the dark), above that equal ratios.
uint16_t perceptual_pwm(int level, uint16_t maxPwm) {
    level = constrain(level, 0, BRIGHTNESS_LEVELS);
    if(level <= 10) return level;
    const float ratio = maxPwm / 10.0f;
    return (uint16_t)lroundf(10.0f * powf(ratio, (level - 10) / (float)(BRIGHTNESS_LEVELS - 10)));
}

int perceptual_level(int pwm, uint16_t maxPwm) {
    if(pwm <= 10) return max(pwm, 0);
    const float ratio = maxPwm / 10.0f;
    const int level = 10 + (int)lroundf((BRIGHTNESS_LEVELS - 10) * logf(pwm / 10.0f) / logf(ratio));
    return constrain(level, 0, BRIGHTNESS_LEVELS);
}

uint8_t display_brightness_pwm(int level) {
    return (uint8_t)perceptual_pwm(max(level, 1), 255);   // never fully dark
}

void display_init() {
    lcd_init();
    initColors();

    screen = lv_obj_create(nullptr);
    noScroll(screen);
    lv_obj_set_style_bg_color(screen, BLACK, 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_scr_load(screen);

    errorBar = lv_label_create(lv_layer_top());
    // Same look as the menu highlight: dark fill, bright border. White text on a dark fill
    // anti-aliases cleanly; on saturated red the glyph edges smear into pink.
    lv_obj_set_style_text_font(errorBar, FONT_M, 0);
    lv_obj_set_style_text_color(errorBar, WHITE, 0);
    lv_obj_set_style_bg_color(errorBar, lv_color_mix(RED, BLACK, 102), 0);   // ~40 % red, solid
    lv_obj_set_style_bg_opa(errorBar, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(errorBar, 2, 0);
    lv_obj_set_style_border_color(errorBar, RED, 0);
    // A pill on one line. A long text wraps (narrow / rounded panels): the corner radius stays that of
    // one line, so a two-line bar gets rounded corners instead of half circles cutting into the text.
    lv_obj_set_style_radius(errorBar, (lv_font_get_line_height(FONT_M) + 2 * 4 + 2 * 2) / 2, 0);
    lv_obj_set_style_text_align(errorBar, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_pad_hor(errorBar, 14, 0);
    lv_obj_set_style_pad_ver(errorBar, 4, 0);
    lv_obj_set_style_max_width(errorBar, safeWidth(3, lv_font_get_line_height(FONT_M) + 12, 6), 0);
    lv_obj_align(errorBar, LV_ALIGN_TOP_MID, 0, 3);
    lv_obj_add_flag(errorBar, LV_OBJ_FLAG_HIDDEN);

    refresh();
#if BOARD_BOOT_ANIMATION
    bootAnimStart();
    lv_refr_now(nullptr);   // first frame drawn before the backlight fades in
#else
    lv_refr_now(nullptr);   // backlight is on from power-up (pulled up): show the screen right away
    setBrightness();
#endif
}

bool display_starting() {
#if BOARD_BOOT_ANIMATION
    return bootAnim;
#else
    return false;
#endif
}

void update_display() {
    static unsigned long lastUpdate = 0;
    if(newData) disp_updateRequired = true;
    const unsigned long since = millis() - lastUpdate;
    // Values at up to DISP_REFRESH_RATE when something changed, and a slow refresh for timers
    if((disp_updateRequired && since >= 1000 / DISP_REFRESH_RATE) || since >= 250) {
        lastUpdate = millis();
        disp_updateRequired = false;
        setBrightness();
        refresh();
    }
    lv_timer_handler();
}

void display_off() {
    lcd_sleep();
}
