// LCD bring-up / verify firmware - separate firmware, never part of the grinder build.
//
// The most basic display test possible: no LVGL, no esp_lcd, no SPI peripheral, no DMA.
// The ST7789 is driven with bit-banged SPI on plain GPIOs, so if this shows colours the
// panel, connector and wiring are good and any problem is in the higher layers.
//
// What it does on boot (also printed on the serial monitor, 115200):
//   1. Heartbeat: the START button LED blinks the whole time -> firmware is running.
//   2. Backlight: BL pin blinks 3x (full on / off) -> checks backlight + BL wiring.
//   3. Panel: hardware reset, minimal ST7789 init, then fills the whole controller RAM
//      (240x320, so the 170-line offset cannot matter) red/green/blue/white/black + bars.
//   4. Keeps cycling colours forever.
//
// Serial commands (type a letter + Enter in the monitor):
//   b  backlight on/off          i  colour inversion on/off
//   r  re-run reset + init       s  slow SPI (~100 kHz) on/off
//   p  pin probe mode: each LCD pin goes high for 3 s in turn (others low) so you can
//      check every connector pin with a multimeter / LED. Any key leaves probe mode.
//   h  all LCD signal pins HIGH (3.3 V) and held, to measure them all at once. Any key exits.
//   t  pad test: the ESP checks each LCD pin for shorts to GND/3V3 and bridges to neighbours
//   c  pause/resume colour cycling
#include <Arduino.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>
#include "boards/board.h"

namespace {

// All LCD pins are < 32, so the fast W1TS/W1TC registers work for them.
inline void pinHi(int pin) { REG_WRITE(GPIO_OUT_W1TS_REG, 1UL << pin); }
inline void pinLo(int pin) { REG_WRITE(GPIO_OUT_W1TC_REG, 1UL << pin); }

bool slowSpi = false;
bool inverted = true;     // IPS panels need INVON for correct colours
bool backlightOn = true;
bool cycling = true;

inline void halfClock() {
    if(slowSpi) delayMicroseconds(5);
    else __asm__ __volatile__("nop; nop; nop; nop; nop; nop; nop; nop; nop; nop;");
}

// SPI mode 0, MSB first: data valid before the rising edge, clock idles low.
void spiByte(uint8_t b) {
    for(int i = 7; i >= 0; i--) {
        if(b & (1 << i)) pinHi(PIN_LCD_MOSI); else pinLo(PIN_LCD_MOSI);
        halfClock();
        pinHi(PIN_LCD_CLK);
        halfClock();
        pinLo(PIN_LCD_CLK);
    }
}

void cmd(uint8_t c) {
    pinLo(PIN_LCD_DC);
    pinLo(PIN_LCD_CS);
    spiByte(c);
    pinHi(PIN_LCD_CS);
}

void cmd(uint8_t c, std::initializer_list<uint8_t> params) {
    pinLo(PIN_LCD_DC);
    pinLo(PIN_LCD_CS);
    spiByte(c);
    pinHi(PIN_LCD_DC);
    for(uint8_t p : params) spiByte(p);
    pinHi(PIN_LCD_CS);
}

constexpr int RAM_W = 240;   // full ST7789 RAM in its native portrait orientation
constexpr int RAM_H = 320;

void setWindowFull() {
    cmd(0x2A, {0, 0, (RAM_W - 1) >> 8, (RAM_W - 1) & 0xFF});   // CASET
    cmd(0x2B, {0, 0, (RAM_H - 1) >> 8, (RAM_H - 1) & 0xFF});   // RASET
}

void fill(uint16_t color) {
    setWindowFull();
    pinLo(PIN_LCD_DC);
    pinLo(PIN_LCD_CS);
    spiByte(0x2C);   // RAMWR
    pinHi(PIN_LCD_DC);
    for(int i = 0; i < RAM_W * RAM_H; i++) {
        spiByte(color >> 8);
        spiByte(color & 0xFF);
    }
    pinHi(PIN_LCD_CS);
}

// Horizontal bands in landscape terms (= vertical stripes across the RAM width):
// lets you see orientation and that all of the 170-line visible area is written.
void bars() {
    static const uint16_t colors[] = {0xF800, 0x07E0, 0x001F, 0xFFFF, 0xFFE0, 0xF81F, 0x07FF, 0x0000};
    setWindowFull();
    pinLo(PIN_LCD_DC);
    pinLo(PIN_LCD_CS);
    spiByte(0x2C);
    pinHi(PIN_LCD_DC);
    for(int y = 0; y < RAM_H; y++) {
        for(int x = 0; x < RAM_W; x++) {
            const uint16_t c = colors[x * 8 / RAM_W];
            spiByte(c >> 8);
            spiByte(c & 0xFF);
        }
    }
    pinHi(PIN_LCD_CS);
}

void backlight(bool on) {
    backlightOn = on;
    digitalWrite(PIN_LCD_BL, on ? HIGH : LOW);
    Serial.printf("  backlight %s (GPIO%d = %s)\n", on ? "ON" : "OFF", PIN_LCD_BL, on ? "HIGH" : "LOW");
}

void panelInit() {
    Serial.println("[panel] hardware reset");
    pinHi(PIN_LCD_CS);
    pinLo(PIN_LCD_CLK);
    pinHi(PIN_LCD_RST);
    delay(10);
    pinLo(PIN_LCD_RST);
    delay(20);
    pinHi(PIN_LCD_RST);
    delay(150);

    Serial.printf("[panel] init (%s SPI)\n", slowSpi ? "slow ~100 kHz" : "fast bit-bang");
    cmd(0x01);                 // SWRESET
    delay(150);
    cmd(0x11);                 // SLPOUT
    delay(150);
    cmd(0x3A, {0x55});         // COLMOD: 16 bit/pixel
    cmd(0x36, {0x00});         // MADCTL: native portrait, RGB
    cmd(inverted ? 0x21 : 0x20); // INVON / INVOFF
    cmd(0x13);                 // NORON
    delay(10);
    cmd(0x29);                 // DISPON
    delay(50);
    Serial.printf("[panel] done, inversion %s\n", inverted ? "ON" : "OFF");
}

struct Step { const char* name; uint16_t color; };
const Step steps[] = {
    {"RED", 0xF800}, {"GREEN", 0x07E0}, {"BLUE", 0x001F},
    {"WHITE", 0xFFFF}, {"BLACK", 0x0000}, {"BARS", 0},
};
int stepIdx = 0;

void showStep() {
    const Step& s = steps[stepIdx];
    const uint32_t t0 = millis();
    if(s.color == 0 && strcmp(s.name, "BARS") == 0) bars();
    else fill(s.color);
    Serial.printf("[screen] %-5s  (%lu ms)\n", s.name, (unsigned long)(millis() - t0));
}

// True when a real key (not CR/LF from the monitor's Enter) was typed.
bool keyPressed() {
    bool key = false;
    while(Serial.available()) {
        const char c = Serial.read();
        if(c != '\r' && c != '\n') key = true;
    }
    return key;
}

// Every LCD signal pin HIGH (3.3 V) and held there, for checking the connector with a meter.
void allHighMode() {
    struct P { int pin; const char* name; int connPin; };
    const P pins[] = {
        {PIN_LCD_CLK, "CLK", 3}, {PIN_LCD_MOSI, "MOSI", 4}, {PIN_LCD_RST, "RST", 5},
        {PIN_LCD_DC, "DC", 6}, {PIN_LCD_CS, "CS", 7}, {PIN_LCD_BL, "BL", 8},
    };
    delay(100);
    keyPressed();   // drop the Enter that came with 'h'
    Serial.println("\n[all-high] every LCD signal pin is now HIGH (3.3 V). Measure each against GND:");
    for(const P& p : pins) {
        pinHi(p.pin);
        Serial.printf("[all-high]   connector pin %d  %-4s  GPIO%d\n", p.connPin, p.name, p.pin);
    }
    Serial.println("[all-high]   connector pin 2 should be 3V3, pin 1 GND (0 V).");
    Serial.println("[all-high] Anything well below 3.3 V = short, missing joint or loaded line. Any key + Enter exits.");
    while(!keyPressed()) {
        digitalWrite(PIN_BTN_LED, (millis() / 250) % 2);   // fast blink = in all-high mode
        delay(20);
    }
    Serial.println("[all-high] exit, re-initialising panel");
    backlight(true);
    panelInit();
}

// Pad test, done by the ESP itself (no meter needed). For every LCD pin:
//  - internal pull-up only, read back    -> reads LOW  = something pulls it to GND (short / load)
//  - internal pull-down only, read back  -> reads HIGH = something pulls it to 3V3
//  - drive this pin HIGH, others as inputs with pull-down -> any other pin reading HIGH is
//    shorted to it (solder bridge between neighbouring pads/tracks).
// Board pull resistors: CS has 10k to 3V3 (R4), BL has 10k to GND (R14) - those are expected.
void padTest() {
    struct P { int pin; const char* name; int connPin; };
    const P pins[] = {
        {PIN_LCD_CLK, "CLK", 3}, {PIN_LCD_MOSI, "MOSI", 4}, {PIN_LCD_RST, "RST", 5},
        {PIN_LCD_DC, "DC", 6}, {PIN_LCD_CS, "CS", 7}, {PIN_LCD_BL, "BL", 8},
    };
    Serial.println("\n[pad] pad test (backlight will flicker)");
    for(const P& p : pins) {
        pinMode(p.pin, INPUT_PULLUP);
        delay(5);
        const int withUp = digitalRead(p.pin);
        pinMode(p.pin, INPUT_PULLDOWN);
        delay(5);
        const int withDown = digitalRead(p.pin);
        const char* verdict =
            (withUp && !withDown) ? "ok (nothing pulling it)" :
            (!withUp && !withDown) ? "PULLED LOW externally (short to GND / load)" :
            (withUp && withDown) ? "PULLED HIGH externally (short to 3V3 / pull-up)" :
                                   "odd (reads inverted)";
        if(p.pin == PIN_LCD_CS && withUp && withDown) verdict = "pulled high - expected (R4 10k)";
        if(p.pin == PIN_LCD_BL && !withUp && !withDown) verdict = "pulled low - expected (R14 10k)";
        Serial.printf("[pad] conn %d %-4s GPIO%-2d  pullup->%d pulldown->%d  %s\n",
                      p.connPin, p.name, p.pin, withUp, withDown, verdict);
    }
    Serial.println("[pad] bridge test (drive one HIGH, read the others with pull-down):");
    bool anyBridge = false;
    for(const P& d : pins) {
        for(const P& q : pins) pinMode(q.pin, INPUT_PULLDOWN);
        pinMode(d.pin, OUTPUT);
        digitalWrite(d.pin, HIGH);
        delay(5);
        for(const P& q : pins) {
            if(&q == &d || q.pin == PIN_LCD_CS) continue;   // CS reads high anyway (R4)
            if(digitalRead(q.pin)) {
                Serial.printf("[pad]   %s (GPIO%d) HIGH -> %s (GPIO%d) also HIGH: BRIDGED\n",
                              d.name, d.pin, q.name, q.pin);
                anyBridge = true;
            }
        }
    }
    if(!anyBridge) Serial.println("[pad]   no bridges between LCD pins");
    for(const P& p : pins) {
        pinMode(p.pin, OUTPUT);
        digitalWrite(p.pin, LOW);
    }
    Serial.println("[pad] done, re-initialising panel");
    backlight(true);
    panelInit();
}

void probeMode() {
    struct P { int pin; const char* name; int connPin; };
    const P pins[] = {
        {PIN_LCD_CLK, "CLK", 3}, {PIN_LCD_MOSI, "MOSI", 4}, {PIN_LCD_RST, "RST", 5},
        {PIN_LCD_DC, "DC", 6}, {PIN_LCD_CS, "CS", 7}, {PIN_LCD_BL, "BL", 8},
    };
    Serial.println("\n[probe] each pin HIGH (3.3 V) for 3 s, the others LOW. Measure at the display connector.");
    Serial.println("[probe] connector pin numbers per schematic SPI_DISPLAY (pin 1/2 = GND/3V3). Any key + Enter exits.");
    delay(100);
    keyPressed();   // drop the Enter that came with 'p'
    for(;;) {
        for(const P& p : pins) {
            for(const P& q : pins) pinLo(q.pin);
            pinHi(p.pin);
            Serial.printf("[probe] %-4s GPIO%-2d -> connector pin %d is HIGH\n", p.name, p.pin, p.connPin);
            for(int i = 0; i < 30; i++) {
                delay(100);
                if(keyPressed()) {
                    Serial.println("[probe] exit, re-initialising panel");
                    pinHi(PIN_LCD_CS);
                    backlight(true);
                    panelInit();
                    return;
                }
            }
        }
    }
}

void handleSerial() {
    while(Serial.available()) {
        const char c = Serial.read();
        switch(c) {
        case 'b': backlight(!backlightOn); break;
        case 'i':
            inverted = !inverted;
            cmd(inverted ? 0x21 : 0x20);
            Serial.printf("  inversion %s\n", inverted ? "ON" : "OFF");
            break;
        case 'r': panelInit(); break;
        case 's':
            slowSpi = !slowSpi;
            Serial.printf("  SPI %s\n", slowSpi ? "SLOW (~100 kHz, a fill takes ~25 s)" : "FAST");
            break;
        case 'p': probeMode(); break;
        case 'h': allHighMode(); break;
        case 't': padTest(); break;
        case 'c':
            cycling = !cycling;
            Serial.printf("  colour cycling %s\n", cycling ? "ON" : "PAUSED");
            break;
        case '\r': case '\n': break;
        default: Serial.println("  commands: b=backlight i=invert r=re-init s=slow SPI p=pin probe h=all pins high t=pad test c=pause");
        }
    }
}

void heartbeat() {
    static uint32_t last = 0;
    static bool on = false;
    if(millis() - last >= 500) {
        last = millis();
        on = !on;
        digitalWrite(PIN_BTN_LED, on);
    }
}

} // namespace

void setup() {
    Serial.begin(115200);
    const uint32_t t0 = millis();
    while(!Serial && millis() - t0 < 4000) delay(10);   // native USB: give the monitor time to attach
    delay(200);

    Serial.println("\n===== LCD VERIFY (bit-banged ST7789, no LVGL) =====");
    Serial.printf("Board: %s  RST=%d CS=%d MOSI=%d CLK=%d DC=%d BL=%d\n", BOARD_NAME,
                  PIN_LCD_RST, PIN_LCD_CS, PIN_LCD_MOSI, PIN_LCD_CLK, PIN_LCD_DC, PIN_LCD_BL);

    pinMode(PIN_BTN_LED, OUTPUT);
    digitalWrite(PIN_BTN_LED, HIGH);
    for(int pin : {PIN_LCD_RST, PIN_LCD_CS, PIN_LCD_MOSI, PIN_LCD_CLK, PIN_LCD_DC, PIN_LCD_BL}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    digitalWrite(PIN_LCD_CS, HIGH);

    Serial.println("\n[1] START button LED is on now and blinks every 0.5 s once the colour loop runs (firmware alive).");
    Serial.println("[2] Backlight test: 3x on/off, 1 s each. Watch the display.");
    for(int i = 0; i < 3; i++) {
        backlight(true);
        delay(1000);
        backlight(false);
        delay(1000);
    }
    backlight(true);
    Serial.println("    -> No light at all? Check BL wiring / display 3V3+GND / cable orientation.");

    Serial.println("\n[3] Panel init + colour fills. Expect RED, GREEN, BLUE, WHITE, BLACK, BARS.");
    Serial.println("    -> Backlight on but screen stays plain white/black? SPI/RST/DC/CS problem: try 's' then 'r', or 'p'.");
    Serial.println("    -> Wrong colours (cyan instead of red...)? press 'i'.");
    Serial.println("    Type a letter + Enter for commands (b i r s p h t c).\n");
    panelInit();
}

void loop() {
    heartbeat();
    handleSerial();
    static uint32_t last = 0;
    if(cycling && millis() - last >= 1500) {
        showStep();
        stepIdx = (stepIdx + 1) % (sizeof(steps) / sizeof(steps[0]));
        last = millis();
    }
}
