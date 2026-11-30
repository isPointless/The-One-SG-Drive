# Development

Technical notes for building, testing and changing the firmware. For using the controller see
the [manual](../MANUAL.md); for installing it see the [README](../README.md).

## Build / flash

VS Code + PlatformIO (pioarduino platform, Arduino core 3.3.8). One firmware per board - the
board is a compile-time choice (`-DBOARD_xxx`), so a build contains no code for the other board:

| Env | Board | Notes |
|---|---|---|
| `sg-drive-v2` / `sg-drive-v2-debug` | SG PCB V2 (The One) | `src/boards/board_sg_drive.h` |
| `sg-drive-v1` / `sg-drive-v1-debug` | SG PCB V1 (original SG98 remote) | `src/boards/board_sg_v1.h` |
| `sg-drive-v2-selftest` / `sg-drive-v1-selftest` | V2 / V1 | self-test on every boot |
| `tool-rs485-station-v2` | V2 | RS485 pair-test partner (for V2 and V1 boards under test) |
| `tool-jmc-probe-v1` | V1 | JMC drive register prober (read + write-back scan over serial), see [JMC_PROBE.md](JMC_PROBE.md); `-t fetch` copies its saved log + CSV into `jmc-probe-results/` |

Per-board features live in the board header (`BOARD_WAKE_ENC_BTN`, `BOARD_SELFTEST`,
`BOARD_SELFTEST_AUTO`, `BOARD_STRONG_PULLUPS`, `BOARD_BOOT_ANIMATION`, `BOARD_DEFAULT_DRIVE`,
`UI_WHEEL_CX`) and are `#if`-ed out where absent. RS485 direction: UART1 RTS drives DE; a separate
RE# (V1) gets the same signal through the GPIO matrix (`src/rs485_dir.h`).
The UI scales to the panel (`LCD_WIDTH` x `LCD_HEIGHT`): V2 320x170, V1 280x240.

Flash over the USB-C "ESP32" port. If the upload does not start, hold BOOT0 and tap EN.

## Controls (same as the original)

| Where | Turn | Start button | Encoder click | Encoder long press |
| --- | --- | --- | --- | --- |
| Idle (RPM) | set RPM | grind | menu (or acknowledge error) | switch to GbW |
| Idle (GbW) | set weight | grind by weight | menu (or acknowledge error) | switch to RPM |
| Grinding | change RPM | stop (or purge when "Purge /w button") | stop | |
| Purging / GbW grinding | | stop | stop | |
| Menu list | scroll | back | open item | |
| Editing a value | change | cancel | save | |
| Calibrate item | | exit | | start calibration |

## Selecting the drive

Menu → **Drive type**: `TSE` (default), `JMC` or `RT`. Saving a different type restarts the
controller. There is no auto-detection, so startup is fast and goes straight to the selected drive.
If the connected drive doesn't match the selected type, the error bar says
"Wrong drive type selected?" and nothing is written to the drive.

## Motor direction

Menu → **Motor direction**: `Normal` / `Reversed`. The firmware only flips the sign of its speed
commands (and reads speed/torque back the same way); no direction parameter on the drive is
changed. "Normal" on the TSE is a negative speed command, the same as the V2 firmware on the
KFM drive; on JMC and RT it is positive.

## RT motor acceleration

Menu → Advanced → **Motor acceleration** (RT only): writes P05.21 / P05.22 (registers 521/522,
torque mode acceleration / deceleration time constant, ms) to the drive's RAM while the motor is
stopped. Levels 1..5: 4 = `RT_ACCEL_STOCK_MS` / `RT_DECEL_STOCK_MS`, every level lower doubles both
times, 5 halves them. These registers are in the RS-EtherCAT manual V3.11, not in the RS485 manual
V4.0; if the drive refuses them three times, the firmware leaves them alone until it reconnects.

A debug build (`sg-drive-v2-debug`) prints the drive's ramp parameters at connect (P04.05/06,
P05.05, P05.21..26) and the spin-up time of every run (`spin-up to N rpm: X ms`). The stock values
are only what the drive loaded at power-up: power-cycle the drive before reading them.

## Calibration and purge detection

Calibration spins the motor without beans in 100 rpm steps up to the drive's max rpm (TSE 2500,
JMC 2000, RT 2500) and stores the idle torque and its noise per step; in between it interpolates.
At the first connection to an uncalibrated drive the controller asks for it (long press = yes);
changing the drive type asks again. Without a calibration, auto purge is off ("Not calibrated").

While grinding, the torque is filtered and only judged from 1 s after the set rpm is first reached
(run start and every rpm change; an rpm change also clears a detected grind):

- grinding = above idle + max(4 x noise, 30 % of idle, 4 % rated torque) for 0.3 s
- empty = below idle + max(3 x noise, 20 % of idle, 3 % rated torque) for "Purge delay" -> purge
- between the two levels nothing changes, so the last beans don't end the grind early
- every empty stretch (before a purge or an auto-off) corrects for warm-up drift of the idle
  torque (30 % per run, limited to 0.5x..1.5x of the calibration, reset at power-on)

Menu → Purge Settings → **Purge sensitivity** (1..10, default 5) scales both margins above: 5 =
as listed, every 3 levels up halves them (10 = x0.31, extremely sensitive), every 3 down doubles
them (1 = x2.5). Purges while beans are still grinding, or never detects grinding: go higher.
Detects grinding but keeps running empty without purging: go lower.
The base margins are constants in `definitions.h` (`PURGE_*`); `DEBUG_CALIB` logs torque and
levels.

## PCB self-test

A new board runs a self-test before the grinder app starts (8 tests, numbered on screen):
system, pull-ups (shorts to GND / missing pull-ups), display, START and encoder press (each
pressed once), encoder, button LED, RS485 against a partner board (skippable with START), and a
15 s full-load run. The screen tells the operator what to do (encoder press = yes, START = no); results are also logged on
USB serial (`ST:` lines). After a pass this is saved in NVS (kept through a settings reset) and
the app starts normally from then on.

- Accept a board without (finishing) the test: hold START + encoder press together for 3 s at any time,
  or hold START 3 s on the FAIL screen. Saved as "accepted (override)": no retest at boot.
- A failed run is saved as failed: the test runs again at the next boot (unless accepted).
- Skipping the RS485 step (START while it looks for a partner) still allows a pass.
- Run it again: Menu > About > "Re-run self-test", or hold START + encoder press at power-on for 1 s.
  The stored result is only replaced when that run ends (pass, fail or override).
- Menu > About shows the PCB version, the firmware build ID, the settings version and the last
  self-test result.
- `sg-drive-v2-selftest` / `sg-drive-v1-selftest`: run the test on every boot (bring-up / scoping)
- V1: the test exists but never starts by itself (boards already in use): START + encoder press at
  power-on, or Menu > About. Its pull-up step only checks that each input rests high (the V1
  pull-ups sit behind series resistors, so the internal pull-down test does not apply).

The RS485 partner can be another board in the same self-test step, or (easiest) a known-good
**V2** board running the tool firmware `tool-rs485-station-v2` (`test_fw/rs485_station`, never part
of the grinder build). The station is always a V2 PCB; the board under test can be a V2 or a V1
(same protocol, baud and framing; V1's separate RE# pin is handled on its own side).
The station listens all the time and follows the board under test, which is the master: 500 round trips at 115200 baud. It needs no screen: open its serial monitor (115200) for
a live log and commands (`h` = help, `v` = frame log), and its START LED shows the state
(slow blink = listening, fast = testing, on = pass, triple blink = fail).

## TSE drive setup (done by the grinder manufacturer)

The drive leaves the factory set up like this; the firmware only checks it:

- PA71 = 1 (slave id), PA72 = 96 (9600 baud), PA73 = 0 (8N2)
- SON / speed-select functions removed from DI1..DI4 (P3-0..P3-3: only 0, 2..6 allowed),
  P3-15..19 = 0, P3-30 = P3-31 = 0
- stored PA24 = 0 and PA53 = 0; set acceleration/deceleration with PA40/PA41

The firmware checks the drive identity (PA1/PA2, PA62, PA71..73) and the input setup before it
writes anything. All runtime writes use the volatile (RAM) addresses, so nothing is written to the
drive's EEPROM. An unsafe input setup shows "Drive setup check failed".

## Code map

```
src/
  main.cpp / .h        state machine, menus (tables at the top), purge, sleep
  io.cpp               buttons, encoder, LED: all control logic (do_io)
  encoder.cpp / .h     rotary encoder on the pulse counter (ESP-IDF pulse_cnt driver)
  display.cpp          screens (LVGL)
  lcd.cpp              ST7789 + LVGL driver (ESP-IDF esp_lcd, DMA)
  gbw.cpp              BLE scale + grind by weight
  pdata.cpp            settings in flash (NVS)
  definitions.h        defaults and timing constants
  boards/              one header per PCB (pins, display orientation, encoder type)
  drive/
    modbus.cpp         Modbus RTU over RS485 (non-blocking, one request at a time)
    drive.cpp / .h     drive HAL: connection engine (find - setup - run - lost, see drive.h),
                       backend table, shared safety checks, calibration
    drive_tse.cpp      TSE (new grinder)      } each: register map, probe, setup steps,
    drive_jmc.cpp      JMC (original SG98)    } writes for a command, telemetry, stop
    drive_rt.cpp       RT (original SG98)     }
    drive_recovery.cpp "Drive recovery": finds a JMC / TSE set to another baud rate, sets 9600
web-flasher/           browser flasher page (published by .github/workflows/flasher.yml)
tools/                 build ID, flasher packaging, flasher drawing
```
The BLE scale library is not in this repo: PlatformIO downloads
[ESP32-BLEScale](https://github.com/isPointless/ESP32Arduino-BLEScale) (see below).
```
```

Common changes:

- **Defaults / menu ranges**: `definitions.h` and the menu tables in `main.cpp`
- **Display upside down**: flip `LCD_MIRROR_X` and `LCD_MIRROR_Y` in `boards/board_sg_drive.h`
- **Encoder turns the wrong way**: `ENC_DIRECTION -1` in the board header
- **New board**: copy `boards/board_sg_drive.h`, add it to `boards/board.h` and add an env
- **New drive**: copy `drive/drive_tse.cpp` (register map at the top, then the lifecycle pieces
  the engine in `drive.cpp` calls), add it to the `DRIVES` table in `drive.cpp`, to `DriveType` in
  `drive.h` and to `OPT_DRIVE` in `main.cpp`. Nothing may be written before the probe (a read) is
  answered: the boxes are wired for one drive each, a wrong "Drive type" must not write to it.
  An answer alone doesn't prove the type: the RT answers every register it doesn't have with 0
  and acknowledges writes to them, so check a value only the right drive can have before writing
  (the JMC reads its torque limits, the TSE its model number).

Changing `SETTINGS_VERSION` in `definitions.h` resets all stored settings on the next boot. The
build ID shown in Menu > About is automatic (`tools/build_id.py`: a hash of the sources, config
and environment), so it changes with every code change without touching the settings.

## BLE scales

The scales are handled by the [ESP32-BLEScale](https://github.com/isPointless/ESP32Arduino-BLEScale)
library (Acaia, Bookoo, Felicita, Decent, Skale, Timemore, Varia and more), which PlatformIO
downloads from GitHub (`lib_deps` in `platformio.ini`, pinned to a release tag so a build always
uses the same version). It runs on the stock NimBLE-Arduino >= 2.5.0. BLE only starts the first
time GbW mode is used.

To work on the library together with the firmware, point `lib_deps` at a local clone instead:
`ESP32-BLEScale=symlink://../ESP32Arduino-BLEScale`.

## Browser flasher and releases

`web-flasher/` is the one-page installer users get from the README
(https://ispointless.github.io/The-One-SG-Drive/): Chrome or Edge, plug in the controller (USB-C on
the long side under the display, see `usb-port.svg`), *Install firmware*, pick the board, confirm.
It uses [ESP Web Tools](https://esphome.github.io/esp-web-tools/) (Web Serial) and works on blank
boards too (native USB, ROM bootloader).

**Releasing** is automatic: push a tag like `v1.0.0` and `.github/workflows/flasher.yml` builds
`sg-drive-v2` and `sg-drive-v1`, packages them (`tools/web_flasher.py`), publishes the flasher on GitHub Pages and attaches
the firmware files to a GitHub release for that tag. One-time setup in the GitHub repo:
*Settings -> Pages -> Source: GitHub Actions*.

By hand / locally:

```sh
python3 tools/web_flasher.py        # builds both boards, copies the parts + manifest-v1/v2.json into web-flasher/
cd web-flasher && python3 -m http.server 8000     # http://localhost:8000 (Web Serial needs https or localhost)
python3 tools/flasher_drawing.py    # re-draw usb-port.svg from the housing STL (SG-PCB-V2 repo)
```

The four parts are flashed separately (bootloader 0x0, partition table 0x8000, boot_app0 0xE000,
app 0x10000) so an update leaves the NVS partition alone. The new firmware then keeps the stored
settings, calibration and scale **only if its `SETTINGS_VERSION` is the same**; with a different
one it resets them to defaults on its first boot (the self-test result is always kept). So bump
`SETTINGS_VERSION` whenever a release changes the meaning or layout of stored settings. The page
shows the firmware build ID and settings version (from `manifest.json`), both also in Menu > About,
so users can see beforehand whether an update resets their settings. For a new board the flasher
offers *Erase device* (full erase). For now the page ticks it by default (a script in
`web-flasher/index.html` ticks ESP Web Tools' checkbox, which has no option for that): firmware in
the field may have used more of NVS, so everyone updating gets a clean start. Untick = keep NVS.

## Boards sold with this firmware

The GPL allows selling boards with this firmware. Whoever sells them (including us) must:

- **Give buyers the source**: the exact firmware source of what is on the board. Put a link to
  this repository and the version/tag (Menu > About shows the build ID) on the product page and in
  the box (a printed note or QR code), and keep that version available for at least 3 years.
- **Let buyers install modified firmware**: already the case - the board flashes over its USB-C
  port with PlatformIO (`pio run -e sg-drive-v2 -t upload`). Never lock the ESP32 (secure boot /
  flash encryption) on boards that are sold.
- **Keep the license**: this LICENSE file and the copyright notices stay with every copy.

## Not done yet (ideas for later)

- **Drive-side stop on lost communication for RT and JMC.** TSE stops by itself when the controller
  goes quiet (PA74 = 1, set at every connect). RT and JMC keep running at their last command until
  the controller reconnects (the connect zeroes speed and torque first). Both drives may have a
  comm-timeout parameter; it needs finding in the manuals and a test on each drive before use.
- **JMC 0x1010 "Save".** The original firmware writes it on first use and the drive keeps the setup
  from then on, so writes made while it is set end up in EEPROM. Whether that is a persistent
  "save mode" or a one-off store command is unknown (no JMC here). The connect now reads every
  setting back and only writes what differs, so a normal connect writes nothing.
- **Engine rewrite check on hardware.** The drive code was restructured (one engine, a register map
  per drive) and compared against the old code in a host simulation: same registers, same order,
  except for telemetry timing. Worth one session per drive type on the bench.

