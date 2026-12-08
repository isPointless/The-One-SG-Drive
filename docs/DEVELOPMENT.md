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

Every connect prints the drive's settings on serial (115200; `PARAMS` in `drive_rt.cpp`: control
mode, IN1 function, torque sources, P04.05/06, P05.00..05/12/21..26, P08.00..02). The values are
what the drive loaded at power-up only right after a drive power-off (a running controller has
already written its acceleration level). The RT answers 0 for registers it doesn't have, so a 0
doesn't prove the setting exists. All are information for now; once a stock SG98 drive's printout
shows the grinder-factory values, the ones this control needs can be made required
(`ParamNeed::EQUAL`) and `WRITE_SETTINGS` stores them. A debug build also prints the spin-up time
of every run (`spin-up to N rpm: X ms`).

## RT drive: unarmed check and saving

Modbus writes only change the RT's RAM; P12.00 = 1 saves all of RAM to EEPROM. The connect zeroes
the speed limits, then reads P02.01 (IN1 logic), P05.25 (communication start) and P01.02 (servo
forced enable). Any of them set means the drive powered up armed: they are switched off and one
save follows (which also stores the zeroed speed limits P05.14/15). A normal connect saves nothing.
There is no Drive reset for the RT: it only ever stores these safe values.

Edge case: if only the controller restarts while the drive keeps running (crash), the drive's RAM
is still "running" and the connect treats that as armed, so the save also stores this firmware's
RAM values (acceleration P05.21/22, torque command). A power-off of the grinder doesn't have this.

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

## TSE drive (TSE-B-D-100-KFM, as it ships)

The firmware drives the TSE as the drive ships and changes none of its parameters. Measured on a
KFM drive (bench sessions Oct 2026, original controller capture):

- PA71 = 1, PA72 = 96 (9600), PA73 = 0 (8N2); PA1/PA2 = 6 / 0x1F5C, PA62 = 4
- PA4 = 1 (speed), PA22 = 1 (internal speeds), PA23 = 5000, PA24 = -1000, PA25 = 0, PA53 = 0
- DI1..DI4 functions (P3-0..3) = 1/2/3/4, forced inputs P3-15..19 = 0/2/0/0/0, P3-30/31 = 0/0

Writes (manual 8.4.6): a PA parameter at its own address goes to EEPROM; at PA + 0x80 it goes to
RAM only, "to improve the life of EEPROM". Only the PA group has RAM addresses; P3 writes are
always EEPROM.

Control, all in RAM: enable = PA53 "servo forced enable" (0x00B5), speed = PA25 (0x0099). P3-16 = 2
forces SP1, which selects internal speed 2 (PA25); PA24 (internal speed 1, -1000) is never selected
or written. After a power-off both are 0 again, so the drive always powers up unarmed. Start:
enable at 0 rpm, a full read-back, then the speed. Stop: speed 0, enable off. Reversing passes
through standstill with the enable off. Normal grinding is a negative speed. Normal operation
writes nothing to EEPROM.

Unarmed check at connect, before anything else: the original controller enables with forced SON
(P3-15 = 1) and runs on PA24 (P3-16 = 0); SON is in EEPROM, so a drive it left running powers up
armed. PA53 stored as 1 does the same. Only what is wrong gets its safe value written (EEPROM: it
stays), and is read back. Then the factory setup above is checked; anything else shows "Drive
setup check failed" and nothing else is written.

Settings check (`PARAMS` in `drive_tse.cpp`), at every connect, printed on serial (115200):
required ones (PA4 = 1, PA22 = 1, PA23 >= 2500, P3-17..19 = 0, P3-30/31 = 0) are stored with the
needed value when different (EEPROM, once, then read back; PA4 asks for a drive restart); wiring
(no input active) refuses the drive; the rest (PA24/25, PA34/35, PA40/41, PA55, PA74, P3-0..3) is
printed only. `WRITE_SETTINGS = false` refuses instead of writing. The PA55 meaning (input active
level) is a guess from a garbled manual table.

### RS485 lines swapped (Advanced > RS485 lines, V2 board + TSE only)

Some TSE drive cables have RS485 A and B the other way round: the V2 board has A/+ on the USB-C
D+ and B/- on D-, the drive end D- = A/+. Swapping A and B inverts the differential signal, so
with **RS485 lines = Swapped** UART1 inverts RX and TX (Arduino `begin(..., invert = true)`; RTS/DE
not inverted). Normal = no change at all: the UART is opened exactly as before. Only on boards with
`BOARD_RS485_SWAP` (V2; compiled out on V1). Applied in `motor_init()` (`modbus_set_lines_swapped`)
only while the TSE is the selected drive; drive recovery and drive reset use the same bus setting.

What changes with the lines swapped (details at the top of `modbus.cpp`):

- Idle: the receiver relies on the drive's bias. With bias the line idles as mark after the
  inversion; without (drive off, cable out) the THVD2410 fail-safe level becomes a held break:
  nothing is received, requests time out as with no drive.
- Own transmission: DE and RE# are tied, so while sending the receiver output floats to its
  pull-up, which reads as a low line once inverted: one 0x00 (framing error / break) per request.
  A Modbus reply never starts with 0x00, so a 0x00 before the first reply byte is dropped (counted
  as `echoBytes` in `modbus_stats()`). The UART keeps transmitting while its receiver sees that low:
  the core's RS485 half-duplex mode sets `rs485rxby_tx_en`.

**The setting is the user's.** Confirming Swapped stores it, then runs the link test
(`drive_link_test_run()` in `drive_recovery.cpp`), every time it is confirmed (so also to test
again); Swapped stays whatever the outcome. Confirming Normal stores it and restarts, no test.

**Link test** (reads only, motor off):
1. 1 s quiet line: no byte may arrive (a weak bias on the drive end shows up here).
2. The drive's probe at every TSE rate (`TSE_BAUDS`, as the recovery: other firmware may have
   changed PA72): it must answer and identify as the selected drive.
3. At that rate, 300 reads alternating 2 and 10 words of static settings: all answered, CRC intact,
   never refused, the same values every time, no stray bytes.
4. The quiet line again.

Only a perfect run passes. Not found swapped: the same search with normal lines tells whether the
cable just isn't swapped. Outcomes (`LinkTest` in `drive_recovery.h`): Link OK, Link OK at another
rate (the screen sends the user to Drive recovery, which then runs swapped), Lines are not swapped,
No answer, Wrong drive, Link not stable (main cause in words: noise, lost, damaged, changed or
refused). Each result screen gives what happened, what it means and what to do, and that Swapped is
saved; serial prints every count, including echo bytes dropped and the slowest reply.

Afterwards: the outcome is stored (pdata flag `rs485Test`). The setting's screen shows "Last link
test: ...", and the menu shows Swapped in yellow until a test passed. TSE drive recovery says which
lines it uses while searching and on its result screen, and when it finds nothing it points at the
other setting. The drive link itself stays strict: the first request without a valid answer drops
the link and stops the motor.

Untested on a drive: check on the bench that a swapped cable passes (serial: about one echo byte
per request), and a straight cable gives "Lines are not swapped".

## Drive reset (Advanced, JMC and TSE)

Puts back the settings this firmware changes on the drive, to their grinder-factory values
(`DEFAULTS` in `drive_jmc.cpp` / `drive_tse.cpp`). Only settings whose grinder-factory value is
known are in the list: hardcoded, never read from the drive (it may already be changed), and no
drive-manual defaults (a manual default may not be how the grinder shipped). Each is read first and
only written when different, then read back. Then the RS485 bus is shut and the
screen stays until the power goes: no further write and no restart (a restart would connect and
set the drive up again). Code: `drive_reset_run()` in `drive_recovery.cpp`.

- JMC: the 0x1010 Save word on, then P01-01 = 1 (speed mode), stored; Save stays on (cleared by a
  later connect). The next connect finds P01-01 different and sets the drive up again. The other setup registers (P01-02/03/21, P02-03/04,
  P05-00..03/10/11) keep this firmware's values: their grinder-factory values are unknown. Add them
  here once a log of an untouched SG98 drive shows them (tool-jmc-probe-v1).
- TSE: PA53, PA4, PA22, PA23, P3-15..19, P3-30/31 as measured on a KFM drive in the grinder.

"Reset default" only resets the controller's own settings.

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
    drive_recovery.cpp "Drive recovery": finds a JMC / TSE set to another baud rate, sets 9600;
                       "Drive reset": drive settings back to their original values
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

- **Drive-side stop on lost communication.** No drive stops by itself when the controller goes
  quiet: RT, JMC and TSE keep their last command until the controller reconnects (the connect
  zeroes the speed first). TSE PA74 = 1 should do it, but it was never tested on the KFM (an alarm
  that needs a power cycle after every controller sleep would be worse), so it isn't set. RT and
  JMC may have a comm-timeout parameter too; find it in the manuals and test on each drive first.
- **TSE on hardware.** The TSE code follows the KFM bench sessions but hasn't run in this firmware
  (V2 PCB not released). First session: connect, unarmed check after a power cut while running
  (PA53 / SON), start/stop, reversal, torque limit writes (PA34/35 RAM, not used on the bench), and
  calibration. Check first that PA53 = 1 (RAM) really enables the motor with the factory input
  setup (DI1 = SON function, not wired): the manual says so, the bench sessions used SON instead.
- **TSE torque reading.** 0x1007 reads fine (bench: -15 at 800 rpm, -12 at 300 rpm while grinding,
  signed with the direction), but whether it is % of rated torque is unverified, and whole units
  are coarse. Calibration measures idle per drive, so purge detection only depends on that through
  its absolute floors (GRIND_MIN / EMPTY_MIN % rated) and the 90 % stall check.
- **JMC 0x1010 "Save"** (branch `test/jmc-save-clear`, untested on a drive). The original firmware
  set it on first use and left it on, and writes made while it is set evidently end up in EEPROM:
  every grind stored its speed limit and torque command. Now Save is only switched on to store the
  settings that must survive a drive restart (the [restart] ones, the command sources, speed limit
  and torque command 0); the next connect with nothing to store clears it (0x1010 = 0, 0), and from
  then on all writes are RAM only. Check on a drive: serial shows `JMC: Save word on/off/cleared`
  and `(stored)` / `(RAM)` per setup write; after the second boot a third boot must write nothing
  stored and find the Save word off.
- **JMC start / stop by the control word** (same branch, untested). With Save off, the speed limit
  (grind rpm) and torque command (torque setting, normal direction) stay loaded while stopped, so a
  start is control word 7 + 0x0F and a stop is control word 3 alone (7 writes per grind -> 3).
  Control word 3 is a CiA402 quick stop: the drive brakes per its forced-stop setting, P01-20 digit 3
  (manual default 0 = as P01-20.0, dynamic brake; 1 = torque P01-21; 2 = ramp P01-22). The setup
  stores digit 3 = 2 (other digits kept when P01-20 reads back; nibble order assumed n.3210, check
  the panel shows n.2xxx) and P01-22 = `QUICKSTOP_MS` (300: <= 100 ms per 1000 rpm whatever P01-22's
  reference speed is; tool-jmc-tune-v1 measures the value for exactly 100 ms per 1000 rpm). Both
  may be unreadable: then they are written once (NVS flag `jmcQstop`). Check on a
  drive: stop time, the status word after a stop (no fault shown), and the GbW stop lag. With Save
  on or unknown the old behaviour stays: speed limit and torque command zeroed at every stop.
- **Engine rewrite check on hardware.** The drive code was restructured (one engine, a register map
  per drive) and compared against the old code in a host simulation: same registers, same order,
  except for telemetry timing. Worth one session per drive type on the bench.

