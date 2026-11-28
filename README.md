# The One SG Drive

**A replacement controller for LingLong SG64 and SG98 coffee grinders.**

The One sits where the original remote control box was and drives the grinder's servo motor over
RS485. It adds a colour display, a knob, automatic purging and grind-by-weight with a Bluetooth scale.
It runs on the current controller board (**SG PCB V2**) and on the original SG98 remote (**V1**).

It is designed for the LingLong **SG64** and **SG98** with their servo drives. In principle it can
run any servo-motor grinder whose drive talks Modbus over RS485, but only the **JMC**, **RT** and
**TSE** drives are implemented.

> ⚠ **Use at your own risk.** Changing motor settings directly affects how the grinder runs.
>
> **Disclaimer of liability.** The boards, their designs and this firmware are provided "as is",
> without warranty of any kind, express or implied, including but not limited to the warranties of
> merchantability, fitness for a particular purpose and non-infringement. To the maximum extent
> permitted by applicable law, the designers, makers, contributors and distributors of these boards
> and this firmware shall in no event be liable for any claim, damage or other liability, whether
> direct, indirect, incidental, special, exemplary or consequential, including but not limited to
> damage to grinders, servo drives, motors or other property, personal injury, or loss of use,
> arising out of or in connection with the installation, use or inability to use them, even if
> advised of the possibility of such damage. Installing and using them is entirely at your own risk
> and responsibility.

**[📖 User manual](MANUAL.md)** · **[⬇ Install / update the firmware](#how-to-install)**

## How to install

Installing or updating the firmware takes about a minute, straight from your web browser. You don't
need to download or set up anything.

1. **On a computer, open the installer in Chrome or Edge:**

   ### 👉 [Open the installer](https://ispointless.github.io/The-One-SG-Drive/)

   (Safari, Firefox and phones can't talk to USB devices, so they won't work.)

2. **Plug the controller into your computer** with a USB-C cable, in the port on the long side,
   right under the display:

   ![Plug the USB-C cable into the long side, under the display](web-flasher/usb-port.svg)

   Use a cable that can transfer data, not a charge-only cable. The other USB-C port, at the end,
   goes to the grinder.

   On the original SG98 remote (V1), use its only USB-C port: underneath, right below the knob.

   <img src="web-flasher/usb-port-v1.svg" alt="Original SG98 remote: plug the USB-C cable into the port underneath, below the knob" width="300">

3. **Pick your controller on the page** (The One / V2, or the original SG98 remote / V1), click
   **"Install firmware"**, choose the controller in the list that pops up, and confirm.
   Wait until it says it's done. The controller restarts by itself.

**Updating** works the same way. Your settings are normally kept. When an update changes how
settings are stored, the installer page says so, and the controller starts with default settings.
The [manual](MANUAL.md#updating-the-firmware) explains how to check this beforehand.

## Features

- **Made for the SG64 and SG98:** JMC, RT and TSE servo drives over RS485. The controller is
  powered through the same cable.
- **Clear display:** live RPM and a torque gauge while grinding, and a scrolling menu wheel. You
  can choose brightness and a colour theme.
- **Automatic purge:** a one-time calibration teaches it how the empty grinder sounds, so it can
  tell from the motor load when the last beans are through. It then purges forward and, if you
  like, in reverse.
- **Grind by weight** with a Bluetooth scale: Acaia, Bookoo, Felicita, Decent, Skale, Timemore,
  Varia and [more](https://github.com/isPointless/ESP32Arduino-BLEScale#supported-scales). It
  learns from every shot to stop closer to your target, and shows the scale's battery level.
- **Safe motor control:** the motor runs with a torque limit, a blocked motor stops by itself, and
  the drive's own settings are checked before anything runs.
- **Easy updates** from the browser (see above), with your settings kept.
- **Built-in self-test** for new boards.
- **Open source**, so you can see and change everything.

## Design history
- **V0, built by hand for an SEW-Movidrive controlled Ditting 1403:** Here, the original idea of
  running a coffee grinder through a bus-controlled motor driver was born. 
- **V1, "LL RS485 Grind Controller":** the first replacement remote for the SG98. It had RT and
  JMC drives, a small display and a knob, and introduced automatic purging and grind by weight.
- **SG PCB V2:** a new board built for the SG64, and compatible with the SG98. It has an ESP32-S3,
  a 1.9" colour display, a knob with push button, a START button with LED, and RS485 over USB-C
  (also the power supply).
- **The One:** the firmware rebuilt for the V2 board. It adds a new display interface, TSE drive
  support, calibrated purge detection, support for 20+ scales, a factory self-test and the browser
  installer.

## License

- **Firmware** (this repository): free software under the
  [GNU General Public License v3.0 or later](LICENSE). You may use, study, change and share it. If
  you share changed firmware, it must stay open source under the same license.
- **PCB and housing**: these are in the separate SG-PCB-V2 repository (private), under
  **CC BY-NC-SA 4.0**. You may build one for yourself, as long as you credit the design.
  **Selling boards or housings is not allowed** without written permission.

---

Working on the firmware itself? See [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).
