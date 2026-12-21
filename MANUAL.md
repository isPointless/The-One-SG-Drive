# The One SG Drive: user manual

**New controller, or want to update its firmware? → [How to install](README.md#how-to-install)**
(or go straight to the [installer](https://ispointless.github.io/The-One-SG-Drive/)).

> ⚠ **Use at your own risk.** Most settings directly change how the motor runs. Change them with
> care.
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

**Contents:** [Installation](#hardware-installation) · [First start](#first-start) ·
[Controls](#controls) · [Main screen](#main-screen) · [Grinding and purge](#grinding-and-purge) ·
[Grind by weight](#grind-by-weight) · [Menu](#menu) · [Messages](#messages) ·
[Drive notes](#drive-notes) · [Updating](#updating-the-firmware)

## Hardware installation

The installation differs per board. Everything after this section applies to both, with one small
difference on the V1: only **START** wakes it from sleep.

### Original SG98 remote (SG PCB V1)

1. **Switch off the servo drive**, the grinder's power supply box.
2. **Mount the controller** with the supplied screws, thumb screws and spacer.
3. **Confirm your drive's wiring**, then **connect the M12 connector** (4-pin) to the back of
   the controller.
4. **Turn on the controller and the drive.**

The USB-C port is only for [updating the firmware](#updating-the-firmware) from a computer.

### The One (SG PCB V2)

TBD.

## First start

1. **Choose your drive:** *Menu → Advanced → Drive type* (TSE, JMC or RT; the default is TSE on
   The One and JMC on the V1).
   The controller restarts with the new drive. The bottom left of the main screen shows the drive
   status. It should go to **Connected**.
   - **JMC:** the first time, the screen says *"First use, reboot drive"*. Switch the drive off and
     on once.
   - **TSE:** no setup needed. The grinder manufacturer already set the drive up.
2. **Check the direction:** press **START** in RPM mode and check that the burrs turn the right
   way. If they don't, change *Menu → Advanced → Motor direction*.
3. **Calibrate** (needed for automatic purge). The first time it connects, the controller asks
   *"Calibration needed"*.
   - **Make sure the grinder is empty**, then **press and hold the knob** to start.
   - The grinder runs through all speeds by itself and stops when done. That takes about 40 s
     (JMC), 50 s (TSE) or 60 s (RT).
   - You can also run it later from *Menu → Calibrate*.

## Controls

The controller has a **knob** (turn it, press it, or press and hold it) and a **START** button.

| Where | Turn the knob | Press START | Press the knob | Hold the knob |
|---|---|---|---|---|
| Main screen, RPM mode | set speed (RPM) | start grinding | open the menu | switch to grind by weight |
| Main screen, grind by weight | set target weight | start grinding | open the menu | switch to RPM mode |
| Grinding | change speed | stop (or purge, see *Purge /w button*) | stop | |
| Purging / grinding by weight | | stop | stop | |
| Menu | scroll | back / exit | open the item | |
| Changing a setting | change the value | cancel | save | |

An error message that needs confirming is cleared by pressing the knob once. The next press opens
the menu.

## Main screen

**RPM mode** shows the speed you'll grind at. Underneath are two statuses:

| Drive | Meaning |
|---|---|
| Disconnected | no contact with the drive: check the cable and that the drive is on |
| Starting up.. | connecting to the drive |
| Connected | ready |
| Enabled | motor powered (grinding) |
| Fault | the drive reports an alarm (see [Messages](#messages)) |

| Purge | Meaning |
|---|---|
| Enabled | automatic purge is on |
| Disabled | automatic purge is off (*Menu → Auto purge*) |
| Not calibrated | run the calibration first |
| Detecting.. / Imminent! | while grinding: watching for beans, then beans detected (purge comes when they run out) |
| Purging | purge running |

**Grind by weight mode** shows the **Target** weight and the live **Scale** weight side by side.
At the bottom right is the scale status: *Disconnected*, *Connecting..*, *Connected*, or *Lost..*
(connected, but no weight arriving). Once connected, a small **battery icon** next to "Scale" shows
the scale's battery: green is full, yellow is half, red is nearly empty.

While grinding, the left side shows the live speed and the right side a gauge: **motor load (%)**
in RPM mode, or **progress towards the target weight** in grind by weight mode.

The screen dims after 15 minutes without use. After the *Sleep time* the controller switches
itself off. Press START or the knob to wake it (on the V1: START).

## Grinding and purge

Press **START** to grind. The controller watches the motor load: it notices when beans are being
ground, and when they run out. After the last bean (*Purge delay*), it purges:

**pause → forward burst → (pause → reverse burst)**

Each step can be set in *Menu → Purge settings*. Set a speed to 0 to skip that burst. Pressing START
or the knob stops the grinder at any time. If nothing is ground for the *Auto off time*, it stops by
itself.

Turning the knob to change the speed while grinding cancels a coming purge (*Imminent!* goes back to
*Detecting..*). About a second after the new speed is reached, the controller starts watching the
load again.

Automatic purge needs a [calibration](#first-start). Changing the drive type asks for a new one.

*Purge sensitivity* sets how far above the empty-grinder load the controller looks. Higher = it
notices beans more easily, but the grinder must run closer to its empty load before it counts as
empty. Watch the status at the bottom right:

- It purges while beans are still grinding: raise it.
- It stays on *Detecting..* while grinding (never *Imminent!*): raise it.
- It shows *Imminent!*, but keeps running empty and doesn't purge: lower it.

## Grind by weight

The controller grinds until a Bluetooth scale reaches your target weight.

**Supported scales** include Acaia (Pearl S, Lunar, Pyxis, ...), Bookoo Themis, Felicita Arc, Decent,
Skale, Timemore, Varia Aku, DiFluid, Eureka Precisa and more:
[full list](https://github.com/isPointless/ESP32Arduino-BLEScale#supported-scales). Acaia, Bookoo
and Felicita have been tested the most.

1. **Hold the knob** on the main screen to switch to grind by weight.
2. **Switch on the scale.** The controller connects by itself and shows *Connected*. The scale must
   not be connected to its phone app at the same time.
3. **Put your cup on the scale**, check there are enough beans in the hopper, and turn the knob to
   set the **target weight**.
4. **Press START.** The scale is tared automatically and the grinder stops at the target. A Bookoo
   beeps when it's done.

Tips:
- **Self-learning:** the scale always shows the coffee a little late; grounds are still on their way
  when the motor stops. The controller watches the motor load to see how much it is grinding right
  now (a fuller hopper grinds faster), and learns from every good shot how far the scale runs behind.
  It gets more accurate over the first few grinds. Calibrate first (*Menu → Calibrate*): without a
  calibration it only uses the scale, which works but is less exact.
- **Grind size:** coffee ground this way is often slightly finer than in RPM mode, because of the
  weight of the beans pressing in. Set the grinder a bit coarser to compensate. An emptying hopper
  also changes the grind over time, so keep the hopper partly filled.
- **Only one scale:** use *Menu → GbW settings → Save scale* so the controller only connects to one 
  scale, and not one you use for other purposes.
- **Leaving:** hold the knob again to go back to RPM mode. This also disconnects the scale.

## Menu

Press the knob on the main screen to open the menu, and turn it to scroll. The highlighted line shows
the current value. Press to change a setting, turn to adjust, press to **save**, or press **START**
to cancel. START in the list goes back.

### Main menu

| Setting | What it does | Default |
|---|---|---|
| EXIT MENU | Back to the main screen | |
| Auto purge | Purge automatically when the beans run out (needs a calibration) | Enabled |
| Purge settings › | Purge menu, see below | |
| GbW settings › | Grind by weight menu, see below | |
| Sleep time | Minutes without use before the controller switches itself off. 0 = never | 120 min |
| Brightness | Display brightness, 1-30 | 28 |
| Theme | Colour of the menu and highlights | Green |
| LED max brightness | Brightness of the START button light, 0-30. 0 = off | 30 |
| Invert scrolling | Turn the knob the other way to scroll the menu | Disabled |
| Calibrate | Teach the controller the empty grinder (for auto purge). **Grinder empty**, then hold the knob | |
| Manual | Shows a QR code to this manual | |
| About | Board, firmware version, settings version, self-test result. *Re-run self-test* tests the board | |
| Advanced › | Motor and drive settings, see below | |
| Startup | V2 only. Choose the 1.55 s Duerlis x itsPointless intro (text first, then the D), Classic opening panels or Off. Press the encoder to save. Applies at power-up and wake | Duerlis |
| Games | Turn to choose Pong or Snake and click to play. In Pong, clear 24 blocks with three lives. Aim with the paddle edges and click to serve after a miss. In Snake, turn to steer left or right. Click to retry. START returns to the game list, then to the menu | |

### Purge settings

| Setting | What it does | Default |
|---|---|---|
| BACK | Back to the main menu | |
| Purge sensitivity | 1-10. Higher if it purges too early or never shows *Imminent!*, lower if it stays on *Imminent!* while running empty | 5 |
| Purge /w button | START while grinding starts a purge instead of just stopping | Enabled |
| Purge RPM | Speed of the forward purge. 0 = off (no forward purge) | 2000 rpm |
| Reverse RPM | Speed of the reverse purge. 0 = off (no reverse purge) | 0 (off) |
| Purge delay | How long it must run empty before purging | 2000 ms |
| Purge duration | Length of each purge burst | 3000 ms |
| Purge 0rpm time | Pause before each purge burst | 1000 ms |
| Auto off time | Stop if nothing is ground for this long. 0 = never | 60 s |

### GbW settings (grind by weight)

| Setting | What it does | Default |
|---|---|---|
| BACK | Back to the main menu | |
| GbW RPM | Grinding speed | 800 rpm |
| GbW Slow RPM | Slower speed for the last part | 300 rpm |
| GbW Slow mg | How much of the target is ground at the slow speed (4500 mg = the last 4.5 g). 0 = no slow part. A slower end is more exact. Set when the drive type is chosen | 4500 mg (98 mm, RT/JMC), 2000 mg (64 mm, TSE) |
| Start delay | Wait after START before grinding, so pressing the button doesn't disturb the scale | 100 ms |
| SpeedModifier | Learned automatically (grams per revolution x 10000), best left alone. Starts from a guess per drive type | 5300 (98 mm), 1200 (64 mm) |
| Lag time | Learned automatically: how far the scale runs behind the burrs. Best left alone | 400 ms |
| Save scale | *Save*: only connect to the scale that's connected now. *Don't save*: connect to any supported scale | |

### TSE stopping

For a normal stop or direction change, the controller commands zero speed and keeps
the servo enabled while it decelerates using the selected PA41 setting.
It requests disable once a fresh speed reading is within ±5 rpm, or after 1.5 s
if the drive is still turning. The timeout does not guarantee standstill.
A drive alarm, lost link or blocking shutdown bypasses this wait.

### Advanced

| Setting | What it does | Default |
|---|---|---|
| BACK | Back to the main menu | |
| Max RPM | Highest speed you can set (also the purge limit) | 2000 rpm |
| Min RPM | Lowest speed you can set | 100 rpm |
| Motor torque | Torque limit of the motor, in % | 100 % |
| Motor ramp | *JMC only:* drive stiffness, 0-12. Higher holds the speed tighter but can be louder. The drive needs a restart afterwards | 1 |
| Acceleration | *TSE only:* ramp time from zero to 1000 rpm. Same levels as Deceleration, saved independently. A shorter time requests faster spin-up. Applies on the next start | Firm 80 ms |
| Deceleration | *TSE only:* ramp time from 1000 rpm to zero. Soft 150 ms, Normal 100 ms, Firm 80 ms, Strong 65 ms or Fast 50 ms. Shorter times request stronger braking. Actual stopping time depends on speed, load and torque limits. Applies on the next start | Firm 80 ms |
| Motor acceleration | *RT only:* how fast the motor speeds up and stops. Normal = the drive's own setting; each step slower doubles the time, Fast halves it | Normal |
| Motor direction | Normal / Reversed burr direction | Normal |
| Drive type | TSE, JMC or RT. Each box is wired for one drive type: select that type and connect the box only to that drive. The controller restarts and asks for a new calibration | TSE (V1: JMC) |
| Drive recovery | *JMC and TSE only, only when no drive is connected:* for a drive that other firmware (e.g. SG98-SG64) set to another baud rate. It searches every baud rate, sets the drive back to 9600 and restarts the controller. If it says so, switch the grinder off and on afterwards | |
| Drive reset | *JMC and TSE only, only with the drive connected:* puts back the drive settings this controller changed, as far as it knows how the grinder came (JMC: control mode and the stored setup; TSE: all). Then it stays on its result screen: switch the grinder off. For handing the drive back to the original controller or other firmware. With this controller, the next start sets the drive up again | |
| Reset default | *RESET*: all controller settings back to default (calibration included) and restart. The drive is not changed: use *Drive reset* for that | |

## Messages

Problems show in a red bar at the top of the main screen. Some disappear after a few seconds;
the others are cleared by pressing the knob once.

| Message | What to do |
|---|---|
| Drive connection failed / Drive connection lost | Check the drive cable and that the drive is on. Check *Drive type*. Ran other firmware before? Try *Menu → Advanced → Drive recovery* |
| Wrong drive type selected? | A drive answers, but not as the selected type. Set the right drive in *Menu → Advanced → Drive type* |
| Drive fault: 0x.. | The drive reports an alarm (the code is the drive's alarm number). Check the drive, then switch it off and on |
| Drive packet loss | The connection to the drive is unreliable. Check the cable |
| Drive setup check failed | The drive's settings were changed from the manufacturer's setup, so it can't be controlled safely. TSE: a setting differs from how the drive ships (inputs, mode, PA53). JMC: the drive switches itself on at power-up (P06-00 must be 0) |
| Motor stalled.. | The motor is blocked. Switch off and check the grinder |
| Write error, please reboot all | Switch off the drive and the controller, then on again |
| First use, reboot drive / Please Reboot Drive | (JMC) Switch the drive off and on to activate the new settings |
| No drive connection | That function needs a connected drive |
| Calibration cancelled | Calibration was stopped. Run it again from the menu |
| No scale connected | Switch on the scale and wait for *Connected* |
| Scale connection lost | The scale switched off, went out of range or its battery is low. The grinder stopped |
| No output after 3s | Nothing arrived on the scale: is the hopper empty, or the cup not on the scale? |
| Out of beans: START adds rest | The beans ran out during the grind. Add beans and press START with the same cup on the scale: it grinds the rest (no tare). Press the knob to cancel (then START starts over), or take the cup off. Stays up to 10 minutes |

## Drive notes

**TSE:** no special setup. The grinder manufacturer already set the drive up.

**JMC:** the controller runs the drive in *torque mode*, with a torque limit as a safety feature.
To use the original remote control box again, set the drive's parameter **P01-01** back from **2 to
1** (speed mode).

**RT:** no special setup.

## Updating the firmware

Use the [installer](https://ispointless.github.io/The-One-SG-Drive/), as described in
[How to install](README.md#how-to-install). Choose your controller on the page, and plug the
computer into the USB-C port on the long side, under the display (V1: its only USB-C port).

Coming from the original V1 firmware? Its settings are stored differently, so the first start
after the update uses the default settings: set your drive type and calibrate again.

**Erase the board** when you update from a different or previous firmware version: the installer
ticks *Erase device* for you. That clears your settings, calibration and saved scale, so note your
favourite settings first, then set the drive type, calibrate and connect the scale again afterwards
(a V2 board also runs its self-test again). Untick it only to re-install firmware with the same
**settings version** (shown on the installer page and in *Menu → About*) and keep your settings.
