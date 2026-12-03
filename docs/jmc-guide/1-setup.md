# 1. Setting up your computer

For SG98 owners with the **JMC** drive and the original SG98 remote (V1). You do this once. After it, you can put test firmware on
the controller and save what it reports.

**Words used in this guide:**

- **Controller:** the SG98 remote with the screen, the knob and the START button. The firmware goes
  on this.
- **Drive:** the big box with the power supply and the **mains power switch**. It powers and
  controls the motor.
- **Motor:** the grinder itself, with the burrs.

**You need:** a computer (Windows, Mac or Linux), a USB-C cable that carries data (not a
charge-only cable), an internet connection, and about 30 minutes the first time.

The pictures in this guide are drawings: your screen may look slightly different.

## Step 1: Install the programs

1. **VS Code**, the program you'll work in: [code.visualstudio.com](https://code.visualstudio.com/).
   Install it with the normal settings.
2. **Git**, which downloads the firmware for you:
   - **Windows:** [git-scm.com/download/win](https://git-scm.com/download/win). Click *Next* through
     every screen; the defaults are fine.
   - **Mac:** nothing to do now. In step 2, if your Mac asks to install *"command line developer
     tools"*, click **Install**.
3. **The PlatformIO extension:** open VS Code. In the bar on the far left, click **Extensions**
   (the four squares). Type `PlatformIO IDE` in the search box, click it, then click **Install**.
   Wait until it's done (messages appear at the bottom right) and restart VS Code if it asks.
   An **orange ant head** now appears in the left bar.

![The parts of VS Code: the bar on the left, the terminal at the bottom, and the blue status bar](img/vscode-window.svg)

## Step 2: Download the firmware ("clone")

1. In the left bar, click **Source Control** (the icon with three dots and lines).
2. Click the blue **Clone Repository** button.
3. Paste this address in the box at the top and press **Enter**:

   ```
   https://github.com/isPointless/The-One-SG-Drive.git
   ```

4. Pick a folder to put it in (your *Documents* folder is fine), then click **Open** when VS Code
   asks. If it asks *"Do you trust the authors?"*, click **Yes**.

![Cloning: Source Control, Clone Repository, paste the address](img/clone.svg)

PlatformIO now downloads its own tools. **The first time this takes several minutes.** Wait until
the messages at the bottom right are gone.

## Step 3: Switch to the test version ("branch")

The JMC tests live in a separate version of the firmware. Click the **branch name** at the bottom
left of VS Code (it says `main`), and pick **`origin/test/jmc-save-clear`** from the list.

![Switching branch: click main at the bottom left, pick origin/test/jmc-save-clear](img/branch.svg)

The bottom left now says `test/jmc-save-clear`. **Getting a newer version later:** click the
circling arrows right next to the branch name.

## Step 4: Open a terminal

Commands go into a **terminal**. Always open it with PlatformIO's **New Terminal** button in the
blue bar at the very bottom. That terminal knows the `pio` command.

![The PlatformIO buttons in the blue bar: use New Terminal](img/pio-buttons.svg)

A panel opens at the bottom of VS Code. That's the terminal. To run a command from this guide:
copy it, click in the terminal, paste it (**Ctrl+V**; on a Mac **Cmd+V**), and press **Enter**.

## Step 5: Connect the controller

1. Switch the controller **off** with the switch on its back. With it on, the computer doesn't
   see the controller.
2. Plug the USB-C cable into your computer and into the controller: its only USB-C port,
   underneath, right below the knob. The cable now powers the controller.
3. **Leave the rear switch off as long as the cable is in.** The controller works as normal and
   talks to the drive. Keep the drive plugged in and switched on.

<img src="../../web-flasher/usb-port-v1.svg" alt="V1: the USB-C port underneath, below the knob" width="260">

**Restarting the drive.** The tests ask for this a few times: switch the drive **off** with its mains switch, wait
**15 to 20 seconds**, switch it **on**. The drive needs that long to really switch off. The
controller stays on (the USB cable powers it), and so does the serial monitor.

## Step 6: Put firmware on the controller ("upload")

Each part of this guide tells you which firmware to upload. The command always looks like this:

```
pio run -e sg-drive-v1 -t upload
```

The part after `-e` picks the firmware. The first upload takes several minutes, because the
firmware is built first. It's done when the last lines say **SUCCESS**. The controller then
restarts by itself.

## Step 7: Watch and save what the controller says (serial monitor)

The **serial monitor** shows the controller's messages. Start it with the same name as the upload:

```
pio device monitor -e sg-drive-v1
```

![The serial monitor in the terminal: Ctrl+C stops it; the log is saved in the logs folder](img/terminal-monitor.svg)

- **It saves itself.** Everything the monitor shows is also written to a file in the **`logs`**
  folder of the project. Find it in the **Explorer** (the top icon in the left bar). The file is
  named after the date and time, for example `logs/device-monitor-261203-101530.log`. Each time you
  start the monitor, a new file is created.
- **To stop:** click in the terminal and press **Ctrl+C** (on a Mac too: **Control**, not Command).
  The trash can icon at the top right of the terminal closes it, which also stops it.
- **Restarting the drive** doesn't stop the monitor: the controller stays on through the USB cable.
  If the monitor says it has closed (for example after an upload), start it again; a new log file
  starts.
- **Only one program can use the USB connection at a time.** Before an upload, stop the monitor
  first (Ctrl+C). Close any other serial monitor too: another VS Code window, the Arduino IDE, the
  web flasher page.

## When something doesn't work

| You see | What to do |
| --- | --- |
| `pio: command not found` / not recognized | You used a normal terminal. Open one with PlatformIO's **New Terminal** button (step 4). |
| `port is busy`, `Access denied`, `Resource busy` | A serial monitor is still running somewhere. Stop it (Ctrl+C), close other programs that use the port, try again. |
| `No device found`, or nothing happens | Is the rear switch of the controller **off**? Switch it off, unplug the USB cable and plug it back in. Still nothing: the cable may be charge-only, try another. |
| The upload stops at `Connecting...` | Unplug the USB cable, plug it back in, run the upload again. |

## Back to the normal controller firmware

When you're done testing, use the web installer as described in the
[README](../../README.md#how-to-install). Your controller settings are kept.
