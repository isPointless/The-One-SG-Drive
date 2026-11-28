# JMC probe: find out what your drive answers to

For SG98 owners with the **JMC** servo drive and the **SG PCB V1** controller board.

We don't have a JMC drive ourselves, and it is picky about which settings it lets us read and
change. This little test program asks your drive about every setting, one at a time, and writes
down what happens. You send us that log, and we know what we're working with.

**It does not tune or change anything.** The motor never turns.

## What it does, in short

1. **Reads every address** (about 6600) one at a time. For each one the drive can:
   - answer with a value,
   - refuse ("exception"),
   - say nothing at all ("silent"), or
   - answer too late, or with a damaged message.
2. **Writes the same values back.** Every setting that answered gets written with the value it
   just gave, so nothing changes. This shows which settings accept a write. It never touches the
   control word or the save/restore commands.
3. Saves everything on the board as it goes. One command afterwards turns that into two files
   you send us: the full log and a results table.

A full run takes **up to about 30 minutes**. There is also a **quick probe** of about 50 important
settings that takes about a minute.

## What you need

- Your SG98 with the JMC drive and the SG PCB V1 controller board, powered as normal.
- A USB-C cable from the controller board to your computer.
- A computer with [VS Code](https://code.visualstudio.com/) and the
  [PlatformIO extension](https://platformio.org/install/ide?install=vscode).
- This repository, opened in VS Code (*File > Open Folder*).

## Step by step

### 1. Close every serial monitor

Only one program can use the USB port at a time. Close any open serial monitor in PlatformIO, the
Arduino IDE, the web flasher page, `screen`, and so on. If uploading or logging says the port is
**busy**, this is why.

### 2. Put the probe firmware on the board

Open a terminal in VS Code (*Terminal > New Terminal*) and run:

```sh
pio run -e tool-jmc-probe-v1 -t upload
```

The screen now says **JMC probe** and **Ready**, and the START button LED is on.

> `pio` not found? Use the PlatformIO terminal instead: click the PlatformIO icon (ant head) in
> the left bar, then *Quick Access > Miscellaneous > New Terminal*.

### 3. Open the serial monitor

In the same terminal:

```sh
pio device monitor -e tool-jmc-probe-v1
```

This is where you type commands and watch the probe work. Every 10 seconds you'll see:

```
# press START or type 's' in the serial monitor to start the probe  ('h' = help, 'q' = quick probe)
```

You don't need to save anything from this window: the board saves everything itself, and step 6
collects it into a file.

### 4. Run the quick probe first (1 minute)

Click in the terminal and type **`q`**. No Enter needed. It reads about 50 important settings,
once with the normal bus settings (8N1) and once with 8N2. Wait for `# QUICK PROBE DONE`.

### 5. Run the full probe (up to ~30 minutes)

Press the **START button** on the grinder, or type **`s`** in the terminal. The screen shows how far
it is and how many addresses answered. The START LED blinks while it runs.

To stop early, press START again or type **`x`**. Stopping is safe.

Wait until the grinder's screen says **Done**.

> **Computer went to sleep, or the cable came loose?** Nothing is lost: the board keeps going on
> its own power and saves everything as it goes. You only miss the live view. To keep watching
> during a long run, stop the computer from sleeping: on Windows set *Settings > System > Power &
> battery > Screen and sleep* to **Never**; on a Mac put `caffeinate -i` in front of the monitor
> command; on Linux turn off automatic suspend. Plug a laptop into its charger.

### 6. Collect the results into files

Close the serial monitor first: press **Ctrl+C** in the terminal (only one program can use the
port). Then run:

```sh
pio run -e tool-jmc-probe-v1 -t fetch
```

This reads everything the probe saved on the board and writes two files into the
**`jmc-probe-results`** folder in the project:

```
Done. Send us these files:
  .../The-One-SG-Drive/jmc-probe-results/jmc-probe-20261128-2215.log
  .../The-One-SG-Drive/jmc-probe-results/jmc-probe-20261128-2215.csv
```

- **`.log`**: everything every probe run printed, line by line (the quick probe too).
- **`.csv`**: the results table: one row per address that answered, with the write-back results.
  It opens in Excel, Numbers or Google Sheets.

It says *"no answer from the probe"*? The probe is still running: wait until the screen says
**Done**, then run it again.

### 7. Send us the files

Send both files, plus a photo of the drive's display if it shows an alarm (`AL.xxx`).

### 8. Put the grinder firmware back

```sh
pio run -e sg-drive-v1 -t upload
```

Your grinder settings and calibration are kept: the probe doesn't touch them.

## Good to know

- **Read-only options:** the quick probe (`q`) and the read scan (`r`) only read. If you'd rather
  not write anything, run `r` instead of `s`. You can do the write test later with `w`: it uses the
  read results saved on the board, even after a power cycle.
- **What's saved on the board:** everything a run prints (the log), and the settings that
  answered (for `w` and `c`). It's saved as it goes, so a stopped probe, a loose cable or a power
  cut keeps everything up to that point. It uses a part of the flash the grinder firmware doesn't
  use: your grinder settings are never touched. `e` (twice) clears it.
- **Is the write test safe?** It writes each setting with the value the drive just reported, so
  nothing should change. It reads every one back and warns (`!!`) if a value differs. It checks
  the drive's status every 25 writes and stops if the drive reports a fault or the servo switches
  on. Some drives store each write in their EEPROM; one write per setting is nothing for its
  lifetime.
- **Drive shows an alarm?** Write down the code, power-cycle the grinder, and send it along with
  the log.
- **"NO ANSWER from the drive":** check that the grinder is on and the drive cable is plugged in.
  Then try another framing (`f`) or baud rate (`b`) and press START again.

## Commands

Type the letter in the serial monitor:

| Key | What it does |
| --- | --- |
| `s` | Full probe: read scan, then write-back test (same as the START button) |
| `q` | Quick probe: about 50 key settings, with 8N1 and 8N2 |
| `r` | Read scan only |
| `w` | Write-back test only (uses the saved read results) |
| `c` | Print the results table (CSV) again |
| `d` | Print the saved log again: everything earlier runs printed, also after a power cycle |
| `e` | Erase the saved log and results (type it twice) |
| `v` | Verbose: also list every silent address |
| `f` / `b` / `t` | Next framing (8N1, 8N2, 8E1, 8O1) / baud rate / reply timeout |
| `x` | Stop a running probe (or press START) |
| `h` | Help |

## Reading the log (for developers)

One line per address:

```
READ  0x2510  9488 P05-10         1r  = 2000 (0x07D0)  [12 ms]
READ  0x2113  8467 P01-13         1r  EXC 02 illegal address
W06   0x2510  9488 P05-10         1r  accepted  [14 ms]
W10   0x2510  9488 P05-10         1r  silent
LATE  0x2288: 7 bytes arrived after the 250 ms timeout
```

- Columns: type, address in hex, address in decimal, the parameter it probably is, number of
  registers, result.
- Names: `0x2GII` is shown as `P0G-II` (hex scheme). `0`..`999` is the decimal scheme
  (`P05-10 dec` = 510). `2100`..`2199` are the `dNN` monitor values.
- Silent addresses are only counted in the summary line every 256 addresses. Use `v` to list
  them.
- `[12 ms]` is how long the drive took to start answering. `LATE` means the drive did answer,
  just after the timeout: raise it with `t`.
