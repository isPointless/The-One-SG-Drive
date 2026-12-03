# 2. Test: the grinder firmware that spares the drive's memory

**Do this first.** About 20 minutes.

**Why:** the firmware so far made the JMC drive store every start and stop in its permanent memory
(EEPROM). That memory wears out after many writes. This test version only stores settings when
they really change, and keeps everything else in temporary memory. It also starts and stops the
motor with fewer commands, and stops it on a short, smooth brake ramp.

You need part [1. Setting up](1-setup.md) done, with the `test/jmc-save-clear` branch selected.

## Step 1: Upload and start the monitor

Connect the controller as in part 1, step 5 (rear switch off). In a PlatformIO terminal:

```
pio run -e sg-drive-v1 -t upload
pio device monitor -e sg-drive-v1
```

Leave the monitor running for the whole test: it saves everything in the `logs` folder.

## Step 2: Three connects

Lines starting with **`JMC EEPROM test:`** are the ones that matter. Each time the controller
connects to the drive, check that your line matches the expected one.

| | Do this | Expected on the monitor |
| --- | --- | --- |
| **Connect 1** | Nothing: the controller just restarted after the upload. The grinder screen says *"First use, reboot drive"*. | `connected, found the Save word ON. Settings stored now: 2` (or more) `... restart the drive now` |
| **Connect 2** | Restart the drive: grinder **off**, wait **15 to 20 seconds**, **on**. The controller connects again by itself. | `connected, found the Save word ON. Settings stored now: 0. Save word now: OFF` |
| | Now look at the drive's own display: parameter **P01-20** must start with a **2** (`n.2000`, or `n.2` followed by other digits). | |

How to look up a parameter on the drive's display: see the drive manual, chapter 5.4. Only look:
don't change anything there.

## Step 3: Grind tests

Each start and stop prints `run stopped. N writes for start + stop. Save word OFF: nothing stored`.

1. **Start and stop, 3 times.** Empty hopper is fine. Press START, wait 3 seconds, press START.
   The motor should stop **smoothly within about half a second**, and the screen shows no error.
   Expected: **`3 writes`**.
2. **Other speed:** turn the knob to another speed, then start and stop once. Expected:
   `4 writes`, and the motor runs at the new speed.
3. **Reverse:** *Menu → Motor direction → Reversed*. Start for 3 seconds, stop. Set it back to
   **Normal**.
4. **A real grind** with beans, including the purge. If you use grind-by-weight, grind one shot
   with it too.

## Step 4: Connect 3, the real result

Restart the drive: grinder **off**, wait **15 to 20 seconds**, **on**. Expected:

```
JMC EEPROM test: connected, found the Save word OFF. Settings stored now: 0. Save word now: OFF ...
JMC EEPROM test: the drive powered up with speed limit 0, torque command 0: 0 / 0, grinding was not stored (good)
```

This proves your grinding of step 3 was **not** written into the drive's permanent memory.

## Step 5: Send us the results

Stop the monitor (click in the terminal, **Ctrl+C**). Send us:

- the log file(s) from the `logs` folder (the newest ones; check the date and time in the name)
- what P01-20 showed on the drive's display
- anything that felt or sounded different: the stop, the start, an error on the screen

## If something is different

| You see | What it means |
| --- | --- |
| Connect 3 still says `found the Save word ON` | Clearing it didn't work. Send us the log. |
| `the drive powered up with ... NOT 0: these were stored` | Temporary writes were stored after all. Send us the log. |
| `Save word UNREADABLE` | The drive doesn't report it. Not a problem in itself: send us the log. |
| P01-20 shows the 2 on the **right** (`n.0002`) | The digits are in the other order. Tell us before grinding more. |
| An error or *"Fault"* on the grinder screen after a stop | Write it down, restart the drive (off, 15 to 20 seconds, on), send us the log. |
| The motor stops abruptly or runs on for seconds | Tell us: the brake ramp needs another value. |

Next: the [probe](3-probe.md) and the [tuner](4-tuner.md). They are separate test programs that
replace the grinder firmware while they run; each part says how to put the grinder firmware back.
