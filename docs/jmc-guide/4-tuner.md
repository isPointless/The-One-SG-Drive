# 4. The tuner: a steadier motor

**For the original SG98 remote (V1) only.** About 30 minutes, of which 5 with the motor running.

The tuner tries out settings on the running motor and keeps the ones that make the rpm and torque
steadier. It also tests a smooth speed-up and a smooth stop. The motor never goes faster than
**1500 rpm**, in either direction. The results stay on the controller; you send them to us, and we
build them into the normal controller firmware.

**The motor turns during tuning: empty hopper, no beans, hands away from the burrs.**

You need part [1. Setting up](1-setup.md) done, with the `test/jmc-save-clear` branch selected.
Connect the controller as in part 1, step 5 (rear switch off): it stays connected to the computer
while you restart the drive.

## Step 1: Read 13 settings off the drive's display

The drive accepts new settings over the cable, but doesn't tell the controller its current ones.
So you read them off the drive's own display and type them in. They're also what the tuner puts
back if you want to undo everything.

How to look up a parameter on the drive's display: see the drive manual, chapter 5.4. **Only
look: don't change anything there.**

Write down what the display shows for each one:

| Parameter | What it is | Factory value | Your value |
| --- | --- | --- | --- |
| P01-01 | Control mode | 0 (the controller sets 2) | |
| P01-02 | Tuning mode | 0 (the controller sets 1) | |
| P01-03 | Rigidity | 13 | |
| P01-04 | Inertia ratio | 300 | |
| P02-10 | Speed loop gain | 400 | |
| P02-11 | Speed loop integral time | 2000 | |
| P08-20 | Torque filter | 100 | |
| P04-00 | Speed command source | 0 | |
| P04-14 | Acceleration time | 0 | |
| P04-15 | Deceleration time | 0 | |
| P01-20 | Stop methods (`n.` and 4 digits) | n.0000 | |
| P01-22 | Emergency-stop time | 0 | |
| P00-24 | Cable speed (`n.` and 4 digits) | n.0303 | |

**Write the numbers without the decimal point:** a display showing `40.0` means `400`.

## Step 2: Type them into the tuner

1. In VS Code, open the **Explorer** (top icon in the left bar). Open the folders **test_fw** →
   **jmc_tune**, and click **main.cpp**.
2. Scroll to about **line 57**, the block under `1. BASELINE`. It looks like this:

   ```cpp
   constexpr bool BASELINE_FILLED_IN = false;

   constexpr uint16_t BASE_P01_01 = 2;      // control mode ...
   constexpr uint16_t BASE_P01_02 = 1;      // tuning mode ...
   ```

3. In each `BASE_...` line, replace the number between `=` and `;` with your value. Leave the
   rest of the line alone.
4. **P01-20 and P00-24 are written differently:** the four digits after `n.`, with `0x` in front.
   The display shows `n.0000` → type `0x0000`. It shows `n.0303` → type `0x0303`.
5. Change `BASELINE_FILLED_IN = false` into **`BASELINE_FILLED_IN = true`**.
6. **Save the file:** **Ctrl+S** (Mac: **Cmd+S**). A white dot on the file's tab means it's not
   saved yet; after saving it turns into an ×.

Don't change anything under `2. TEST SETTINGS` unless we asked you to.

## Step 3: Upload the tuner

In a PlatformIO terminal:

```
pio run -e tool-jmc-tune-v1 -t upload
pio device monitor -e tool-jmc-tune-v1
```

The controller screen says **JMC tuner** and **Ready (setup first)**. Leave the monitor running: it
saves everything in the `logs` folder.

If the screen says **Baseline not filled in**, step 2 isn't saved, or `true` is missing. Fix it,
save, and upload again.

## Step 4: Setup, then restart the drive

1. Press **START**. The motor doesn't turn yet. The tuner puts the drive in the mode it needs, and
   makes the cable connection faster (so it can measure more precisely). The screen says
   **Restart the drive**.
2. Restart the drive: drive **off**, wait **15 to 20 seconds**, **on**. The controller and the
   monitor stay on (if the monitor closed, start it again with the second command of step 3).
3. **Check the drive's display:** P01-20 must now start with a **2** (`n.2...`). If the 2 is on the
   right instead (`n...2`), stop here: type `R` in the terminal, restart the drive, and tell us.

## Step 5: Tuning (about 5 minutes)

1. Press **START**. The screen asks: **The motor will turn. Hopper empty, hands away?**
2. Press **START** again to begin.

The motor spins up to 800 rpm. Every few seconds you hear the speed change slightly: those are the
tests. The screen shows what it's tuning and how steady the motor is. At the end it stops the motor
a few times on purpose (the stop test), then speeds up and slows down once, slowly.

**Press START at any moment to stop the motor.** It stops right away.

It's done when the screen says **Done - result saved**. The monitor shows the result, starting with
`JMC TUNE RESULT` and ending with `END`.

## Step 6: Send us the result

1. Type the letter **`p`** in the terminal: the result is printed once more.
2. Stop the monitor: **Ctrl+C**.
3. Send us the newest log file(s) from the `logs` folder. The result is in there.

The result also stays on the controller: upload the tuner again any time and type `p`.

## Step 7: Put the normal controller firmware back

1. **Slow the cable connection down again:** start the monitor (second command of step 3), type
   **`N`**, then stop the monitor (**Ctrl+C**). The screen says **Baud back to normal**.
2. Restart the drive: drive **off**, wait **15 to 20 seconds**, **on**.
3. Upload the normal controller firmware:

   ```
   pio run -e sg-drive-v1 -t upload
   ```

4. On its first start, the normal controller firmware sets the drive back to how it runs the motor and asks
   for one more drive restart (*"First use, reboot drive"*): drive off, 15 to 20 seconds, on.

**Forgot step 1?** The controller screen says it can't reach the drive. Go to *Menu → Advanced →
Drive recovery* and choose **Start**: it finds the drive and fixes the connection.

## Good to know

| You see / want | What to do |
| --- | --- |
| **Drive not in speed mode** | The drive wasn't restarted after step 4. Restart it (off, 15 to 20 seconds, on), START. |
| **Gains have no effect** | Same: restart the drive, START. If it happens again, send us the log. |
| **Drive not answering** | The drive was switched off, or the drive cable is loose. Switch it on and start step 5 again. |
| `UNSTABLE` lines in the monitor | Normal: a setting went too far, the tuner went straight back. |
| An alarm on the drive's display (`AL.` and a number) | Write it down, restart the drive, send us the code and the log. |
| **Undo everything** | Upload the tuner (step 3), type **`R`**, then restart the drive. Your values from step 1 are put back, the cable speed included. |
| Try the found settings by ear | Type **`b`** (puts them on, until the next restart), then **`j`** (12 seconds at 800 rpm with the spread shown). |
