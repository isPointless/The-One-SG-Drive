# 3. The probe: what does your drive answer to?

About 40 minutes, most of it waiting. **The computer doesn't need to stay connected** while it
runs.

The probe asks the drive about every setting, one at a time, and writes down what happens. You
send us the result. **The motor never turns**, and no setting is changed: anything it writes, it
writes with the value it just read.

You need part [1. Setting up](1-setup.md) done.

## Step 1: Upload the probe

Connect the controller as in part 1, step 5 (rear switch **off**, then the USB cable). In a
PlatformIO terminal:

```
pio run -e tool-jmc-probe-v1 -t upload
```

The controller screen now says **JMC probe** and **Ready**, and the START button lights up.

## Step 2: Quick probe (1 minute, with the computer)

```
pio device monitor -e tool-jmc-probe-v1
```

Click in the terminal and type the letter **`q`** (no Enter needed). Lines starting with `READ`
scroll by. Wait for **`# QUICK PROBE DONE`**, then stop the monitor: **Ctrl+C**.

## Step 3: Full probe (about 30 minutes, without the computer)

1. Switch the controller's **rear switch on**. It now runs from the drive.
2. **Unplug the USB cable.** The controller screen stays on.
3. Press **START** on the controller.

**How you know it's running:** the START button blinks, and the controller screen shows how far it
is (a bar and a counter).

**To stop early:** press START again. Stopping is safe: everything up to then is kept.

Wait until the controller screen says **Done**. The results are saved on the controller itself.

> **Only if we asked for it: the everything scan** (about 70 minutes). Start it from the computer
> instead of with START: in step 2, type **`a`** instead of `q`. Then stop the monitor (Ctrl+C),
> and do 1 and 2 of this step (rear switch on, unplug). It keeps running.

## Step 4: Get the results off the controller

1. Switch the controller's **rear switch off** (the controller switches off; nothing is lost).
2. Plug the USB cable back in. The controller starts again from the USB power.
3. Run:

   ```
   pio run -e tool-jmc-probe-v1 -t fetch
   ```

4. It ends with something like:

   ```
   Done. Send us these files:
     .../The-One-SG-Drive/jmc-probe-results/jmc-probe-20261203-2215.log
     .../The-One-SG-Drive/jmc-probe-results/jmc-probe-20261203-2215.csv
   ```

Those two files are in the **`jmc-probe-results`** folder of the project (see the Explorer in VS
Code). Send us both. If the drive's display showed an alarm (`AL.` followed by a number), send a
photo too.

*"no answer from the probe"*? Is a serial monitor still running? Stop it (Ctrl+C) and run the
fetch command again.

## Step 5: Put the normal controller firmware back

The test version from part 2:

```
pio run -e sg-drive-v1 -t upload
```

Or the normal release: see the end of part 1. Your controller settings are kept either way.

## Good to know

- **Type a letter, no Enter** (with the monitor running): `h` shows all commands, `d` prints
  everything the probe saved earlier (also after a power cut), `c` prints the results table again.
- **Drive switched off halfway?** Nothing breaks. Wait 15 to 20 seconds, switch the drive on,
  and press START again.
- **`NO ANSWER from the drive`:** check that the drive is on and the drive cable is plugged in.
