# 3. The probe: what does your drive answer to?

**For the original SG98 remote (V1) only.** About 35 minutes, most of it waiting.

The probe asks the drive about every setting, one at a time, and writes down what happens. You
send us the result. **The motor never turns**, and no setting is changed: anything it writes, it
writes with the value it just read.

You need part [1. Setting up](1-setup.md) done. Connect the controller as in part 1, step 5 (rear
switch off): the computer stays connected for the whole run.

## Step 1: Upload the probe

In a PlatformIO terminal:

```
pio run -e tool-jmc-probe-v1 -t upload
pio device monitor -e tool-jmc-probe-v1
```

The grinder screen now says **JMC probe** and **Ready**, and the START button lights up. Every
10 seconds the monitor shows a line starting with `# press START or type 's'`.

**Keep the computer awake.** The probe saves everything on the controller itself, so nothing is
lost if the computer sleeps. But you won't see it running.
- **Windows:** *Settings → System → Power & battery → Screen and sleep* → **Never**, and plug in
  the charger.
- **Mac:** start the monitor like this instead: `caffeinate -i pio device monitor -e tool-jmc-probe-v1`.

## Step 2: Quick probe (1 minute)

Click in the terminal and type the letter **`q`** (no Enter needed). Lines starting with `READ`
scroll by. Wait for **`# QUICK PROBE DONE`**.

## Step 3: Full probe (about 30 minutes)

Press **START** on the grinder, or type **`s`**.

**How you know it's running:** the START button blinks, and the grinder screen shows how far it
is (a bar and a counter). In the monitor, a summary line appears every 256 addresses.

**To stop early:** press START again, or type **`x`**. Stopping is safe; everything up to then is
kept.

Wait until the grinder screen says **Done**.

> **Only if we asked for it: the everything scan.** Type **`a`** instead of `s`. It checks all
> 65536 addresses and takes **about 70 minutes**. It only reads.

## Step 4: Get the results off the controller

1. Stop the monitor: click in the terminal, **Ctrl+C**.
2. Run:

   ```
   pio run -e tool-jmc-probe-v1 -t fetch
   ```

3. It ends with something like:

   ```
   Done. Send us these files:
     .../The-One-SG-Drive/jmc-probe-results/jmc-probe-20261203-2215.log
     .../The-One-SG-Drive/jmc-probe-results/jmc-probe-20261203-2215.csv
   ```

Those two files are in the **`jmc-probe-results`** folder of the project (see the Explorer in VS
Code). Send us both. If the drive's display showed an alarm (`AL.` followed by a number), send a
photo too.

*"no answer from the probe"*? It's still running: wait for **Done** on the grinder screen, then
run the fetch command again.

## Step 5: Put the grinder firmware back

V1, the test version from part 2:

```
pio run -e sg-drive-v1 -t upload
```

Or the normal release: see the end of part 1. Your grinder settings are kept either way.

## Good to know

- **Type a letter, no Enter:** `h` shows all commands, `d` prints everything the probe saved
  earlier (also after a power cut), `c` prints the results table again.
- **Grinder switched off halfway?** Nothing breaks. Wait 15 to 20 seconds, switch it on, and start
  the full probe again.
- **`NO ANSWER from the drive`:** check that the grinder is on and the drive cable is plugged in.
