# PlatformIO extra script for env tool-jmc-probe-v1: adds the target "fetch".
#
#     pio run -e tool-jmc-probe-v1 -t fetch
#
# Reads everything the JMC probe saved on the board (it keeps its full log in flash, see
# test_fw/jmc_probe/main.cpp) and writes two clean files into jmc-probe-results/:
#
#     jmc-probe-<date>-<time>.log   the saved log of all runs, exactly as the board printed it
#     jmc-probe-<date>-<time>.csv   the results table (addresses with a value + write-back results)
#
# No serial monitor needed (it must be closed: one program per port). Runs in PlatformIO's own
# Python, which has pyserial. Nothing on the board changes.
import datetime
import time
from pathlib import Path

Import("env")  # noqa: F821  (PlatformIO/SCons)

LOG_BEGIN, LOG_END = "----- SAVED LOG BEGIN", "----- SAVED LOG END -----"
CSV_BEGIN, CSV_END = "----- CSV BEGIN -----", "----- CSV END -----"


def request(ser, command, begin, end, nothing, timeout_s):
    """Send a one-letter command, return the lines between the markers (None = nothing saved)."""
    ser.reset_input_buffer()
    ser.write(command.encode())
    lines, inside = [], False
    started = time.time()
    last_data = started
    while True:
        raw = ser.readline()
        now = time.time()
        if raw:
            last_data = now
            line = raw.decode("utf-8", "replace").rstrip("\r\n")
            if not inside:
                if line.startswith(begin):
                    inside = True
                elif nothing in line:
                    return None
            elif line.startswith(end):
                return lines
            else:
                lines.append(line)
        if not inside and now - started > 6:
            raise RuntimeError("no answer from the probe. Is it still running? Wait until the screen says "
                               "Done (or press START to stop it), then try again.")
        if inside and now - last_data > timeout_s:
            raise RuntimeError("the board stopped sending halfway: try again")


def find_port():
    """The board's own USB port (ESP32-S3 USB serial/JTAG, 303A:1001), or upload_port if set."""
    from serial.tools import list_ports

    configured = env.GetProjectOption("upload_port", "")  # noqa: F821
    if configured:
        return configured
    boards = [p.device for p in list_ports.comports() if p.vid == 0x303A and p.pid == 0x1001]
    if not boards:
        raise SystemExit("No controller found on USB: plug it in with a data cable (and close any serial monitor).")
    if len(boards) > 1:
        raise SystemExit("More than one controller is plugged in (" + ", ".join(boards) + "): unplug the others.")
    return boards[0]


def fetch(*args, **kwargs):
    import serial  # PlatformIO's Python has pyserial

    port = find_port()
    print(f"Reading the JMC probe results from {port} ...")

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = port, 115200, 0.5
    ser.dtr = ser.rts = False  # never reset the board
    try:
        ser.open()
    except serial.SerialException as e:
        raise SystemExit(f"Can't open {port}: {e}\nClose every serial monitor (PlatformIO, Arduino, web flasher) "
                         "and try again.")
    try:
        time.sleep(0.3)
        log = request(ser, "d", LOG_BEGIN, LOG_END, "no saved log yet", 5)
        csv = request(ser, "c", CSV_BEGIN, CSV_END, "no results to print", 5)
    except RuntimeError as e:
        raise SystemExit(f"Fetching failed: {e}")
    finally:
        ser.close()

    if log is None and csv is None:
        raise SystemExit("The board has no saved probe results yet: run the probe first.")

    out_dir = Path(env.subst("$PROJECT_DIR")) / "jmc-probe-results"  # noqa: F821
    out_dir.mkdir(exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M")
    written = []
    if log is not None:
        path = out_dir / f"jmc-probe-{stamp}.log"
        path.write_text("\n".join(log) + "\n", encoding="utf-8")
        written.append(path)
    if csv is not None:
        path = out_dir / f"jmc-probe-{stamp}.csv"
        path.write_text("\n".join(csv) + "\n", encoding="utf-8")
        written.append(path)
    print("\nDone. Send us these files:")
    for path in written:
        print(f"  {path}")


env.AddCustomTarget(  # noqa: F821
    name="fetch",
    dependencies=None,
    actions=[fetch],
    title="Fetch JMC probe results",
    description="Read the probe's saved log and results from the board into jmc-probe-results/",
    always_build=True,
)
