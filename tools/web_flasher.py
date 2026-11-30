#!/usr/bin/env python3
"""Package the firmware for the browser flasher (web-flasher/).

Builds one firmware per board (unless --no-build) and copies each board's four flash parts into
web-flasher/firmware/<board>/, with web-flasher/manifest-<board>.json for ESP Web Tools. The page
lets the user pick the board and loads that manifest. Boards (see BOARDS below):

    v2  SG PCB V2 (The One)          env sg-drive-v2
    v1  SG PCB V1 (SG98 remote)      env sg-drive-v1

Flash layout per board:

    bootloader.bin  @ 0x0000
    partitions.bin  @ 0x8000
    boot_app0.bin   @ 0xE000   (OTA data: boot from app0)
    firmware.bin    @ 0x10000

The parts are flashed separately on purpose: the merged firmware.factory.bin also covers the
NVS partition (0x9000) and would wipe settings, calibration and the self-test result on every
update. Kept settings are only used if the new firmware has the same SETTINGS_VERSION
(definitions.h); otherwise it resets them to defaults on its first boot (self-test result kept).
manifest.json carries that version so the page can show it. A brand-new board can still be
erased completely: the flasher offers that option.

Usage (from the project root):
    python3 tools/web_flasher.py              # build + package
    python3 tools/web_flasher.py --no-build   # package the last build

Then publish the web-flasher/ folder (GitHub Pages or any HTTPS host), or test it locally:
    cd web-flasher && python3 -m http.server 8000   ->  http://localhost:8000
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

BOARDS = {  # key: (PlatformIO env, name shown in the manifest)
    "v2": ("sg-drive-v2", "The One SG Drive - SG PCB V2"),
    "v1": ("sg-drive-v1", "The One SG Drive - SG PCB V1"),
}
ROOT = Path(__file__).resolve().parent.parent
WEB = ROOT / "web-flasher"
BOOT_APP0 = Path.home() / ".platformio" / "packages" / "framework-arduinoespressif32" / "tools" / "partitions" / "boot_app0.bin"


def parts(env):
    """(file in the package, source, flash offset) for one build."""
    build = ROOT / ".pio" / "build" / env
    return [
        ("bootloader.bin", build / "bootloader.bin", 0x0000),
        ("partitions.bin", build / "partitions.bin", 0x8000),
        ("boot_app0.bin", BOOT_APP0, 0xE000),
        ("firmware.bin", build / "firmware.bin", 0x10000),
    ]


def find_pio():
    for candidate in (shutil.which("pio"), Path.home() / ".platformio" / "penv" / "bin" / "pio"):
        if candidate and Path(candidate).exists():
            return str(candidate)
    sys.exit("PlatformIO (pio) not found - install it or run with --no-build after building in VS Code.")


def settings_version():
    """SETTINGS_VERSION from definitions.h: a different value resets the settings on first boot."""
    match = re.search(r'#define SETTINGS_VERSION "([^"]+)"', (ROOT / "src" / "definitions.h").read_text())
    return match.group(1) if match else "unknown"


def release_version():
    """Release tag shown on the page: the pushed tag in CI (v1.1.3), else from git: the tag on this
    commit, or the last tag plus how far past it (v1.1.3-2-gab1081b), or "development build"."""
    if os.environ.get("GITHUB_REF_TYPE") == "tag" and os.environ.get("GITHUB_REF_NAME"):
        return os.environ["GITHUB_REF_NAME"]
    for args in (["--exact-match"], []):
        try:
            out = subprocess.run(["git", "describe", "--tags"] + args, cwd=ROOT, capture_output=True, text=True)
        except OSError:
            break
        if out.returncode == 0 and out.stdout.strip():
            return out.stdout.strip()
    return "development build"


def build_id(env):
    header = ROOT / ".pio" / "build" / env / "generated" / "build_id.h"
    match = re.search(r'FW_BUILD_ID "([0-9a-f]+)"', header.read_text()) if header.exists() else None
    return match.group(1) if match else "unknown"


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--no-build", action="store_true", help="package the last builds instead of building")
    args = parser.parse_args()

    envs = [env for env, _ in BOARDS.values()]
    if not args.no_build:
        print("Building " + ", ".join(envs) + " ...")
        subprocess.run([find_pio(), "run"] + sum((["-e", e] for e in envs), []), cwd=ROOT, check=True)

    missing = [str(src) for env in envs for _, src, _ in parts(env) if not src.exists()]
    if missing:
        sys.exit("Missing build output:\n  " + "\n  ".join(missing))

    out = WEB / "firmware"
    if out.exists():
        shutil.rmtree(out)
    for old in WEB.glob("manifest*.json"):
        old.unlink()
    settings = settings_version()
    release = release_version()

    for key, (env, name) in BOARDS.items():
        (out / key).mkdir(parents=True)
        total = 0
        for file, src, _ in parts(env):
            shutil.copyfile(src, out / key / file)
            total += src.stat().st_size
        version = build_id(env)
        manifest = {
            "name": name,
            "version": version,
            "release": release,                   # release tag, shown on the page (ESP Web Tools ignores it)
            "settings_version": settings,         # shown on the page (ESP Web Tools ignores it)
            "new_install_prompt_erase": True,     # fresh board: offer a full erase
            "new_install_improv_wait_time": 0,    # no Wi-Fi provisioning on this device
            "builds": [{
                "chipFamily": "ESP32-S3",
                "parts": [{"path": f"firmware/{key}/{file}", "offset": offset} for file, _, offset in parts(env)],
            }],
        }
        (WEB / f"manifest-{key}.json").write_text(json.dumps(manifest, indent=2) + "\n")
        print(f"{key}: {release}, firmware {version}, settings v{settings} ({total / 1024:.0f} KB) -> manifest-{key}.json")


if __name__ == "__main__":
    main()
