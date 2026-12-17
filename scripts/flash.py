#!/usr/bin/env python3
"""Build and flash mqbtelemetryreader without pressing BOOT/RESET.

The firmware uses the S3's native USB (TinyUSB CDC), so esptool's DTR/RTS reset
can't reach the chip. Instead:
  1. "1200 bps touch": opening the port at 1200 baud makes the Arduino core
     reboot into the ROM bootloader (works on every build of this firmware).
  2. Firmware 0.0.7+ also accepts the line "MTR-BOOTLOADER" on USB serial.
  3. The ROM shows up as a (possibly renamed) port; esptool flashes it and
     resets the board back into the app.

The car's Haldex board (serial ending A01) is refused unless --allow-haldex.

Usage:
  ~/.platformio/penv/bin/python scripts/flash.py            # build + flash
  ~/.platformio/penv/bin/python scripts/flash.py --skip-build
  ~/.platformio/penv/bin/python scripts/flash.py --port /dev/cu.usbmodemXXXX
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

PROJECT = Path(__file__).resolve().parents[1]
ENV = "t2can"
HOME_PIO = Path.home() / ".platformio"
PIO = HOME_PIO / "penv" / "bin" / "pio"
PYTHON = HOME_PIO / "penv" / "bin" / "python"
ESPTOOL = HOME_PIO / "packages" / "tool-esptoolpy" / "esptool"
ESPRESSIF_VID = 0x303A
PROTECTED_SERIAL_SUFFIXES = ("A01",)  # car Haldex board, never flash this firmware on it
MAGIC = b"\nMTR-BOOTLOADER\n"

# Flash layout from default_16MB.csv via the PlatformIO build.
IMAGES = (
    (0x0000, "bootloader.bin"),
    (0x8000, "partitions.bin"),
    (0xE000, None),  # boot_app0.bin from the framework, located at runtime
    (0x10000, "firmware.bin"),
)

try:
    from serial import Serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("pyserial missing: run this with ~/.platformio/penv/bin/python")


def esp_ports() -> list:
    return [p for p in list_ports.comports() if p.vid == ESPRESSIF_VID]


def serial_of(port: str) -> str:
    for p in list_ports.comports():
        if p.device == port:
            return p.serial_number or ""
    return ""


def pick_port(requested: str | None, allow_haldex: bool) -> str:
    if requested:
        port = requested
    else:
        ports = esp_ports()
        if not allow_haldex:
            ports = [p for p in ports if not (p.serial_number or "").endswith(PROTECTED_SERIAL_SUFFIXES)]
        if not ports:
            names = ", ".join(p.device for p in esp_ports()) or "none"
            sys.exit(f"No PT board found (ESP32 ports: {names}). Plug it in or pass --port.")
        if len(ports) > 1:
            sys.exit("More than one board: " + ", ".join(p.device for p in ports) + ". Pass --port.")
        port = ports[0].device
    if not allow_haldex and (port.endswith(PROTECTED_SERIAL_SUFFIXES) or serial_of(port).endswith(PROTECTED_SERIAL_SUFFIXES)):
        sys.exit(f"{port} is the car's Haldex board. Refusing (use --allow-haldex if you really mean it).")
    return port


def board_id(port) -> str:
    """USB serial number without colons: the same board in app and download mode."""
    return (port.serial_number or "").replace(":", "").upper()


def wait_for(port: str, timeout: float) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if any(p.device == port for p in list_ports.comports()):
            return True
        time.sleep(0.2)
    return False


def touch_1200(port: str) -> None:
    try:
        s = Serial(port, 1200)
        s.dtr = False
        time.sleep(0.3)
        s.close()
    except Exception:  # noqa: BLE001
        pass


def send_magic(port: str) -> None:
    try:
        with Serial(port, 115200, timeout=0.5) as s:
            s.write(MAGIC)
            s.flush()
            time.sleep(0.3)
    except Exception:  # noqa: BLE001
        pass


def rom_port_after(kick, port: str, allow_haldex: bool) -> str | None:
    """Run a kick and wait for the board to come back in download mode."""
    before = {p.device for p in esp_ports()}
    # With two boards plugged in, only follow the chosen one.
    serial = next((board_id(p) for p in esp_ports() if p.device == port), "")
    if not serial:
        return None
    kick(port)
    end = time.monotonic() + 8
    gone = False
    while time.monotonic() < end:
        time.sleep(0.3)
        now = {p.device for p in esp_ports() if board_id(p) == serial}
        if port not in now:
            gone = True
        new = sorted(now - before)
        if new:
            return new[0]
        if gone and port in now:
            return port  # same name came back after a reset
    return None


def find_boot_app0() -> Path:
    for path in (HOME_PIO / "packages").glob("framework-arduinoespressif32*/tools/partitions/boot_app0.bin"):
        return path
    sys.exit("boot_app0.bin not found; run a normal PlatformIO build once.")


def esptool_cmd(port: str, baud: int, before: str) -> list[str]:
    build = PROJECT / ".pio" / "build" / ENV
    cmd = [str(PYTHON), str(ESPTOOL), "--chip", "esp32s3", "--port", port, "--baud", str(baud),
           "--before", before, "--after", "hard-reset",
           "write-flash", "-z", "--flash-mode", "dio", "--flash-freq", "80m", "--flash-size", "16MB"]
    for offset, name in IMAGES:
        path = find_boot_app0() if name is None else build / name
        if not path.is_file():
            sys.exit(f"Missing {path}; build first.")
        cmd += [hex(offset), str(path)]
    return cmd


def main() -> int:
    ap = argparse.ArgumentParser(description="Build and flash without buttons.")
    ap.add_argument("--port")
    ap.add_argument("--skip-build", action="store_true")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--allow-haldex", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args()

    env = dict(os.environ, PLATFORMIO_SETTING_ENABLE_TELEMETRY="No")
    if not args.skip_build:
        subprocess.run([str(PIO), "run", "-e", ENV], cwd=PROJECT, env=env, check=True)

    port = pick_port(args.port, args.allow_haldex)
    print(f"Port: {port} (serial {serial_of(port) or '?'})")

    app_port = port
    attempts = (("1200 bps touch", touch_1200), ("firmware command", send_magic), ("already in ROM?", None))
    for i, (label, kick) in enumerate(attempts, 1):
        print(f"\nAttempt {i}: {label}")
        target = app_port
        if kick is not None:
            rom = rom_port_after(kick, app_port, args.allow_haldex)
            if rom is None:
                print("  board did not re-enumerate")
                continue
            print(f"  download mode on {rom}")
            target = rom
            time.sleep(0.5)
        result = subprocess.run(esptool_cmd(target, args.baud, "default-reset"), cwd=PROJECT)
        if result.returncode == 0:
            if wait_for(app_port, 12):
                print(f"\nFlashed. Board is running the new firmware on {app_port}.")
            else:
                print("\nFlashed. If the port doesn't come back, unplug/replug USB once.")
            return 0
        time.sleep(1.5)
        if not wait_for(app_port, 5):
            try:
                app_port = pick_port(None, args.allow_haldex)
            except SystemExit:
                pass

    print("\nAll automatic attempts failed. Hold BOOT, tap RESET, release BOOT, then run:\n"
          "  ~/.platformio/penv/bin/python scripts/flash.py --skip-build", file=sys.stderr)
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
