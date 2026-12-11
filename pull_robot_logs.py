"""
One-command utility to pull saved BioBuzz flight CSV logs and shooter calibration JSON
from the REV Control Hub (/sdcard/FIRST/logs/ and /sdcard/FIRST/biobuzz_shooter_calibration.json)
into ./robot_logs/ over USB or Control Hub Wi-Fi (192.168.43.1:5555).

Usage:
    python pull_robot_logs.py
"""

import csv
import json
import os
import shutil
import subprocess
import sys

CONTROL_HUB_WIFI_ADDR = "192.168.43.1:5555"
REMOTE_LOG_DIR = "/sdcard/FIRST/logs"
REMOTE_CALIB_JSON = "/sdcard/FIRST/biobuzz_shooter_calibration.json"
REMOTE_TUNING_JSON = "/sdcard/FIRST/biobuzz_launcher_tuning.json"
REMOTE_APEX_CSV = "/sdcard/FIRST/biobuzz_apex_points.csv"
REPO_DIR = os.path.dirname(os.path.abspath(__file__))
DEST_DIR = os.path.join(REPO_DIR, "robot_logs")


def find_adb() -> str:
    on_path = shutil.which("adb")
    if on_path:
        return on_path

    candidates = []
    local_app_data = os.environ.get("LOCALAPPDATA", "")
    if local_app_data:
        candidates.append(os.path.join(local_app_data, "Android", "Sdk", "platform-tools", "adb.exe"))
    android_home = os.environ.get("ANDROID_HOME") or os.environ.get("ANDROID_SDK_ROOT")
    if android_home:
        candidates.append(os.path.join(android_home, "platform-tools", "adb.exe"))
        candidates.append(os.path.join(android_home, "platform-tools", "adb"))

    # Also check local.properties in project root
    local_props = os.path.join(REPO_DIR, "local.properties")
    if os.path.isfile(local_props):
        with open(local_props, "r", encoding="utf-8", errors="ignore") as f:
            for line in f:
                if line.strip().startswith("sdk.dir="):
                    raw_sdk = line.strip().split("=", 1)[1].replace("\\:", ":").replace("\\\\", "\\")
                    candidates.append(os.path.join(raw_sdk, "platform-tools", "adb.exe"))
                    candidates.append(os.path.join(raw_sdk, "platform-tools", "adb"))

    for c in candidates:
        if os.path.isfile(c):
            return c

    print("ERROR: Could not locate 'adb'. Connect via REV Hardware Client or install Android platform-tools.")
    sys.exit(1)


def ensure_device_connected(adb: str) -> None:
    res = subprocess.run([adb, "devices"], capture_output=True, text=True, check=False)
    lines = [ln.strip() for ln in res.stdout.splitlines()[1:] if ln.strip() and "\tdevice" in ln]
    if lines:
        print(f"Connected ADB device: {lines[0].split()[0]}")
        return

    print(f"No USB ADB device detected; attempting Wi-Fi connect to Control Hub ({CONTROL_HUB_WIFI_ADDR})...")
    conn = subprocess.run([adb, "connect", CONTROL_HUB_WIFI_ADDR], capture_output=True, text=True, check=False)
    print(conn.stdout.strip() or conn.stderr.strip())

    res2 = subprocess.run([adb, "devices"], capture_output=True, text=True, check=False)
    lines2 = [ln.strip() for ln in res2.stdout.splitlines()[1:] if ln.strip() and "\tdevice" in ln]
    if not lines2:
        print(
            "ERROR: No Control Hub reachable over USB or Wi-Fi (192.168.43.1:5555).\n"
            "Connect to the Control Hub Wi-Fi network or plug in USB-C and re-run."
        )
        sys.exit(1)


def summarize_latest(dest_dir: str) -> None:
    calib_file = os.path.join(dest_dir, "biobuzz_shooter_calibration.json")
    if os.path.isfile(calib_file):
        try:
            with open(calib_file, "r", encoding="utf-8") as f:
                data = json.load(f)
            print("\n=== Saved Shooter Calibration JSON ===")
            if "fittedTargetVelocityAt56In" in data:
                print(
                    f"  TARGET_VELOCITY @ 56\" : {data['fittedTargetVelocityAt56In']:.1f} ticks/s\n"
                    f"  VELOCITY_STEP / 10\"   : {data['fittedVelocityStepPer10In']:.2f} ticks/s "
                    f"({data.get('fittedSlopeTicksPerIn', 0.0):.2f} ticks/in)\n"
                    f"  Max Residual / R^2    : {data.get('maxResidualTicks', 0.0):.1f} ticks/s | R^2={data.get('rSquared', 0.0):.3f}"
                )
            samples = data.get("samples", [])
            print(f"  Recorded Samples ({len(samples)}):")
            for s in samples:
                print(f"    - {s.get('distanceInches', 0):.1f}\" -> {s.get('velocityTicksPerSec', 0):.0f} ticks/s [{s.get('hiveState', '')}]")
        except Exception as exc:
            print(f"  (Could not parse calibration JSON: {exc})")

    logs_subdir = os.path.join(dest_dir, "logs")
    search_dir = logs_subdir if os.path.isdir(logs_subdir) else dest_dir
    csv_files = sorted(
        f for f in os.listdir(search_dir) if f.endswith(".csv") and f != "latest_run.csv"
    )
    if not csv_files:
        return

    newest = os.path.join(search_dir, csv_files[-1])
    print(f"\n=== Latest Flight Log: {csv_files[-1]} ({len(csv_files)} total logs captured) ===")
    try:
        with open(newest, "r", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        events = [f"  [{r['elapsed_ms']}ms] {r['event']}" for r in rows if r.get("event")]
        print(f"  Total Rows: {len(rows)}")
        if events:
            print("  Discrete Events:")
            for ev in events[:15]:
                print(ev)
    except Exception as exc:
        print(f"  (Could not summarize CSV: {exc})")


def main() -> None:
    adb = find_adb()
    ensure_device_connected(adb)
    os.makedirs(DEST_DIR, exist_ok=True)

    print(f"Pulling {REMOTE_LOG_DIR} -> {DEST_DIR} ...")
    subprocess.run([adb, "pull", REMOTE_LOG_DIR, DEST_DIR], check=False)
    subprocess.run([adb, "pull", REMOTE_CALIB_JSON, DEST_DIR], check=False)
    subprocess.run([adb, "pull", REMOTE_TUNING_JSON, DEST_DIR], check=False)
    subprocess.run([adb, "pull", REMOTE_APEX_CSV, DEST_DIR], check=False)

    print(f"\nLogs saved in: {DEST_DIR}")
    summarize_latest(DEST_DIR)


if __name__ == "__main__":
    main()
