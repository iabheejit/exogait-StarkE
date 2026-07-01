#!/usr/bin/env python3
"""
Replay recorded EMG data into the UNO Q's effort-assist pipeline via Bridge.

Runs ON the board (inside the App's Python container, where arduino.app_utils
is available) - not on the Mac. Invoke it via:
    adb shell "TMPDIR=/tmp arduino-app-cli app exec /home/arduino/ArduinoApps/effort_assist -- python replay_emg.py <csv_path>"
or by docker exec'ing into the running container directly.

Streams the 'envelope' column from a recorded CSV (e.g.
5_hardware/demos/bioamp_emg_test/emg_recording_*.csv) into the sketch via
Bridge.call("inject_sample", envelope_value) at a fixed rate, so the real
on-device filter-bypass/servo logic (effort_assist_firmware_unoq.ino's
inject_mode) runs on real recorded EMG instead of a floating/disconnected A0
pin. main.py's normal emg_sample handler keeps running concurrently and will
print effort/assist/servo status as usual - that's the actual test signal,
not anything this script prints itself.

Calls inject_stop() on exit (including Ctrl+C) so the sketch falls back to
reading the real A0 pin again afterward.
"""

import argparse
import csv
import sys
import time

from arduino.app_utils import Bridge


def replay(csv_path, rate_hz, speed, max_rows):
    interval = 1.0 / rate_hz / speed

    with open(csv_path) as f:
        reader = csv.DictReader(f)
        if "envelope" not in reader.fieldnames:
            print(f"ERROR: {csv_path} has no 'envelope' column (found: {reader.fieldnames})")
            sys.exit(1)

        print(f"Replaying {csv_path} at {rate_hz}Hz x{speed} speed (interval={interval*1000:.2f}ms)...")
        count = 0
        start = time.monotonic()

        for row in reader:
            envelope = int(float(row["envelope"]))
            try:
                Bridge.call("inject_sample", envelope, timeout=2)
            except Exception as e:
                print(f"WARNING: inject_sample failed at row {count}: {e}")

            count += 1
            if max_rows and count >= max_rows:
                break

            # Pace to the requested rate rather than firing as fast as possible
            target_time = start + count * interval
            sleep_time = target_time - time.monotonic()
            if sleep_time > 0:
                time.sleep(sleep_time)

            if count % (rate_hz) == 0:
                elapsed = time.monotonic() - start
                print(f"  ...{count} rows replayed ({elapsed:.1f}s elapsed)")

        print(f"Done. Replayed {count} rows.")


def main():
    parser = argparse.ArgumentParser(description="Replay recorded EMG CSV into the UNO Q effort-assist pipeline via Bridge")
    parser.add_argument("csv_path", help="Path to a recorded EMG CSV with a 'envelope' column")
    parser.add_argument("--rate", type=float, default=500.0, help="Original recording sample rate in Hz (default 500)")
    parser.add_argument("--speed", type=float, default=1.0, help="Playback speed multiplier (default 1.0 = real-time)")
    parser.add_argument("--max-rows", type=int, default=None, help="Stop after N rows (default: full file)")
    args = parser.parse_args()

    try:
        replay(args.csv_path, args.rate, args.speed, args.max_rows)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            Bridge.call("inject_stop")
            print("Sent inject_stop() - sketch back to LIVE analogRead mode.")
        except Exception as e:
            print(f"WARNING: failed to send inject_stop: {e}")


if __name__ == "__main__":
    main()
