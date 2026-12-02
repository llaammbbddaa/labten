#!/usr/bin/env python3
"""Log Lab 10 at 115200 8N1. Open the logger before resetting the PIC."""
import argparse
import csv
import sys
import threading
import time

import serial


def run(port, filename):
    stop = threading.Event()
    heartbeat_on = threading.Event()
    heartbeat_on.set()
    lock = threading.Lock()
    with serial.Serial(port, 115200, timeout=0.1, write_timeout=0.5) as link, open(
        filename, "w", newline="", encoding="utf-8"
    ) as output:
        def send(data):
            with lock:
                if not stop.is_set():
                    link.write(data)

        def heartbeat():
            while not stop.is_set():
                if heartbeat_on.is_set():
                    send(b"H")
                stop.wait(0.25)

        def keyboard():
            commands = {"x": b"X", "z": b"Z", "?": b"?", "w": b"W"}
            for entry in sys.stdin:
                key = entry.strip().lower()
                if key == "p":
                    heartbeat_on.clear()
                    print("# heartbeat PAUSED", flush=True)
                elif key == "r":
                    heartbeat_on.set()
                    print("# heartbeat RESUMED", flush=True)
                elif key == "q":
                    stop.set()
                    break
                elif key in commands:
                    send(commands[key])
                    print(f"# sent {commands[key].decode()}", flush=True)

        writer = csv.writer(output, quoting=csv.QUOTE_MINIMAL)
        writer.writerow(("pc_s", "pic_line"))
        start = time.monotonic()
        hb = threading.Thread(target=heartbeat, daemon=True)
        hb.start()
        threading.Thread(target=keyboard, daemon=True).start()
        pending = bytearray()
        try:
            while not stop.is_set():
                pending.extend(link.read(link.in_waiting or 1))
                while b"\n" in pending:
                    raw, _, pending = pending.partition(b"\n")
                    text = raw.decode("ascii", "replace").strip()
                    if text:
                        stamp = f"{time.monotonic() - start:.3f}"
                        print(stamp, text, flush=True)
                        writer.writerow((stamp, text))
                        output.flush()
        finally:
            stop.set()
            hb.join()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("output_csv")
    args = parser.parse_args()
    try:
        run(args.port, args.output_csv)
    except KeyboardInterrupt:
        pass
