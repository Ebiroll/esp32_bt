"""Measure this project's test beacon using the merged btle_rx and pyserial."""
import argparse
import os
from pathlib import Path
import subprocess
import threading
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("address", help="Your Grey's BLE advertising address")
    parser.add_argument("output", type=Path, help="New capture directory")
    parser.add_argument("--rx", default="btle_rx")
    args = parser.parse_args()
    args.output.mkdir(mode=0o700)
    ready = threading.Event()
    stop = threading.Event()
    uart = serial.Serial(None, 115200, timeout=0.3, exclusive=True)
    uart.port = args.port
    uart.dtr = uart.rts = False
    uart.open()

    def monitor():
        with (args.output / "clock.log").open("x", buffering=1) as log:
            while not stop.is_set():
                line = uart.readline().decode(errors="replace").strip()
                if line:
                    print(time.time(), line, file=log)
                    if "Advertising start complete status=0" in line:
                        ready.set()

    def select(mask):
        ready.clear()
        uart.write(mask.encode())
        if not ready.wait(5):
            raise TimeoutError(f"Advertising did not restart for mask {mask}")

    thread = threading.Thread(target=monitor)
    thread.start()
    try:
        time.sleep(2)
        for mask in "1247":
            select(mask)
            for channel in (37, 38, 39):
                path = args.output / f"map{mask}-{channel}.log"
                with path.open("x") as out:
                    result = subprocess.run([
                        "timeout", "-k", "2", "-s", "INT", "4", args.rx,
                        "-j", "-Q", "-T", "2", "-F", args.address, "-l", "16",
                        "-g", "8", "-c", str(channel)
                    ], stdout=out)
                if result.returncode != 124:
                    raise RuntimeError(f"Unexpected receiver exit {result.returncode}")
                print(path, flush=True)
    finally:
        try:
            select("1")
        finally:
            stop.set()
            thread.join()
            uart.close()


if __name__ == "__main__":
    os.umask(0o077)
    main()
