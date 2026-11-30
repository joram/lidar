#!/usr/bin/env python3
"""Dump raw bytes from the lidar on the Pi's GPIO UART."""
import argparse

import serial


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", default="/dev/serial0")
    p.add_argument("--baud", type=int, default=230400)
    p.add_argument("--count", type=int, default=100, help="bytes to read")
    args = p.parse_args()

    with serial.Serial(args.port, args.baud, timeout=2) as port:
        data = port.read(args.count)
    if not data:
        print(f"no data on {args.port} @ {args.baud} (check wiring: lidar TX -> Pi pin 10, shared GND)")
    else:
        print(data.hex(" "))


if __name__ == "__main__":
    main()
