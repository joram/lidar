# lidar

Reading a serial lidar from a Raspberry Pi (Raspberry Pi OS Lite 64-bit, headless).

## Setup

From your workstation, with the Pi on the network as `lidar.local`:

```
make setup
```

This installs your SSH key on the Pi (asks for the Pi password once), installs
`git` and `python3-serial`, enables the GPIO UART (`/dev/serial0`) with the
serial console disabled, clones this repo to `~/lidar` on the Pi, and reboots
if the UART wasn't active yet.

Override the target with `make setup PI=user@host`.

## Wiring

| Lidar | Pi            |
|-------|---------------|
| TX    | pin 10 (GPIO15, RX) |
| GND   | pin 6 (GND)   |
| VCC   | per lidar spec (5V pin 2/4) |

Use 3.3V logic on the Pi's RX pin.

`make setup` also installs the `lidar-web` systemd service, so the live display
is at **http://lidar.local:8000/** whenever the Pi is on.

## Usage

```
make update     # git pull on the Pi and restart the web service
make logs       # follow web service logs
make read       # dump 100 raw bytes from /dev/serial0 @ 230400
make capture    # record ~2s of raw bytes into samples/capture.bin
make web-local  # run the display locally, replaying samples/capture.bin
make ssh        # shell on the Pi
```

## Code

- `lidar.py` – LD06/LD19 packet parser: 47-byte packets, CRC8 (poly 0x4D),
  12 points each, grouped into 360° scans by `ScanAssembler`.
- `server.py` – stdlib HTTP server; reads serial (or `--replay FILE`) in a
  thread and pushes each full scan to the browser over Server-Sent Events.
- `static/index.html` – canvas top-down view: range rings, points coloured by
  intensity, scroll to zoom, drag to pan.
