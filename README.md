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

## Usage

```
make read      # dump 100 raw bytes from /dev/serial0 @ 230400
make update    # git pull on the Pi
make ssh       # shell on the Pi
```
