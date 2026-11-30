"""Parser for LDRobot LD06 / LD19 / STL-19P lidar packets.

Packet layout (47 bytes, little-endian):
    0     header      0x54
    1     ver_len     0x2C  (12 points per packet)
    2-3   speed       deg/s
    4-5   start_angle 0.01 deg
    6-41  12 x (distance mm: u16, intensity: u8)
    42-43 end_angle   0.01 deg
    44-45 timestamp   ms (wraps at 30000)
    46    crc8        over bytes 0..45, poly 0x4D
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field

HEADER = 0x54
VER_LEN = 0x2C
POINTS_PER_PACKET = 12
PACKET_LEN = 47


def _make_crc_table(poly: int = 0x4D) -> list[int]:
    table = []
    for byte in range(256):
        crc = byte
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table.append(crc)
    return table


_CRC_TABLE = _make_crc_table()


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = _CRC_TABLE[crc ^ b]
    return crc


@dataclass
class Point:
    angle: float      # degrees, 0..360
    distance: int     # mm, 0 = no return
    intensity: int    # 0..255


@dataclass
class Packet:
    speed: int        # deg/s
    start_angle: float
    end_angle: float
    timestamp: int    # ms
    points: list[Point]


def parse_packet(buf: bytes) -> Packet:
    """Parse one 47-byte packet. Raises ValueError on bad header or CRC."""
    if len(buf) != PACKET_LEN or buf[0] != HEADER or buf[1] != VER_LEN:
        raise ValueError("bad header")
    if crc8(buf[:-1]) != buf[-1]:
        raise ValueError("bad crc")

    speed, start = struct.unpack_from("<HH", buf, 2)
    end, ts = struct.unpack_from("<HH", buf, 42)

    span = (end - start) % 36000
    step = span / (POINTS_PER_PACKET - 1)
    points = []
    for i in range(POINTS_PER_PACKET):
        dist, inten = struct.unpack_from("<HB", buf, 6 + 3 * i)
        angle = ((start + step * i) % 36000) / 100.0
        points.append(Point(angle, dist, inten))
    return Packet(speed, start / 100.0, end / 100.0, ts, points)


@dataclass
class Parser:
    """Incremental stream parser: feed() bytes, get back valid packets."""
    buf: bytearray = field(default_factory=bytearray)
    good: int = 0
    bad: int = 0

    def feed(self, data: bytes) -> list[Packet]:
        self.buf += data
        out = []
        while True:
            i = self.buf.find(bytes((HEADER, VER_LEN)))
            if i < 0:
                # keep a trailing 0x54 in case its partner byte is next
                del self.buf[: max(0, len(self.buf) - 1)]
                return out
            if i:
                del self.buf[:i]
            if len(self.buf) < PACKET_LEN:
                return out
            try:
                out.append(parse_packet(bytes(self.buf[:PACKET_LEN])))
                self.good += 1
                del self.buf[:PACKET_LEN]
            except ValueError:
                # false sync: skip this header byte and search again
                self.bad += 1
                del self.buf[:1]


@dataclass
class ScanAssembler:
    """Groups packets into full 360-degree scans."""
    points: list[Point] = field(default_factory=list)
    last_start: float | None = None
    speed: int = 0

    def add(self, pkt: Packet) -> list[Point] | None:
        """Add a packet; returns the completed scan when one rotation ends."""
        done = None
        if self.last_start is not None and pkt.start_angle < self.last_start:
            done, self.points = self.points, []
        self.last_start = pkt.start_angle
        self.speed = pkt.speed
        self.points.extend(pkt.points)
        return done
