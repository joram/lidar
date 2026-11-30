"""Print each STL's bounding box and fail if any part exceeds the print bed."""
import argparse
import struct
import sys


def vertices(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        for line in data.decode().splitlines():
            parts = line.split()
            if parts and parts[0] == "vertex":
                yield tuple(map(float, parts[1:4]))
    else:  # binary STL
        n = struct.unpack_from("<I", data, 80)[0]
        for i in range(n):
            v = struct.unpack_from("<9f", data, 84 + 50 * i + 12)
            yield v[0:3]
            yield v[3:6]
            yield v[6:9]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bed", type=float, default=256)
    ap.add_argument("stl", nargs="+")
    args = ap.parse_args()
    bad = 0
    for path in args.stl:
        vs = list(vertices(path))
        lo = [min(v[i] for v in vs) for i in range(3)]
        hi = [max(v[i] for v in vs) for i in range(3)]
        size = [h - l for h, l in zip(hi, lo)]
        ok = all(s <= args.bed for s in size) and lo[2] > -0.05
        bad += not ok
        print(f"{'ok ' if ok else 'BAD'} {path:24s} {size[0]:6.1f} x {size[1]:6.1f} x {size[2]:6.1f}  zmin {lo[2]:6.2f}")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
