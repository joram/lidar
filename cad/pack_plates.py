"""Pack the exported STLs onto as few print beds as possible.

Each part is packed by its real top-down footprint, not its bounding box, so
curved and L-shaped parts nest. Rotations are 0/90/180/270 degrees about z.
Writes one .3mf per plate, every part a separate object, ready for Bambu
Studio (or any slicer).

    python3 pack_plates.py                 # needs numpy + scipy
    python3 pack_plates.py --bed 256 --gap 4 --margin 3
"""
import argparse
import io
import random
import zipfile
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_fill_holes
from scipy.signal import correlate

HERE = Path(__file__).parent

# part -> copies (ceiling_plate is only for MOUNT = "ceiling")
QTY = {
    "boom_base": 1, "boom_cap": 1, "orbit_pulley": 1, "orbit_motor_mount": 1,
    "hub": 1, "axle_spacer": 1, "pi_tray": 1, "cw_sleeve": 1, "cw_box": 1,
    "bend_1": 1, "bend_2": 1, "bend_3": 1, "rail_seg": 2, "base_frame": 1,
    "jrail_seg": 2, "jarc_1": 1, "jarc_2": 1, "jarc_3": 1, "jrail_top_bracket": 1,
    "carriage_a": 1, "carriage_b": 1, "slider": 2, "lift_pinion": 1,
    "lidar_mount": 1, "chain_link": 25, "chain_end_fixed": 1, "chain_mount_carriage": 1,
}


# one plate per group, so each plate can be printed in its own colour
GROUPS = [
    ("arm", ["bend_1", "bend_2", "bend_3", "rail_seg"]),
    ("jrail_chain", ["base_frame", "jrail_seg", "jarc_1", "jarc_2", "jarc_3", "jrail_top_bracket",
                     "chain_link", "chain_end_fixed", "chain_mount_carriage"]),
    ("carriage", ["carriage_a", "carriage_b", "slider", "lift_pinion", "lidar_mount"]),
    ("hub_drive", ["hub", "axle_spacer", "orbit_pulley", "orbit_motor_mount", "boom_base", "boom_cap",
                   "pi_tray", "cw_sleeve", "cw_box"]),
]


def load_stl(path):
    data = path.read_bytes()
    if data[:5] == b"solid" and b"facet" in data[:400]:
        v = [l.split()[1:4] for l in data.decode().splitlines() if l.strip().startswith("vertex")]
        tri = np.asarray(v, dtype=float).reshape(-1, 3, 3)
    else:
        n = int.from_bytes(data[80:84], "little")
        rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
        tri = rec["v"].reshape(-1, 3, 3).astype(float)
    return tri


def rot_z(tri, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    out = tri.copy()
    out[..., 0] = c * tri[..., 0] - s * tri[..., 1]
    out[..., 1] = s * tri[..., 0] + c * tri[..., 1]
    return out


def footprint(tri, res, pad):
    """Top-down occupancy of a part (cell centres inside any up/down-facing triangle), padded."""
    xy = tri[..., :2]
    mn = xy.reshape(-1, 2).min(0)
    xy = (xy - mn) / res
    w, h = int(np.ceil(xy[..., 0].max())) + 1, int(np.ceil(xy[..., 1].max())) + 1
    m = np.zeros((h, w), bool)
    a, b, c = xy[:, 0], xy[:, 1], xy[:, 2]
    area = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (b[:, 1] - a[:, 1]) * (c[:, 0] - a[:, 0])
    for i in np.nonzero(np.abs(area) > 1e-6)[0]:
        x0, x1 = int(np.floor(min(a[i, 0], b[i, 0], c[i, 0]))), int(np.ceil(max(a[i, 0], b[i, 0], c[i, 0])))
        y0, y1 = int(np.floor(min(a[i, 1], b[i, 1], c[i, 1]))), int(np.ceil(max(a[i, 1], b[i, 1], c[i, 1])))
        gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        d = area[i]
        l1 = ((b[i, 0] - gx) * (c[i, 1] - gy) - (b[i, 1] - gy) * (c[i, 0] - gx)) / d
        l2 = ((c[i, 0] - gx) * (a[i, 1] - gy) - (c[i, 1] - gy) * (a[i, 0] - gx)) / d
        inside = (l1 >= -0.05) & (l2 >= -0.05) & (1 - l1 - l2 >= -0.05)
        yy, xx = gy[inside].astype(int), gx[inside].astype(int)
        ok = (yy >= 0) & (yy < h) & (xx >= 0) & (xx < w)
        m[yy[ok], xx[ok]] = True
    # never place a part inside another's hole or bore
    m = binary_fill_holes(m)
    # dilate by pad cells (disc)
    p = pad
    out = np.zeros((h + 2 * p, w + 2 * p), bool)
    for dy in range(-p, p + 1):
        for dx in range(-p, p + 1):
            if dx * dx + dy * dy <= p * p:
                out[p + dy:p + dy + h, p + dx:p + dx + w] |= m
    return m, out, mn


def pack(items, n_cells, order, compact):
    plates = []   # each: {"occ": array, "parts": [...]}
    for idx in order:
        it = items[idx]
        placed = False
        for pl in plates + [None]:
            if pl is None:
                pl = {"occ": np.zeros((n_cells, n_cells), bool), "parts": []}
                plates.append(pl)
            best = None
            for k, (raw, dil, mn) in it["rots"].items():
                h, w = dil.shape
                if h > n_cells or w > n_cells:
                    continue
                ov = correlate(pl["occ"].astype(float), dil.astype(float), mode="valid", method="fft")
                ys, xs = np.nonzero(ov < 0.5)
                if len(ys) == 0:
                    continue
                if compact:
                    # smallest bounding box of everything on the plate so far, then bottom-left
                    occ_y, occ_x = pl["bbox"] if pl["parts"] else (0, 0)
                    score = (np.maximum(occ_y, ys + h) * np.maximum(occ_x, xs + w)) * 10**6 + (ys + h) * 1000 + (xs + w)
                else:
                    # bottom-left: lowest top edge, then leftmost
                    score = (ys + h) * 10000 + (xs + w)
                j = int(np.argmin(score))
                cand = (int(score[j]), k, int(ys[j]), int(xs[j]))
                if best is None or cand < best:
                    best = cand
            if best is not None:
                _, k, oy, ox = best
                raw, dil, mn = it["rots"][k]
                pad = (dil.shape[0] - raw.shape[0]) // 2
                pl["occ"][oy + pad:oy + pad + raw.shape[0], ox + pad:ox + pad + raw.shape[1]] |= raw
                pl["parts"].append((idx, k, oy + pad, ox + pad))
                by, bx = pl.get("bbox", (0, 0))
                pl["bbox"] = (max(by, oy + dil.shape[0]), max(bx, ox + dil.shape[1]))
                placed = True
                break
        assert placed, it["name"]
    return plates


def write_3mf(path, objects):
    """objects: list of (name, triangles Nx3x3 already placed)."""
    model = io.StringIO()
    model.write('<?xml version="1.0" encoding="UTF-8"?>\n'
                '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n'
                '<resources>\n')
    for oid, (name, tri) in enumerate(objects, 1):
        v, inv = np.unique(np.round(tri.reshape(-1, 3), 4), axis=0, return_inverse=True)
        t = inv.reshape(-1, 3)
        t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
        model.write(f'<object id="{oid}" name="{name}" type="model"><mesh><vertices>\n')
        model.write("".join(f'<vertex x="{a:.4f}" y="{b:.4f}" z="{c:.4f}"/>\n' for a, b, c in v))
        model.write('</vertices><triangles>\n')
        model.write("".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>\n' for a, b, c in t))
        model.write('</triangles></mesh></object>\n')
    model.write('</resources>\n<build>\n')
    model.write("".join(f'<item objectid="{i}"/>\n' for i in range(1, len(objects) + 1)))
    model.write('</build>\n</model>\n')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml",
                   '<?xml version="1.0" encoding="UTF-8"?>\n'
                   '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
                   '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
                   '<Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>'
                   '</Types>')
        z.writestr("_rels/.rels",
                   '<?xml version="1.0" encoding="UTF-8"?>\n'
                   '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
                   '<Relationship Target="/3D/3dmodel.model" Id="rel0" '
                   'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>')
        z.writestr("3D/3dmodel.model", model.getvalue())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bed", type=float, default=256)
    ap.add_argument("--margin", type=float, default=3, help="clearance from the bed edge")
    ap.add_argument("--gap", type=int, default=4, help="min gap between parts, mm")
    ap.add_argument("--tries", type=int, default=60)
    ap.add_argument("--step", type=int, default=30, help="rotation step, degrees")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--grouped", action="store_true", help="one plate per entry in GROUPS")
    ap.add_argument("--out", default=str(HERE / "plates"))
    ap.add_argument("--exclude", nargs="*", default=[], help="parts to leave out")
    args = ap.parse_args()
    res = 1.0
    usable = args.bed - 2 * args.margin
    n_cells = int(usable / res)

    items = []
    cache = {}
    for name, q in QTY.items():
        if name in args.exclude:
            continue
        tri = load_stl(HERE / "stl" / f"{name}.stl")
        if name not in cache:
            cache[name] = {k: footprint(rot_z(tri, k), res, args.gap) for k in range(0, 360, args.step)}
        for c in range(q):
            items.append({"name": name if q == 1 else f"{name}_{c + 1}", "part": name, "tri": tri, "rots": cache[name]})

    area = np.array([it["rots"][0][0].sum() for it in items])
    rng = random.Random(args.seed)

    def best_pack(idxs):
        base = sorted(idxs, key=lambda i: -area[i])
        best = None
        for t in range(args.tries):
            order = base[:] if t == 0 else sorted(base, key=lambda i: -area[i] * rng.uniform(0.7, 1.3))
            plates = pack(items, n_cells, order, compact=(t % 2 == 1))
            key = (len(plates), plates[-1]["occ"].sum())
            if best is None or key < best[0]:
                best = (key, plates)
            if args.grouped and len(plates) == 1:
                break
        return best[1]

    if args.grouped:
        plates, labels = [], []
        for label, parts in GROUPS:
            idxs = [i for i, it in enumerate(items) if it["part"] in parts]
            got = best_pack(idxs)
            if len(got) > 1:
                print(f"group {label} needs {len(got)} plates")
            plates += got
            labels += [label] * len(got)
    else:
        plates = best_pack(list(range(len(items))))
        labels = [""] * len(plates)

    out = Path(args.out)
    out.mkdir(exist_ok=True)
    for f in out.glob("plate_*.3mf"):
        f.unlink()
    x0 = y0 = args.margin
    for p, pl in enumerate(plates, 1):
        objs = []
        for idx, k, oy, ox in pl["parts"]:
            it = items[idx]
            tri = rot_z(it["tri"], k)
            mn = tri[..., :2].reshape(-1, 2).min(0)
            tri[..., 0] += x0 + ox * res - mn[0]
            tri[..., 1] += y0 + oy * res - mn[1]
            objs.append((it["name"], tri))
        fname = f"plate_{p}" + (f"_{labels[p - 1]}" if labels[p - 1] else "") + ".3mf"
        write_3mf(out / fname, objs)
        fill = 100 * pl["occ"].sum() / (n_cells * n_cells)
        names = {}
        for idx, *_ in pl["parts"]:
            names[items[idx]["part"]] = names.get(items[idx]["part"], 0) + 1
        listing = ", ".join(f"{n}{f' x{c}' if c > 1 else ''}" for n, c in names.items())
        print(f"{fname:26s} {len(pl['parts']):2d} parts  {fill:4.0f}% of bed  {listing}")


if __name__ == "__main__":
    main()
