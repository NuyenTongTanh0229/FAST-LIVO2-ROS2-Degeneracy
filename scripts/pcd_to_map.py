#!/usr/bin/env python3
"""Convert a FAST-LIVO2 PCD map into a 2D occupancy map (map.pgm + map.yaml) for Nav2.

The PCD is in the SLAM frame `camera_init`, which is gravity aligned (gravity_align_en: true),
so z is "up" and x/y lie in the horizontal plane.

For every grid cell:
  - occupied (black)  : at least --min-pts points between ground+min_h and ground+max_h
  - free (white)      : has ground points but no obstacle points
  - unknown (gray)    : nothing observed

Only needs numpy. Supports PCD files saved with PCL writeBinary / ASCII (not binary_compressed).

Example:
  python3 scripts/pcd_to_map.py Log/PCD/all_downsampled_points.pcd -o maps/math_hard
"""
import argparse
import os
import sys

import numpy as np

PCD_TYPES = {
    ("F", 4): np.float32, ("F", 8): np.float64,
    ("U", 1): np.uint8, ("U", 2): np.uint16, ("U", 4): np.uint32,
    ("I", 1): np.int8, ("I", 2): np.int16, ("I", 4): np.int32,
}


def read_pcd_xyz(path):
    with open(path, "rb") as f:
        header = {}
        while True:
            line = f.readline()
            if not line:
                sys.exit(f"Bad PCD header in {path}")
            line = line.decode("ascii", errors="ignore").strip()
            if not line or line.startswith("#"):
                continue
            key, *vals = line.split()
            header[key.upper()] = vals
            if key.upper() == "DATA":
                break
        data_start = f.tell()

    fields = header["FIELDS"]
    sizes = [int(s) for s in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
    n_points = int(header["POINTS"][0])
    fmt = header["DATA"][0].lower()

    if fmt == "binary":
        dtype = np.dtype([
            (name, PCD_TYPES[(t, s)]) if c == 1 else (name, PCD_TYPES[(t, s)], (c,))
            for name, s, t, c in zip(fields, sizes, types, counts)
        ])
        arr = np.fromfile(path, dtype=dtype, count=n_points, offset=data_start)
        xyz = np.stack([arr["x"], arr["y"], arr["z"]], axis=1).astype(np.float64)
    elif fmt == "ascii":
        cols = [fields.index(k) for k in ("x", "y", "z")]
        with open(path, "rb") as f:
            f.seek(data_start)
            xyz = np.loadtxt(f, usecols=cols, max_rows=n_points, ndmin=2)
    else:
        sys.exit(f"PCD format '{fmt}' not supported (use binary or ascii)")

    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    return xyz


def estimate_ground_z(z, bin_size=0.05):
    """Ground = most populated height bin in the lower part of the cloud."""
    lo, hi = np.percentile(z, 1), np.percentile(z, 50)
    hist, edges = np.histogram(z[(z >= lo) & (z <= hi)], bins=max(1, int((hi - lo) / bin_size)))
    i = int(np.argmax(hist))
    return 0.5 * (edges[i] + edges[i + 1])


def fit_ground_plane(xyz, cell=1.0, iters=8, inlier=0.3):
    """Fit z = a*x + b*y + c to the ground.

    The SLAM frame can be slightly tilted (gravity estimated while the sensor was moving),
    so a single ground height is not enough. Ground candidates = the lowest point of every
    `cell` x `cell` column; the plane is refined by iteratively keeping inliers.
    """
    ix = np.floor(xyz[:, 0] / cell).astype(np.int64)
    iy = np.floor(xyz[:, 1] / cell).astype(np.int64)
    key = (ix - ix.min()) * (iy.max() - iy.min() + 1) + (iy - iy.min())
    order = np.lexsort((xyz[:, 2], key))
    first = order[np.r_[True, np.diff(key[order]) != 0]]   # lowest point per column
    cand = xyz[first]

    # start from the dominant low height, then refine the plane
    z0 = estimate_ground_z(xyz[:, 2])
    mask = np.abs(cand[:, 2] - z0) < 1.0
    coef = np.array([0.0, 0.0, z0])
    for _ in range(iters):
        if mask.sum() < 10:
            break
        A = np.c_[cand[mask, 0], cand[mask, 1], np.ones(mask.sum())]
        coef = np.linalg.lstsq(A, cand[mask, 2], rcond=None)[0]
        resid = cand[:, 2] - (coef[0] * cand[:, 0] + coef[1] * cand[:, 1] + coef[2])
        mask = np.abs(resid) < inlier

    # final refinement on all points close to the plane (column minima are biased low)
    resid = xyz[:, 2] - (coef[0] * xyz[:, 0] + coef[1] * xyz[:, 1] + coef[2])
    near = np.flatnonzero(np.abs(resid) < 0.2)
    if len(near) > 10:
        sel = near[np.random.default_rng(0).choice(len(near), min(len(near), 300000), replace=False)]
        A = np.c_[xyz[sel, 0], xyz[sel, 1], np.ones(len(sel))]
        coef = np.linalg.lstsq(A, xyz[sel, 2], rcond=None)[0]
    return coef


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pcd", help="input .pcd (e.g. Log/PCD/all_downsampled_points.pcd)")
    ap.add_argument("-o", "--out", default="map", help="output prefix -> <out>.pgm, <out>.yaml")
    ap.add_argument("--res", type=float, default=0.1, help="cell size in meters (default 0.1)")
    ap.add_argument("--ground-z", type=float, default=None,
                    help="use a flat ground at this height instead of fitting a ground plane")
    ap.add_argument("--ground-tol", type=float, default=0.15, help="+- band around ground counted as floor (m)")
    ap.add_argument("--min-h", type=float, default=0.25, help="obstacle band start above ground (m)")
    ap.add_argument("--max-h", type=float, default=1.6, help="obstacle band end above ground (m), ignores trees/roof")
    ap.add_argument("--min-pts", type=int, default=3, help="points needed to mark a cell occupied")
    ap.add_argument("--pad", type=float, default=2.0, help="border around the map (m)")
    ap.add_argument("--crop-pct", type=float, default=0.5,
                    help="drop this percent of far-away points on each side in x/y (0 = keep all)")
    args = ap.parse_args()

    xyz = read_pcd_xyz(args.pcd)
    print(f"Loaded {len(xyz):,} points from {args.pcd}")
    if len(xyz) == 0:
        sys.exit("No points.")
    if args.crop_pct > 0:
        lo = np.percentile(xyz[:, :2], args.crop_pct, axis=0)
        hi = np.percentile(xyz[:, :2], 100 - args.crop_pct, axis=0)
        xyz = xyz[np.all((xyz[:, :2] >= lo) & (xyz[:, :2] <= hi), axis=1)]

    if args.ground_z is not None:
        a, b, c = 0.0, 0.0, args.ground_z
        print(f"Flat ground at z = {c:.2f} m (from --ground-z)")
    else:
        a, b, c = fit_ground_plane(xyz)
        tilt = np.degrees(np.arctan(np.hypot(a, b)))
        print(f"Ground plane: z = {a:+.4f}*x {b:+.4f}*y {c:+.2f}  (tilt {tilt:.1f} deg). "
              f"SLAM start (0,0,0) is {-c:.2f} m above ground.")
        if tilt > 2.0:
            print("  note: the SLAM frame is tilted w.r.t. gravity; heights are measured from the "
                  "fitted plane, so the map is still correct.")

    # height above the local ground plane
    h = xyz[:, 2] - (a * xyz[:, 0] + b * xyz[:, 1] + c)
    floor = np.abs(h) <= args.ground_tol
    obst = (h >= args.min_h) & (h <= args.max_h)

    xmin, ymin = xyz[:, 0].min() - args.pad, xyz[:, 1].min() - args.pad
    xmax, ymax = xyz[:, 0].max() + args.pad, xyz[:, 1].max() + args.pad
    W = int(np.ceil((xmax - xmin) / args.res))
    H = int(np.ceil((ymax - ymin) / args.res))
    print(f"Map: {W} x {H} cells, {args.res} m/cell, "
          f"x [{xmin:.1f}, {xmax:.1f}], y [{ymin:.1f}, {ymax:.1f}]")

    def to_cells(mask):
        ix = ((xyz[mask, 0] - xmin) / args.res).astype(np.int64)
        iy = ((xyz[mask, 1] - ymin) / args.res).astype(np.int64)
        return np.bincount(iy * W + ix, minlength=W * H).reshape(H, W)

    n_floor = to_cells(floor)
    n_obst = to_cells(obst)

    img = np.full((H, W), 205, np.uint8)       # unknown
    img[n_floor > 0] = 254                      # free
    img[n_obst >= args.min_pts] = 0             # occupied
    img = np.flipud(img)                        # image row 0 = max y

    out_dir = os.path.dirname(os.path.abspath(args.out))
    os.makedirs(out_dir, exist_ok=True)
    pgm = args.out + ".pgm"
    with open(pgm, "wb") as f:
        f.write(f"P5\n{W} {H}\n255\n".encode())
        f.write(img.tobytes())

    with open(args.out + ".yaml", "w") as f:
        f.write(f"image: {os.path.basename(pgm)}\n")
        f.write("mode: trinary\n")
        f.write(f"resolution: {args.res}\n")
        f.write(f"origin: [{xmin:.3f}, {ymin:.3f}, 0.0]\n")
        f.write("negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")

    print(f"free {np.sum(img == 254):,} | occupied {np.sum(img == 0):,} | unknown {np.sum(img == 205):,} cells")
    print(f"Wrote {pgm} and {args.out}.yaml")


if __name__ == "__main__":
    main()
