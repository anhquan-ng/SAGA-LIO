#!/usr/bin/env python3
"""Write TUM files for evo: RTK ground truth and the LIO / PGO trajectories of a run,
the estimates interpolated to the RTK timestamps (positions linear, orientation SLERP),
so evo associates every RTK epoch exactly (RTK is ~1 Hz, keyframes ~0.6 s apart).

Optional lever arm: the estimate is moved to the antenna, p + R * lever_arm (IMU frame).
Optional --skip-start S: drop the first S s after the first RTK epoch.
RTK orientation is identity (RTK has none); use evo_ape's translation part (default).

  python3 export_evo_tum.py --result-dir RUN --rtk RTK.csv --out-dir OUT [--lever-arm x y z]
  evo_ape tum OUT/gt.tum OUT/pgo.tum -a          # SE(3) Umeyama alignment, no scale
  evo_ape tum OUT/gt.tum OUT/pgo.tum --align_origin
"""
import argparse
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def load(path):
    p = np.loadtxt(path).reshape(-1, 3, 4)
    return p[:, :, 3], Rotation.from_matrix(p[:, :, :3])


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--result-dir", required=True)
    ap.add_argument("--rtk", required=True)
    ap.add_argument("--out-dir", required=True)
    ap.add_argument("--lever-arm", type=float, nargs=3, default=[0.0, 0.0, 0.0])
    ap.add_argument("--skip-start", type=float, default=0.0)
    ap.add_argument("--max-gap", type=float, default=2.0, help="no interpolation across longer keyframe gaps (s)")
    a = ap.parse_args()
    run, out = Path(a.result_dir), Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    times = np.array([float(x) for x in (run / "times.txt").read_text().split()])
    g = np.loadtxt(a.rtk, delimiter=",", skiprows=1)
    rt, rp = g[:, 1], g[:, 2:5]
    keep = (rt >= times[0]) & (rt <= times[-1]) & (rt >= rt[0] + a.skip_start)
    idx = np.searchsorted(times, rt, side="right") - 1
    idx = np.clip(idx, 0, len(times) - 2)
    keep &= (times[idx + 1] - times[idx]) <= a.max_gap
    rt, rp = rt[keep], rp[keep]
    np.savetxt(out / "gt.tum", np.column_stack([rt, rp, np.tile([0, 0, 0, 1.0], (len(rt), 1))]),
               fmt="%.9f")
    for name, f in (("lio", "odom_poses.txt"), ("pgo", "optimized_poses.txt")):
        pos, rot = load(run / f)
        r = Slerp(times, rot)(rt)
        p = np.column_stack([np.interp(rt, times, pos[:, k]) for k in range(3)])
        p = p + r.apply(np.asarray(a.lever_arm))
        np.savetxt(out / f"{name}.tum", np.column_stack([rt, p, r.as_quat()]), fmt="%.9f")
    print(f"{len(rt)} RTK epochs -> {out}/gt.tum, lio.tum, pgo.tum")


if __name__ == "__main__":
    main()
