#!/usr/bin/env python3
"""Score a pgo_lab output (or any SC-PGO result dir) against RTK, like the reports:
export_evo_tum.py (lever arm, skip-start of the report table) + evo_ape -a (3D and XY).
Also returns Z RMSE after the 3D alignment. RTK is used only here, for scoring.

  python3 eval_lab.py DATASET OUTDIR [--no-skip]
"""
import argparse
import os
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

S = Path(__file__).resolve().parent  # export_evo_tum.py lives next to this file
BAGS = Path(os.environ.get("SAGA_BAGS", Path.home() / "saga_data" / "bags"))  # folder with the RTK CSV files
RES = Path(os.environ.get("SAGA_RESULTS", Path.home() / "saga_lio_results"))
A5 = (0.0, 0.16, 0.30)
XL = (0.123, 0.023, 0.30)  # A5 in the corrected-extrinsic body frame (estimate)
DATASETS = {
    "vlp_rtk_03": dict(result="vlp_rtk_03_P2_newpgo", rtk="vlp_rtk_03_gt_fixed.csv", lever=(0.09, 0.22, 0.0), skip=0),
    "toaA5_ThuVien": dict(result="toaA5_ThuVien_P2_newpgo", rtk="toaA5_ThuVien_gt.csv", lever=A5, skip=30),
    "khoadien_B3": dict(result="khoadien_B3", rtk="khoadien_B3_gt_no_wrongfix.csv", lever=A5, skip=0),
    "vongvongtruong": dict(result="vongvongtruong", rtk="vongvongtruong_gt.csv", lever=A5, skip=36),
    "sauthuvien": dict(result="sauthuvien", rtk="sauthuvien_gt.csv", lever=A5, skip=0),
    "sauthuvien2": dict(result="sauthuvien2", rtk="sauthuvien2_gt.csv", lever=A5, skip=0),
    "ut2": dict(result="ut2", rtk="ut2_gt.csv", lever=A5, skip=0),
    # Sequences using rotated IMU-to-antenna lever arm matching the calibrated extrinsic_R frame.
    "vlp_R2": dict(bag="vlp_rtk_03", result="vlp_rtk_03_20261126_R2_extrR", rtk="vlp_rtk_03_gt_fixed.csv",
                   lever=(0.238, -0.001, 0.0), skip=0),
    "toaA5_X": dict(bag="toaA5_ThuVien", result="toaA5_ThuVien_20261126_extrR", rtk="toaA5_ThuVien_gt.csv", lever=(0.138, 0.018, 0.30), skip=30),
    "khoadien_X": dict(bag="khoadien_B3", result="khoadien_B3_20261126_extrR", rtk="khoadien_B3_gt_no_wrongfix.csv", lever=XL, skip=0),
    "vongvong_X": dict(bag="vongvongtruong", result="vongvongtruong_20261126_extrR", rtk="vongvongtruong_gt.csv", lever=XL, skip=36),
    "sauthuvien_X": dict(bag="sauthuvien", result="sauthuvien_20261126_extrR", rtk="sauthuvien_gt.csv", lever=XL, skip=0),
    "sauthuvien2_X": dict(bag="sauthuvien2", result="sauthuvien2_20261126_extrR", rtk="sauthuvien2_gt.csv", lever=XL, skip=0),
    "sauthuvien_R5": dict(bag="sauthuvien", result="sauthuvien_20261126_R5final", rtk="sauthuvien_gt.csv", lever=XL, skip=0),
    "ut2_X": dict(bag="ut2", result="ut2_20261126_extrR", rtk="ut2_gt.csv", lever=XL, skip=0),
}


def read_tum(p):
    return np.loadtxt(p)[:, 1:4]


def umeyama(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    H = (src - mu_s).T @ (dst - mu_d)
    U, _, Vt = np.linalg.svd(H)
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ D @ U.T
    return R, mu_d - R @ mu_s


def evo(gt, est, extra=()):
    txt = subprocess.run(["evo_ape", "tum", str(gt), str(est), "-a", *extra],
                         capture_output=True, text=True).stdout
    m = re.search(r"rmse\s+([\d.]+)", txt)
    return float(m.group(1)) if m else float("nan")


def score(dataset, outdir, skip=None):
    d = DATASETS[dataset]
    sk = d["skip"] if skip is None else skip
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run([sys.executable, str(S / "export_evo_tum.py"), "--result-dir", str(outdir),
                        "--rtk", str(BAGS / d["rtk"]), "--out-dir", tmp, "--lever-arm",
                        *map(str, d["lever"]), "--skip-start", str(sk)], check=True, capture_output=True)
        r = {}
        gt = read_tum(Path(tmp) / "gt.tum")
        for e in ("lio", "pgo"):
            f = Path(tmp) / f"{e}.tum"
            r[e + "_3d"] = evo(Path(tmp) / "gt.tum", f)
            r[e + "_xy"] = evo(Path(tmp) / "gt.tum", f, ("--project_to_plane", "xy"))
            est = read_tum(f)
            R, t = umeyama(est, gt)
            err = est @ R.T + t - gt
            r[e + "_z"] = float(np.sqrt(np.mean(err[:, 2] ** 2)))
        r["n_epochs"] = len(gt)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dataset")
    ap.add_argument("outdir")
    ap.add_argument("--skip", type=float)
    a = ap.parse_args()
    print(json.dumps(score(a.dataset, a.outdir, a.skip)))


if __name__ == "__main__":
    main()
