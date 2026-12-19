#!/usr/bin/env python3
"""Evaluate all 16 MCD VIRAL datasets (FAST-LIO2 vs SAGA-LIO)."""

from __future__ import annotations

import csv
import os
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp


ROOT = Path(os.environ.get("MCD_OUT", Path.home() / "saga_lio_results" / "mcd_viral"))
MANIFEST = Path(os.environ.get("MCD_MANIFEST", Path(__file__).resolve().parent / "datasets.tsv"))
# Optional: metrics of an earlier run, for the old-vs-new comparison table.
OLD_METRICS_CSV = Path(os.environ.get("MCD_OLD_METRICS", "/nonexistent"))
METHODS = (
    ("FAST-LIO2", "odom_poses.txt", "#1f77b4"),
    ("FAST-LIO2 + PGO", "optimized_poses.txt", "#d62728"),
)


def read_manifest() -> list[dict[str, str]]:
    rows = []
    with MANIFEST.open() as stream:
        for line in stream:
            if not line.strip() or line.startswith("#"):
                continue
            parts = line.rstrip("\n").split("\t")
            dataset, prepared_bag, lidar_src, imu_src, imu_topic, gt, repeats = parts
            rows.append({
                "dataset": dataset,
                "prepared_bag": prepared_bag,
                "lidar": lidar_src,
                "imu": imu_src,
                "imu_topic": imu_topic,
                "gt": gt,
                "repeats": repeats,
            })
    return rows


def load_kitti(path: Path) -> tuple[np.ndarray, np.ndarray]:
    values = np.loadtxt(path, dtype=float)
    if values.ndim == 1:
        values = values[None, :]
    if values.shape[1] != 12:
        raise ValueError(f"{path}: expected 12 columns, got {values.shape[1]}")
    transforms = np.tile(np.eye(4), (len(values), 1, 1))
    transforms[:, :3, :] = values.reshape(-1, 3, 4)
    return transforms[:, :3, 3], transforms[:, :3, :3]


def load_gt(path: Path) -> tuple[np.ndarray, np.ndarray, Rotation]:
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    times = np.array([float(r["t"]) for r in rows])
    positions = np.array([[float(r[k]) for k in ("x", "y", "z")] for r in rows])
    quaternions = np.array([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in rows])
    keep = np.r_[True, np.diff(times) > 0]
    return times[keep], positions[keep], Rotation.from_quat(quaternions[keep])


def bag_bounds(path: Path) -> tuple[float, float]:
    info = yaml.safe_load((path / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    start = info["starting_time"]["nanoseconds_since_epoch"] / 1e9
    return start, start + info["duration"]["nanoseconds"] / 1e9


def repeated_gt(row: dict[str, str]) -> tuple[np.ndarray, np.ndarray, Rotation]:
    times, positions, rotations = load_gt(Path(row["gt"]))
    repeats = int(row["repeats"])
    if repeats == 1:
        return times, positions, rotations
    lidar_start, lidar_end = bag_bounds(Path(row["lidar"]))
    imu_start, imu_end = bag_bounds(Path(row["imu"]))
    period = max(lidar_end, imu_end) - min(lidar_start, imu_start) + 0.2
    all_times = np.concatenate([times + i * period for i in range(repeats)])
    all_positions = np.tile(positions, (repeats, 1))
    all_quaternions = np.tile(rotations.as_quat(), (repeats, 1))
    return all_times, all_positions, Rotation.from_quat(all_quaternions)


def interpolate_gt(
    query: np.ndarray, times: np.ndarray, positions: np.ndarray, rotations: Rotation
) -> tuple[np.ndarray, Rotation, np.ndarray]:
    valid = (query >= times[0]) & (query <= times[-1])
    q = query[valid]
    interp_position = np.column_stack([np.interp(q, times, positions[:, i]) for i in range(3)])
    interp_rotation = Slerp(times, rotations)(q)
    return interp_position, interp_rotation, valid


def rigid_align(source: np.ndarray, target: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    source_mean = source.mean(axis=0)
    target_mean = target.mean(axis=0)
    covariance = (source - source_mean).T @ (target - target_mean)
    u, _, vt = np.linalg.svd(covariance)
    rotation = vt.T @ u.T
    if np.linalg.det(rotation) < 0:
        vt[-1] *= -1
        rotation = vt.T @ u.T
    translation = target_mean - rotation @ source_mean
    return rotation, translation


def rmse(values: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(values))))


def aligned_method(
    position: np.ndarray, rotation: np.ndarray, gt_position: np.ndarray, gt_rotation: Rotation
) -> dict[str, object]:
    align_r, align_t = rigid_align(position, gt_position)
    aligned_position = (align_r @ position.T).T + align_t
    aligned_rotation = Rotation.from_matrix(align_r[None, :, :] @ rotation)
    diff = aligned_position - gt_position
    position_error = np.linalg.norm(diff, axis=1)
    xy_error = np.linalg.norm(diff[:, :2], axis=1)
    z_error = np.abs(diff[:, 2])
    angular_error = (gt_rotation.inv() * aligned_rotation).magnitude() * 180.0 / np.pi
    return {
        "position": aligned_position,
        "rotation": aligned_rotation,
        "position_error": position_error,
        "xy_error": xy_error,
        "z_error": z_error,
        "angular_error": angular_error,
        "align_rotation": align_r,
        "align_translation": align_t,
    }


def save_trajectory(path: Path, times: np.ndarray, result: dict[str, object]) -> None:
    position = np.asarray(result["position"])
    quaternion = result["rotation"].as_quat()
    np.savetxt(
        path,
        np.column_stack((times, position, quaternion)),
        fmt="%.9f",
        header="timestamp x y z qx qy qz qw",
        comments="",
    )


def configure_axis(axis, title: str, xlabel: str, ylabel: str) -> None:
    axis.set_title(title)
    axis.set_xlabel(xlabel)
    axis.set_ylabel(ylabel)
    axis.grid(True, alpha=0.3)


def parse_run_meta(source: Path) -> dict[str, str | int]:
    meta: dict[str, str] = {}
    meta_file = source / "run_meta.txt"
    if meta_file.is_file():
        for line in meta_file.read_text().splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                meta[k.strip()] = v.strip()
    loops = int(meta.get("loops_accepted", 0))
    gap_edges = int(meta.get("gap_edges", 0))
    imu_starved = int(meta.get("imu_starved_scans", 0))
    att_str = meta.get("attitude_summary", "")
    att_match = re.search(r"added:\s*(\d+)\s+of\s+(\d+)", att_str)
    att_count = int(att_match.group(1)) if att_match else 0
    att_total = int(att_match.group(2)) if att_match else 0
    return {
        "loops_accepted": loops,
        "attitude_factors": att_count,
        "attitude_total_kf": att_total,
        "gap_edges": gap_edges,
        "imu_starved_scans": imu_starved,
    }


def compute_dataset_stats(manifest: list[dict[str, str]]) -> list[dict[str, object]]:
    out_dir = ROOT / "plots"
    values = []
    for row in manifest:
        name = row["dataset"]
        repeats = int(row["repeats"])
        with Path(row["gt"]).open(newline="") as stream:
            points = list(csv.DictReader(stream))
        timestamps = np.array([float(p["t"]) for p in points])
        positions = np.array([[float(p[a]) for a in "xyz"] for p in points])
        dt = np.diff(timestamps)
        dist = np.linalg.norm(np.diff(positions, axis=0), axis=1)
        valid = np.isfinite(dt) & np.isfinite(dist) & (dt > 0)
        speeds = 3.6 * dist[valid] / dt[valid]
        single_dur = float(timestamps[-1] - timestamps[0])
        if repeats > 1:
            ls, le = bag_bounds(Path(row["lidar"]))
            ims, ime = bag_bounds(Path(row["imu"]))
            rep_period = max(le, ime) - min(ls, ims) + 0.2
        else:
            rep_period = 0.0
        dur = single_dur + (repeats - 1) * rep_period
        rsec = round(dur)
        values.append({
            "dataset": name,
            "imu_topic": row["imu_topic"],
            "repeats": repeats,
            "duration_mm_ss": f"{rsec // 60:02d}:{rsec % 60:02d}",
            "duration_seconds": round(dur, 2),
            "distance_m": round(float(dist[valid].sum()) * repeats, 1),
            "v_max_km_h": round(float(speeds.max()), 2),
            "v_med_km_h": round(float(np.median(speeds)), 2),
            "gt_samples": len(points),
        })

    csv_path = out_dir / "dataset_statistics.csv"
    with csv_path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(values[0]))
        writer.writeheader()
        writer.writerows(values)

    md_lines = [
        "# Thống kê 16 tập MCD VIRAL",
        "",
        "| Dataset | IMU | Số lượt | Thời lượng | Quãng đường (m) | v_max (km/h) | v_med (km/h) |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    for item in values:
        md_lines.append(
            f"| {item['dataset']} | `{item['imu_topic']}` | {item['repeats']} | {item['duration_mm_ss']} | "
            f"{item['distance_m']:,.0f} | {item['v_max_km_h']:.2f} | {item['v_med_km_h']:.2f} |"
        )
    (out_dir / "dataset_statistics.md").write_text("\n".join(md_lines) + "\n")

    headers = ["Dataset", "IMU", "Lượt", "Thời lượng", "Quãng đường (m)", r"$v_{\max}$ (km/h)", r"$v_{\mathrm{med}}$ (km/h)"]
    table_rows = [[
        it["dataset"], it["imu_topic"].strip("/").split("/")[0].upper(), str(it["repeats"]),
        it["duration_mm_ss"], f"{it['distance_m']:,.0f}", f"{it['v_max_km_h']:.2f}", f"{it['v_med_km_h']:.2f}",
    ] for it in values]
    render_booktabs_table(
        headers, table_rows,
        [0.21, 0.11, 0.08, 0.14, 0.18, 0.14, 0.14],
        out_dir / "dataset_statistics.png", out_dir / "dataset_statistics.pdf",
        figsize=(12.5, 7.2), fontsize=10.5,
    )
    return values


def render_booktabs_table(
    headers: list[str],
    rows: list[list[str]],
    col_widths: list[float],
    png_path: Path,
    pdf_path: Path,
    figsize: tuple[float, float] = (14.5, 7.8),
    fontsize: float = 9.5,
) -> None:
    fig, axis = plt.subplots(figsize=figsize, constrained_layout=True)
    axis.axis("off")
    table = axis.table(
        cellText=rows, colLabels=headers, cellLoc="center", colLoc="center",
        loc="center", colWidths=col_widths,
    )
    table.auto_set_font_size(False)
    table.set_fontsize(fontsize)
    table.scale(1.0, 1.65)
    for (r, c), cell in table.get_celld().items():
        cell.set_edgecolor("none")
        cell.set_facecolor("white")
        if r == 0 or r == len(rows):
            cell.set_text_props(weight="bold" if r == 0 else "normal")
        if c == 0:
            cell.set_text_props(ha="left")
    fig.canvas.draw()
    renderer = fig.canvas.get_renderer()
    header = table[0, 0].get_window_extent(renderer)
    bottom = table[len(rows), 0].get_window_extent(renderer)
    right = table[0, len(headers) - 1].get_window_extent(renderer)
    inv = axis.transAxes.inverted()
    x_left, y_top = inv.transform((header.x0, header.y1))
    x_right, y_hdr_bot = inv.transform((right.x1, header.y0))
    _, y_bot = inv.transform((bottom.x0, bottom.y0))
    for y, lw in ((y_top, 1.4), (y_hdr_bot, 0.8), (y_bot, 1.4)):
        axis.plot([x_left, x_right], [y, y], color="black", linewidth=lw,
                  transform=axis.transAxes, clip_on=False)
    fig.savefig(png_path, dpi=300, bbox_inches="tight")
    fig.savefig(pdf_path, bbox_inches="tight")
    plt.close(fig)


def evaluate_dataset(row: dict[str, str]) -> list[dict[str, object]]:
    name = row["dataset"]
    source = ROOT / "results" / name
    output = ROOT / "plots" / name
    output.mkdir(parents=True, exist_ok=True)

    times = np.loadtxt(source / "times.txt", dtype=float)
    gt_times, gt_positions_full, gt_rotations_full = repeated_gt(row)
    gt_positions, gt_rotations, valid = interpolate_gt(times, gt_times, gt_positions_full, gt_rotations_full)
    eval_times = times[valid]
    if len(eval_times) < 20:
        raise ValueError(f"{name}: only {len(eval_times)} timestamp matches")

    run_meta = parse_run_meta(source)
    results: dict[str, dict[str, object]] = {}
    summary: list[dict[str, object]] = []
    for label, filename, color in METHODS:
        positions, rotations = load_kitti(source / filename)
        if len(positions) != len(times):
            raise ValueError(f"{name}: {filename} has {len(positions)} rows, times has {len(times)}")
        result = aligned_method(positions[valid], rotations[valid], gt_positions, gt_rotations)
        results[label] = result
        pe = np.asarray(result["position_error"])
        xye = np.asarray(result["xy_error"])
        ze = np.asarray(result["z_error"])
        ae = np.asarray(result["angular_error"])
        summary.append({
            "dataset": name,
            "repeats": int(row["repeats"]),
            "method": label,
            "samples": len(eval_times),
            "position_rmse_3d_m": rmse(pe),
            "position_rmse_xy_m": rmse(xye),
            "position_rmse_z_m": rmse(ze),
            "position_mean_m": float(pe.mean()),
            "position_max_m": float(pe.max()),
            "angular_rmse_deg": rmse(ae),
            "angular_mean_deg": float(ae.mean()),
            "angular_max_deg": float(ae.max()),
            "loops_accepted": run_meta["loops_accepted"],
            "attitude_factors": run_meta["attitude_factors"],
            "gap_edges": run_meta["gap_edges"],
            "imu_starved_scans": run_meta["imu_starved_scans"],
        })
        slug = "fastlio2" if label == "FAST-LIO2" else "fastlio2_pgo"
        save_trajectory(output / f"{slug}_aligned.tum", eval_times, result)

    elapsed = eval_times - eval_times[0]
    colors = {label: color for label, _, color in METHODS}

    # 1. path_xy.png
    fig, axis = plt.subplots(figsize=(8, 7), constrained_layout=True)
    axis.plot(gt_positions[:, 0], gt_positions[:, 1], "k-", lw=2, label="Ground truth")
    for label, result in results.items():
        pos = np.asarray(result["position"])
        axis.plot(pos[:, 0], pos[:, 1], color=colors[label], lw=1.2, label=label)
    configure_axis(axis, f"Quỹ đạo XY – {name}", "X (m)", "Y (m)")
    axis.axis("equal")
    axis.legend()
    fig.savefig(output / "path_xy.png", dpi=300)
    plt.close(fig)

    # 2. path_3d.png
    fig = plt.figure(figsize=(9, 7), constrained_layout=True)
    axis = fig.add_subplot(111, projection="3d")
    axis.plot(*gt_positions.T, "k-", lw=2, label="Ground truth")
    for label, result in results.items():
        pos = np.asarray(result["position"])
        axis.plot(*pos.T, color=colors[label], lw=1, label=label)
    axis.set(title=f"Quỹ đạo 3D – {name}", xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)")
    axis.legend()
    fig.savefig(output / "path_3d.png", dpi=300)
    plt.close(fig)

    # 3. axes_xyz.png
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True, constrained_layout=True)
    for i, (axis, component) in enumerate(zip(axes, "XYZ")):
        axis.plot(elapsed, gt_positions[:, i], "k-", lw=2, label="Ground truth")
        for label, result in results.items():
            axis.plot(elapsed, np.asarray(result["position"])[:, i], color=colors[label], lw=1, label=label)
        axis.set_ylabel(f"{component} (m)")
        axis.grid(True, alpha=0.3)
    axes[0].set_title(f"Các trục vị trí – {name}")
    axes[-1].set_xlabel("Thời gian (s)")
    axes[0].legend(ncol=3, fontsize=8)
    fig.savefig(output / "axes_xyz.png", dpi=300)
    plt.close(fig)

    # 4. angles_rpy.png
    gt_rpy = np.unwrap(gt_rotations.as_euler("xyz"), axis=0) * 180.0 / np.pi
    fig, axes = plt.subplots(3, 1, figsize=(10, 9), sharex=True, constrained_layout=True)
    for i, (axis, component) in enumerate(zip(axes, ("Roll", "Pitch", "Yaw"))):
        axis.plot(elapsed, gt_rpy[:, i], "k-", lw=2, label="Ground truth")
        for label, result in results.items():
            rpy = np.unwrap(result["rotation"].as_euler("xyz"), axis=0) * 180.0 / np.pi
            axis.plot(elapsed, rpy[:, i], color=colors[label], lw=1, label=label)
        axis.set_ylabel(f"{component} (°)")
        axis.grid(True, alpha=0.3)
    axes[0].set_title(f"Góc Euler – {name}")
    axes[-1].set_xlabel("Thời gian (s)")
    axes[0].legend(ncol=3, fontsize=8)
    fig.savefig(output / "angles_rpy.png", dpi=300)
    plt.close(fig)

    # 5. position_error.png
    fig, axis = plt.subplots(figsize=(10, 5), constrained_layout=True)
    for label, result in results.items():
        axis.plot(elapsed, result["position_error"], color=colors[label], lw=1, label=label)
    configure_axis(axis, f"Sai số vị trí tuyệt đối 3D – {name}", "Thời gian (s)", "Sai số (m)")
    axis.legend()
    fig.savefig(output / "position_error.png", dpi=300)
    plt.close(fig)

    # 6. angular_error.png
    fig, axis = plt.subplots(figsize=(10, 5), constrained_layout=True)
    for label, result in results.items():
        axis.plot(elapsed, result["angular_error"], color=colors[label], lw=1, label=label)
    configure_axis(axis, f"Sai số góc 3D – {name}", "Thời gian (s)", "Sai số góc (°)")
    axis.legend()
    fig.savefig(output / "angular_error.png", dpi=300)
    plt.close(fig)

    with (output / "metrics.json").open("w") as stream:
        json.dump(summary, stream, indent=2, ensure_ascii=False)
    return summary


def plot_summary(metrics: list[dict[str, object]]) -> None:
    datasets = list(dict.fromkeys(str(row["dataset"]) for row in metrics))
    lookup = {(str(row["dataset"]), str(row["method"])): row for row in metrics}
    x = np.arange(len(datasets))
    width = 0.38

    for key, ylabel, filename, title in (
        ("position_rmse_3d_m", "RMSE vị trí 3D (m)", "summary_position_rmse.png",
         "So sánh RMSE vị trí 3D trên 16 tập MCD VIRAL (FAST-LIO2 vs SAGA-LIO)"),
        ("angular_rmse_deg", "RMSE góc 3D (°)", "summary_angular_rmse.png",
         "So sánh RMSE góc 3D trên 16 tập MCD VIRAL (FAST-LIO2 vs SAGA-LIO)"),
    ):
        fig, axis = plt.subplots(figsize=(15.5, 6.2), constrained_layout=True)
        for offset, (label, _, color) in zip((-width / 2, width / 2), METHODS):
            values = [float(lookup[(d, label)][key]) for d in datasets]
            bars = axis.bar(x + offset, values, width, label=label, color=color)
            for b, v in zip(bars, values):
                axis.text(b.get_x() + b.get_width() / 2, v, f"{v:.2f}",
                          ha="center", va="bottom", fontsize=7.2, rotation=90)
        axis.set_xticks(x, datasets, rotation=35, ha="right")
        axis.set_ylabel(ylabel)
        axis.set_title(title)
        axis.grid(True, axis="y", alpha=0.3)
        axis.set_ylim(top=axis.get_ylim()[1] * 1.15)
        axis.legend()
        fig.savefig(ROOT / "plots" / filename, dpi=300)
        plt.close(fig)

    # Separate XY and Z RMSE summary
    fig, axes = plt.subplots(2, 1, figsize=(15.5, 9.2), sharex=True, constrained_layout=True)
    for ax, key, ylabel, ttl in (
        (axes[0], "position_rmse_xy_m", "RMSE XY (m)", "So sánh RMSE mặt phẳng ngang XY trên 16 tập MCD VIRAL"),
        (axes[1], "position_rmse_z_m", "RMSE Z (m)", "So sánh RMSE phương đứng Z trên 16 tập MCD VIRAL"),
    ):
        for offset, (label, _, color) in zip((-width / 2, width / 2), METHODS):
            values = [float(lookup[(d, label)][key]) for d in datasets]
            bars = ax.bar(x + offset, values, width, label=label, color=color)
            for b, v in zip(bars, values):
                ax.text(b.get_x() + b.get_width() / 2, v, f"{v:.2f}",
                        ha="center", va="bottom", fontsize=7.0, rotation=90)
        ax.set_ylabel(ylabel)
        ax.set_title(ttl)
        ax.grid(True, axis="y", alpha=0.3)
        ax.set_ylim(top=ax.get_ylim()[1] * 1.15)
        ax.legend()
    axes[1].set_xticks(x, datasets, rotation=35, ha="right")
    fig.savefig(ROOT / "plots" / "summary_xy_z_rmse.png", dpi=300)
    plt.close(fig)


def load_old_metrics() -> dict[tuple[str, str], dict[str, float]]:
    if not OLD_METRICS_CSV.is_file():
        return {}
    old: dict[tuple[str, str], dict[str, float]] = {}
    with OLD_METRICS_CSV.open(newline="") as stream:
        for r in csv.DictReader(stream):
            old[(r["dataset"], r["method"])] = {
                "pos": float(r["position_rmse_m"]),
                "ang": float(r["angular_rmse_deg"]),
            }
    return old


def write_summary_table_and_report(
    manifest: list[dict[str, str]],
    stats: list[dict[str, object]],
    metrics: list[dict[str, object]],
) -> None:
    datasets = list(dict.fromkeys(str(r["dataset"]) for r in metrics))
    lookup = {(str(r["dataset"]), str(r["method"])): r for r in metrics}
    old = load_old_metrics()

    # Build summary table image/pdf
    headers = [
        "Dataset", "Lượt", "LIO 3D\n(m)", "PGO 3D\n(m)", "LIO XY\n(m)", "PGO XY\n(m)",
        "LIO Z\n(m)", "PGO Z\n(m)", "LIO Góc\n(°)", "PGO Góc\n(°)", "Loops"
    ]
    trows = []
    lio_3ds, pgo_3ds, lio_xys, pgo_xys, lio_zs, pgo_zs, lio_as, pgo_as = ([] for _ in range(8))
    for d in datasets:
        l = lookup[(d, "FAST-LIO2")]
        p = lookup[(d, "FAST-LIO2 + PGO")]
        lio_3ds.append(float(l["position_rmse_3d_m"])); pgo_3ds.append(float(p["position_rmse_3d_m"]))
        lio_xys.append(float(l["position_rmse_xy_m"])); pgo_xys.append(float(p["position_rmse_xy_m"]))
        lio_zs.append(float(l["position_rmse_z_m"])); pgo_zs.append(float(p["position_rmse_z_m"]))
        lio_as.append(float(l["angular_rmse_deg"])); pgo_as.append(float(p["angular_rmse_deg"]))
        trows.append([
            d, str(l["repeats"]),
            f"{l['position_rmse_3d_m']:.3f}", f"{p['position_rmse_3d_m']:.3f}",
            f"{l['position_rmse_xy_m']:.3f}", f"{p['position_rmse_xy_m']:.3f}",
            f"{l['position_rmse_z_m']:.3f}", f"{p['position_rmse_z_m']:.3f}",
            f"{l['angular_rmse_deg']:.2f}", f"{p['angular_rmse_deg']:.2f}",
            str(p["loops_accepted"]),
        ])
    trows.append([
        "Trung bình (16)", "–",
        f"{np.mean(lio_3ds):.3f}", f"{np.mean(pgo_3ds):.3f}",
        f"{np.mean(lio_xys):.3f}", f"{np.mean(pgo_xys):.3f}",
        f"{np.mean(lio_zs):.3f}", f"{np.mean(pgo_zs):.3f}",
        f"{np.mean(lio_as):.2f}", f"{np.mean(pgo_as):.2f}",
        "–",
    ])
    render_booktabs_table(
        headers, trows,
        [0.16, 0.05, 0.08, 0.08, 0.08, 0.08, 0.08, 0.08, 0.09, 0.09, 0.07],
        ROOT / "plots/summary_table.png", ROOT / "plots/summary_table.pdf",
        figsize=(15.5, 8.2), fontsize=9.2,
    )

    # REPORT.md
    lines = [
        "# Kết quả đánh giá 16 tập MCD VIRAL (FAST-LIO2 vs SAGA-LIO)",
        "",
        "## 1. Cấu hình thực nghiệm",
        "",
        "- **FAST-LIO2 (`fastlio_mapping_queued`)**: dùng đúng file cấu hình Livox Mid-70 + VectorNav `fast_lio/config/mcd_viral_mid70.yaml` (`lidar_type: 1`, `lid_topic: /livox/lidar`, `point_filter_num: 3`, `filter_size_surf/map: 0.5`, extrinsic Mid-70 ↔ IMU), override `common.imu_topic` (`/vn100/imu` hoặc `/vn200/imu`), `pcd_save.pcd_save_en:=false`, `common.mp_proc_num:=4`, `common.processing_thread:=true`, `common.imu_queue_depth:=200000`, `degeneracy.log_path`.",
        "- **SAGA-LIO (`scan_context_pgo_tuned`)**: dùng nền cấu hình `vlp_xsens_queue.yaml` (`loop_refine=true` ICP 2 tầng điểm–mặt phẳng voxel 0.2 m, `loop_yaw_init=true`, `loop_gate_updated=true`, `loop_gate_first=true`, `loop_max_odom_distance=100.0`, nhiễu riêng từng trục `odom trans 1e-4 / rot 1e-6`, `loop xy/yaw 0.1 / rp 0.1 / z 1.0`, `odom_gap_step=3.0`, `odom_lost_step=50.0`), kèm override cho MCD VIRAL: `attitude_sigma_deg=0.0` và `loop_kernel=cauchy`, `loop_cauchy_c=3.0`.",
        "- **Phát lại bag**: ROS domain 48, `rate=0.7`, kèm `mcd_qos_overrides.yaml` (queue IMU depth 8000, LiDAR depth 200). 5 tập TUHH phát 2 vòng liên tục (`repeats=2`); 11 tập NTU/KTH phát 1 vòng (`repeats=1`).",
        "- **Đánh giá**: căn chỉnh cứng SE(3) Umeyama không scale theo timestamp nội suy GT (cùng quy ước `evaluate.py`).",
        "",
        "## 2. Thống kê 16 tập dữ liệu",
        "",
        "| Dataset | IMU | Số lượt | Thời lượng | Quãng đường (m) | v_max (km/h) | v_med (km/h) |",
        "|---|---|---:|---:|---:|---:|---:|",
    ]
    for it in stats:
        lines.append(
            f"| {it['dataset']} | `{it['imu_topic']}` | {it['repeats']} | {it['duration_mm_ss']} | "
            f"{it['distance_m']:,.0f} | {it['v_max_km_h']:.2f} | {it['v_med_km_h']:.2f} |"
        )

    lines += [
        "",
        "## 3. Bảng tổng hợp RMSE trên 16 tập MCD VIRAL (SAGA-LIO)",
        "",
        "| Dataset | Lượt | LIO 3D (m) | PGO 3D (m) | Δ3D (%) | LIO XY (m) | PGO XY (m) | LIO Z (m) | PGO Z (m) | LIO Góc (°) | PGO Góc (°) | Loop | Attitude | Gap | IMU <30 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for d in datasets:
        l = lookup[(d, "FAST-LIO2")]
        p = lookup[(d, "FAST-LIO2 + PGO")]
        l3, p3 = float(l["position_rmse_3d_m"]), float(p["position_rmse_3d_m"])
        imp = (l3 - p3) / l3 * 100.0 if l3 > 0 else 0.0
        lines.append(
            f"| {d} | {l['repeats']} | {l3:.3f} | {p3:.3f} | {imp:+.1f}% | "
            f"{l['position_rmse_xy_m']:.3f} | {p['position_rmse_xy_m']:.3f} | "
            f"{l['position_rmse_z_m']:.3f} | {p['position_rmse_z_m']:.3f} | "
            f"{l['angular_rmse_deg']:.2f} | {p['angular_rmse_deg']:.2f} | "
            f"{p['loops_accepted']} | {p['attitude_factors']} | {p['gap_edges']} | {p['imu_starved_scans']} |"
        )

    imp_all = (np.mean(lio_3ds) - np.mean(pgo_3ds)) / np.mean(lio_3ds) * 100.0
    lines.append(
        f"| **Trung bình (16 tập)** | – | **{np.mean(lio_3ds):.3f}** | **{np.mean(pgo_3ds):.3f}** | **{imp_all:+.1f}%** | "
        f"**{np.mean(lio_xys):.3f}** | **{np.mean(pgo_xys):.3f}** | "
        f"**{np.mean(lio_zs):.3f}** | **{np.mean(pgo_zs):.3f}** | "
        f"**{np.mean(lio_as):.2f}** | **{np.mean(pgo_as):.2f}** | – | – | – | – |"
    )

    common13 = [d for d in datasets if (d, "FAST-LIO2 + PGO") in old]
    if common13:
        c_lio = [float(lookup[(d, "FAST-LIO2")]["position_rmse_3d_m"]) for d in common13]
        c_pgo = [float(lookup[(d, "FAST-LIO2 + PGO")]["position_rmse_3d_m"]) for d in common13]
        c_old_lio = [old[(d, "FAST-LIO2")]["pos"] for d in common13]
        c_old_pgo = [old[(d, "FAST-LIO2 + PGO")]["pos"] for d in common13]
        c_imp = (np.mean(c_lio) - np.mean(c_pgo)) / np.mean(c_lio) * 100.0
        lines.append(
            f"| **Trung bình (13 tập chung)** | – | **{np.mean(c_lio):.3f}** | **{np.mean(c_pgo):.3f}** | **{c_imp:+.1f}%** | – | – | – | – | – | – | – | – | – | – |"
        )
        lines += [
            "",
            "## 4. Đối chiếu cấu hình trước vs SAGA-LIO trên 13 tập chung",
            "",
            "| Dataset | LIO cũ (m) | PGO cũ (m) | LIO mới (m) | SAGA-LIO (m) | Góc PGO cũ (°) | Góc SAGA-LIO (°) |",
            "|---|---:|---:|---:|---:|---:|---:|",
        ]
        for d in common13:
            ol = old[(d, "FAST-LIO2")]
            op = old[(d, "FAST-LIO2 + PGO")]
            nl = lookup[(d, "FAST-LIO2")]
            np_ = lookup[(d, "FAST-LIO2 + PGO")]
            lines.append(
                f"| {d} | {ol['pos']:.3f} | {op['pos']:.3f} | "
                f"{nl['position_rmse_3d_m']:.3f} | {np_['position_rmse_3d_m']:.3f} | "
                f"{op['ang']:.2f} | {np_['angular_rmse_deg']:.2f} |"
            )
        lines.append(
            f"| **Trung bình (13 tập)** | **{np.mean(c_old_lio):.3f}** | **{np.mean(c_old_pgo):.3f}** | "
            f"**{np.mean(c_lio):.3f}** | **{np.mean(c_pgo):.3f}** | – | – |"
        )

    lines += [
        "",
        "## 5. Lưu ý dữ liệu & hiện trạng",
        "",
        "- Ba tập bổ sung trong bộ 16 chuỗi: `ntu_day_10`, `ntu_night_08`, `kth_night_04`.",
        "- Các file đồ thị từng tập nằm trong `plots/<dataset>/` (`path_xy.png`, `path_3d.png`, `axes_xyz.png`, `angles_rpy.png`, `position_error.png`, `angular_error.png`).",
    ]
    (ROOT / "REPORT.md").write_text("\n".join(lines) + "\n")


def main() -> None:
    manifest = read_manifest()
    stats = compute_dataset_stats(manifest)
    metrics: list[dict[str, object]] = []
    failures: list[dict[str, str]] = []
    for row in manifest:
        name = row["dataset"]
        required = [ROOT / "results" / name / item for item in ("times.txt", "odom_poses.txt", "optimized_poses.txt")]
        if not all(p.is_file() and p.stat().st_size > 0 for p in required):
            failures.append({"dataset": name, "reason": "missing trajectory output"})
            continue
        try:
            metrics.extend(evaluate_dataset(row))
            print(f"evaluated={name}", flush=True)
        except Exception as exc:
            failures.append({"dataset": name, "reason": str(exc)})
            print(f"failed={name}: {exc}", flush=True)

    fields = [
        "dataset", "repeats", "method", "samples",
        "position_rmse_3d_m", "position_rmse_xy_m", "position_rmse_z_m",
        "position_mean_m", "position_max_m",
        "angular_rmse_deg", "angular_mean_deg", "angular_max_deg",
        "loops_accepted", "attitude_factors", "gap_edges", "imu_starved_scans",
    ]
    with (ROOT / "plots/metrics_summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(metrics)
    (ROOT / "plots/failures.json").write_text(json.dumps(failures, indent=2, ensure_ascii=False))
    if metrics:
        plot_summary(metrics)
        write_summary_table_and_report(manifest, stats, metrics)
    print(f"methods={len(metrics)} failures={len(failures)}")


if __name__ == "__main__":
    main()
