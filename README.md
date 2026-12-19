<div align="center">

# SAGA-LIO

### Scan-context And Gravity-Anchored LiDAR–Inertial Odometry

**A robust pose-graph back-end that removes the accumulated drift of FAST-LIO2**

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/22.04/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)](https://en.cppreference.com/w/cpp/17)
[![GTSAM](https://img.shields.io/badge/GTSAM-4.1-2E7D32)](https://gtsam.org/)
[![License: GPL v2](https://img.shields.io/badge/License-GPLv2-blue.svg)](LICENSE)

[English](README.md) · [Tiếng Việt](README.vi.md) · [Thesis (PDF, Vietnamese)](docs/thesis/SAGA-LIO_thesis_vi.pdf)

<img src="docs/images/traj_ut2.png" width="46%" alt="ut2: FAST-LIO2 vs SAGA-LIO vs RTK"/>
<img src="docs/images/map_topdown.jpg" width="49%" alt="Point-cloud map of a campus sequence"/>

*Left: a 1.9 km campus route. FAST-LIO2 drifts 8.88 m (ATE); SAGA-LIO stays at 0.21 m against an RTK reference.
Right: point-cloud map of a campus sequence.*

</div>

---

## Overview

LiDAR–inertial odometry such as [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) is fast and locally accurate,
but as a filter it cannot correct the drift it accumulates when the robot comes back to a place it has already seen.
**SAGA-LIO** adds a global pose-graph back-end to FAST-LIO2:

* keyframes from FAST-LIO2 are linked by **odometry factors** with a per-axis noise model;
* revisits are detected with **Scan Context** and measured with a **two-stage ICP**;
* the roll/pitch of every keyframe is **anchored to gravity** with the AHRS of the IMU;
* loop factors use the **Dynamic Covariance Scaling (DCS)** robust kernel, and odometry jumps are absorbed by
  **loose edges**, so that a few wrong or inconsistent loops cannot bend the map;
* the whole trajectory is optimised incrementally with **iSAM2** (GTSAM) and published in real time.

The front-end algorithm of FAST-LIO2 is unchanged; SAGA-LIO only changes how its output is used.
RTK-GNSS is used **only as ground truth** for evaluation and is never fed into the estimator.

## Highlights

| | FAST-LIO2 | **SAGA-LIO** |
|---|---:|---:|
| Mean 3D ATE, 7 self-recorded campus sequences (0.4–1.9 km) | 1.791 m | **0.149 m** |
| Long routes (sauthuvien, sauthuvien2, ut2) | 1.1 – 8.9 m | **≈ 0.21 m** |
| Sequences where SAGA-LIO is better or equal | – | **7 / 7** |
| MCD VIRAL public dataset (16 sequences), better or equal | – | **14 / 16** |

---

## Contents

1. [Method](#method)
2. [Hardware platform](#hardware-platform)
3. [Results](#results)
4. [Installation](#installation)
5. [Usage](#usage)
6. [Key parameters](#key-parameters)
7. [Repository layout](#repository-layout)
8. [Limitations](#limitations)
9. [Citation](#citation) · [Acknowledgements](#acknowledgements) · [License](#license)

---

## Method

```mermaid
flowchart LR
    subgraph Sensors
        L[Velodyne VLP-16<br/>10 Hz]
        I[Xsens MTi-G-700<br/>IMU 400 Hz + AHRS]
    end
    subgraph Front-end
        N[Per-point time<br/>normaliser]
        F[FAST-LIO2<br/>iterated EKF]
    end
    subgraph SAGA-LIO back-end
        K[Keyframe<br/>selection]
        S[Scan Context<br/>+ drift-aware gate]
        C[Two-stage ICP<br/>yaw-initialised]
        G[(Pose graph<br/>iSAM2)]
    end
    L --> N --> F
    I --> F
    F -- odometry + body scans --> K
    K --> S --> C -- loop factor, DCS --> G
    K -- odometry factor, per-axis noise --> G
    I -- roll / pitch --> A[Gravity factor] --> G
    G --> O[Optimised trajectory<br/>and global map]
```

### Factor graph

The graph contains four kinds of factors:

| Factor | Measurement | Noise / kernel |
|---|---|---|
| Prior | first keyframe | tight |
| Odometry | relative pose from FAST-LIO2 between keyframes | per-axis: z and roll/pitch follow LIO, x, y, yaw can be corrected |
| Loop closure | relative pose from two-stage ICP | per-axis, **DCS** robust kernel (Φ = 1) |
| Gravity | "up" direction of the AHRS in the body frame | σ = 3°, unary on every keyframe |

### Improvements over the original Scan Context PGO

| # | Improvement | Why it matters |
|---|---|---|
| 1 | **Drift-aware odometry gate** (100 m instead of 20 m) | A true revisit is only a candidate if the gate is larger than the drift already accumulated. |
| 2 | **Two-stage ICP** (point-to-point, then point-to-plane on 0.2 m voxels) | More accurate relative-pose measurement for each loop. |
| 3 | **Per-axis noise model** + gain analysis | Loops correct x, y, yaw; z and roll/pitch are left to the IMU-aided odometry. |
| 4 | **Re-tuned variance set** | Trust odometry over short distances; each loop pulls gently. |
| 5 | **Gate on optimised poses**, applied before candidate ranking | Keeps the gate meaningful after the graph has already been corrected. |
| 6 | **ICP initialised with the Scan Context yaw** | Converges on revisits in the opposite direction. |
| 7 | **Gravity-direction factor** from the AHRS | Bounds long-term tilt drift at every keyframe. |
| 8 | **Loose odometry edges** at LIO jumps (> 3 m) and graph freeze if LIO diverges (> 50 m) | A data gap or LIO failure cannot tear the graph. |
| 9 | **DCS robust kernel** for loop factors | Late, inconsistent loops are down-weighted instead of bending the map. |

The derivations (observability, gain of a loop per axis, DCS weight) are in Chapters 2–3 of the
[thesis](docs/thesis/SAGA-LIO_thesis_vi.pdf).

---

## Hardware platform

The system was developed and evaluated on a push-cart mapping rig built on a wheelchair frame. It carries a 3D LiDAR,
a GNSS/INS-grade IMU, an RTK-GNSS rover antenna on a mast and the on-board laptop. A second RTK receiver on a tripod
serves as the base station. All data were recorded on the campus of Ho Chi Minh City University of Technology.

<table align="center">
  <tr>
    <td align="center"><img src="docs/images/rig.jpg" height="420" alt="SAGA-LIO mapping rig"/></td>
    <td align="center"><img src="docs/images/rtk_base.jpg" height="420" alt="RTK base station"/></td>
  </tr>
  <tr>
    <td align="center"><sub><b>Mapping rig.</b> Velodyne VLP-16 on the top plate, RTK rover antenna on the mast,<br/>laptop on the tray running SAGA-LIO live.</sub></td>
    <td align="center"><sub><b>RTK base station</b> on a tripod at a fixed point on campus,<br/>with an external antenna for the correction link.</sub></td>
  </tr>
</table>

| Component | Model | Role in SAGA-LIO | Interface / rate |
|---|---|---|---|
| 3D LiDAR | **Velodyne VLP-16 (Puck)** — 16 channels, 360° × 30° field of view, up to 100 m range | Scans for FAST-LIO2 and for Scan Context / ICP loop closure | Ethernet, 10 Hz, `/velodyne_points` |
| IMU / AHRS | **Xsens MTi-G-700** GNSS/INS | Inertial propagation in FAST-LIO2; AHRS roll/pitch for the gravity factor | USB, 400 Hz, `/imu/data` |
| RTK-GNSS | **Trimble** receiver, base–rover RTK | **Ground truth only** (never fed to the estimator) | Serial NMEA (GGA/GST), 1 Hz |
| Computer | Laptop, 16 cores, 15 GB RAM, Ubuntu 22.04, ROS 2 Humble | Runs all nodes on board in real time | – |
| Platform | Push cart on a wheelchair frame | Campus-scale data collection, 0.4–1.9 km per sequence | Pushed by hand, walking speed |

```mermaid
flowchart LR
    V[Velodyne VLP-16] -- Ethernet --> PC
    X[Xsens MTi-G-700] -- USB --> PC
    R[Trimble RTK rover] -- serial NMEA --> PC
    B[RTK base station] -. corrections .-> R
    PC[Laptop<br/>ROS 2 Humble] --> BAG[(rosbag2)]
    PC --> RUN[SAGA-LIO<br/>live]
```

Recorded topics: `/velodyne_packets`, `/velodyne_points`, `/imu/data`, `/tf_static`, `/fix`, `/nmea_sentence`.
The recording and RTK helpers are in [`tools/recording`](tools/recording).

---

## Results

### Self-recorded campus sequences

Absolute trajectory error (ATE, m) after SE(3) Umeyama alignment to RTK-Fixed epochs. FAST-LIO2 and SAGA-LIO come
from the **same** replay of each bag, with **one** configuration for all sequences.

| Sequence | Length | FAST-LIO2 3D | **SAGA-LIO 3D** | SAGA-LIO XY | SAGA-LIO z |
|---|---:|---:|---:|---:|---:|
| vlp_rtk_03 | 536 m | 0.426 | **0.082** | 0.064 | 0.051 |
| toaA5_ThuVien | 399 m | 0.035 | 0.037 | 0.029 | 0.024 |
| khoadien_B3 | 801 m | 0.131 | 0.135 | 0.073 | 0.114 |
| vongvongtruong | 778 m | 0.177 | **0.151** | 0.093 | 0.119 |
| sauthuvien | 1686 m | 1.098 | **0.212** | 0.161 | 0.137 |
| sauthuvien2 | 1811 m | 1.792 | **0.219** | 0.174 | 0.132 |
| ut2 | 1941 m | 8.878 | **0.210** | 0.155 | 0.142 |
| **Mean** | | **1.791** | **0.149** | 0.107 | 0.103 |

Differences of 2–4 mm (toaA5_ThuVien, khoadien_B3) are below the accuracy of the RTK reference (about 1–2 cm) and are
treated as equivalent.

<p align="center">
  <img src="docs/images/traj_vlp_rtk_03.png" width="48%" alt="vlp_rtk_03"/>
  <img src="docs/images/traj_ut2.png" width="48%" alt="ut2"/>
</p>

**Step-by-step contribution** (mean 3D ATE over the 7 sequences; "sim" = offline re-optimisation of the same
keyframes and loops with the same GTSAM code):

| Configuration | Source | Mean ATE (m) |
|---|---|---:|
| FAST-LIO2 | C++ | 1.791 |
| (a) PGO with improvements 1–4 | sim | 0.222 |
| (b) + gravity factor, σ = 3° | sim | 0.304\* |
| (c) + improvements 5, 6, 8; Cauchy kernel | C++ | 0.152 |
| (d) + DCS kernel (**final**) | C++ | **0.149** |

\* 6 sequences; on the same 6, (a) gives 0.252. The gravity factor alone hurt one sequence with a 16 s data gap,
which improvement 8 then fixed (1.90 → 0.21 m).

### MCD VIRAL public dataset

16 sequences of [MCD VIRAL](https://mcdviral.github.io/) (Livox Mid-70 + VectorNav IMU, survey-grade ground truth).

| Group | Sequences | FAST-LIO2 3D | **SAGA-LIO 3D** |
|---|---:|---:|---:|
| NTU (ATV, 11–20 km/h) | 5 | 0.753 | 0.771 |
| KTH (handheld) | 6 | 0.941 | **0.850** |
| TUHH (handheld, two passes) | 5 | 22.827 | **2.591** |
| All | 16 | 7.722 | **1.369** |

<p align="center"><img src="docs/images/mcd_xy_z_rmse.png" width="90%" alt="MCD VIRAL XY and z RMSE"/></p>

Read these numbers with the following in mind:

* Two parameters differ from the campus configuration: the gravity factor is **off** (the VN-100 AHRS frame does not
  coincide with the body frame) and loops use a **Cauchy** kernel (c = 3). DCS ignores the first loop when the drift
  is already tens of metres.
* SAGA-LIO is better or equal on 14 of 16 sequences and **worse on two** (ntu_night_08 +11 cm, kth_day_09 +5 cm).
* The TUHH sequences were replayed **twice in a row**, so the second pass revisits identical scans. They show that the
  back-end can pull back a trajectory that drifted tens of metres; they are not typical revisit accuracy.

Per-sequence numbers: [`results/mcd_viral_metrics.csv`](results/mcd_viral_metrics.csv) ·
details: [`results/README.md`](results/README.md).

---

## Installation

Tested on **Ubuntu 22.04 + ROS 2 Humble**.

### Dependencies

```bash
# ROS 2 Humble (desktop) is assumed to be installed.
sudo apt install ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge \
                 ros-humble-tf2-geometry-msgs libeigen3-dev libpcl-dev libopencv-dev

# GTSAM 4.1 (borglab PPA)
sudo add-apt-repository ppa:borglab/gtsam-release-4.1
sudo apt install libgtsam-dev libgtsam-unstable-dev

# Sensor drivers (only for live use)
sudo apt install ros-humble-velodyne
#   Xsens MTi: xsens_mti_ros2_driver (Movella), built in its own workspace

# Evaluation tools
pip install evo numpy scipy matplotlib pyyaml
```

FAST-LIO2 also needs [**livox_ros_driver2**](https://github.com/Livox-SDK/livox_ros_driver2) for its message types,
even when only a Velodyne is used. Build it once and source it before building SAGA-LIO.

### Build

```bash
mkdir -p ~/saga_ws/src && cd ~/saga_ws/src
git clone https://github.com/anhquan-ng/SAGA-LIO.git
cd ~/saga_ws
source /opt/ros/humble/setup.bash
source ~/ws_livox/install/setup.bash          # livox_ros_driver2
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Packages built: `fast_lio`, `fast_lio_queued`, `scan_context_pgo_tuned`.

---

## Usage

### Live, on the rig

```bash
# terminal 1: sensors
ros2 launch velodyne velodyne-all-nodes-VLP16-launch.py
ros2 run xsens_mti_ros2_driver xsens_mti_node            # publishes /imu/data at 400 Hz

# terminal 2: SAGA-LIO
ros2 launch scan_context_pgo_tuned online_tuned.launch.py \
    save_directory:=$HOME/saga_lio_results/run01           # rviz:=false to run headless
```

### Replay a recorded bag

```bash
export SAGA_WS=~/saga_ws LIVOX_WS=~/ws_livox
tools/replay/replay_lio_pgo.sh  <bag_dir> \
    $SAGA_WS/install/fast_lio/share/fast_lio/config/velodyne_corrected_time.yaml \
    $HOME/saga_lio_results/replay01  42  \
    -p point_filter_num:=1 -p filter_size_surf:=0.2 -p filter_size_map:=0.2
```

The script runs the normaliser, FAST-LIO2 and the back-end in their own ROS domain, plays the bag, waits until
FAST-LIO2 has drained its queue, then stops every node cleanly. `PLAY_RATE=0.7` plays slower.

### Outputs (`save_directory`)

| File | Content |
|---|---|
| `optimized_poses.txt` | SAGA-LIO trajectory, one keyframe per line (KITTI 3×4) |
| `odom_poses.txt` | FAST-LIO2 trajectory at the same keyframes |
| `times.txt` | keyframe timestamps |
| `loops.txt` | accepted loop closures |
| `optimized_map.pcd` | global map rebuilt from optimised poses |
| `Scans/` | body-frame keyframe scans |
| `degeneracy.txt` | per-scan diagnostics of FAST-LIO2 |

### Evaluate against RTK

```bash
python3 tools/recording/rtk_to_csv.py --bag <bag_dir> --output rtk_gt.csv   # RTK-Fixed epochs only (quality 4)
python3 tools/evaluation/export_evo_tum.py --result-dir <save_directory> --rtk rtk_gt.csv --out-dir tum/
evo_ape tum tum/gt.tum tum/pgo.tum -a        # SAGA-LIO
evo_ape tum tum/gt.tum tum/lio.tum -a        # FAST-LIO2
```

### MCD VIRAL

See [`tools/mcd_viral`](tools/mcd_viral): `prepare_bag.py` merges the Mid-70 and IMU bags, `run_one_mcd.sh` runs one
sequence, `evaluate_all.py` produces the tables and figures above.

---

## Key parameters

`scan_context_pgo_tuned/config/vlp_xsens_queue.yaml`

| Parameter | Value | Meaning |
|---|---:|---|
| `keyframe_meter_gap` / `keyframe_deg_gap` | 0.5 m / 5° | keyframe spacing |
| `sc_dist_thres` | 0.30 | Scan Context distance threshold |
| `loop_max_odom_distance` | 100 m | drift-aware candidate gate |
| `loop_fitness_thres` | 0.20 | ICP fitness gate |
| `loop_refine`, `loop_refine_voxel` | true, 0.2 m | two-stage ICP |
| `odom_translation_variance` / `odom_rotation_variance` | 1e-4 / 1e-6 | odometry noise |
| `loop_noise_score` / `loop_z_variance` / `loop_roll_pitch_variance` | 0.1 / 1.0 / 0.1 | per-axis loop noise |
| `loop_kernel`, `loop_cauchy_c` | `dcs`, 1.0 | robust kernel for loops (`cauchy` also available) |
| `attitude_sigma_deg` | 3.0 | gravity factor (0 disables it) |
| `odom_gap_step` / `odom_lost_step` | 3 m / 50 m | loose edge / graph freeze thresholds |

---

## Repository layout

```
SAGA-LIO/
├── fast_lio/                  FAST-LIO2 library, messages and sensor configs (HKU-MARS, GPL-2.0)
├── fast_lio_queued/           FAST-LIO2 node with deep input queues and a processing thread (no dropped IMU)
├── scan_context_pgo_tuned/    SAGA-LIO back-end: Scan Context, two-stage ICP, iSAM2 graph, launch, RViz
│   ├── config/vlp_xsens_queue.yaml
│   ├── launch/online_tuned.launch.py
│   └── scripts/normalize_velodyne_time.py
├── tools/
│   ├── recording/             RTK NMEA node and RTK-to-CSV converter
│   ├── replay/                bag replay through the full pipeline
│   ├── evaluation/            TUM export and ATE scoring
│   └── mcd_viral/             MCD VIRAL preparation, batch run and evaluation
├── results/                   result tables
└── docs/                      figures and the thesis (Vietnamese)
```

---

## Limitations

* Back-end parameters were selected on the same campus sequences that are reported, so those numbers are optimistic;
  new recordings run with the unchanged configuration are the fairer test.
* Loops barely correct z by design; a slow vertical drift at the start of two long sequences is not removed.
* FAST-LIO2 replays are not bit-for-bit repeatable (multi-threading); each number is one run.
* No single loop kernel is best on both datasets: DCS (Φ = 1) is safest on the campus data, Cauchy (c = 3) is needed
  on MCD VIRAL where the drift before the first loop is tens of metres.
* The gravity factor assumes that the AHRS frame coincides with the body frame.
* The final configuration has been evaluated by replaying recorded bags; it has not yet been run live on the rig.

---

## Citation

If you use SAGA-LIO, please cite **Duc-Anh-Quan Nguyen et al. (2026)**:

```bibtex
@misc{nguyen2026sagalio,
  author       = {Nguyen, Duc-Anh-Quan and Ho, Van-Phong and Nguyen, Anh-Huy and Nguyen, Vinh-Hao},
  title        = {{SAGA-LIO}: Scan-Context and Gravity-Anchored {LiDAR}--Inertial Odometry for Long-Horizon Drift Reduction},
  howpublished = {Ho Chi Minh City University of Technology (HCMUT), VNU-HCM},
  year         = {2026},
  url          = {https://anhquan-ng.github.io/saga-lio-page/}
}
```

## Acknowledgements

SAGA-LIO builds on the work of others:

* [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) — W. Xu, Y. Cai, D. He, J. Lin, F. Zhang, *IEEE T-RO* 2022.
* [Scan Context](https://github.com/gisbi-kim/scancontext) and [SC-A-LOAM](https://github.com/gisbi-kim/SC-A-LOAM) — G. Kim, A. Kim, *IROS* 2018.
* [GTSAM / iSAM2](https://gtsam.org/) — M. Kaess et al., *IJRR* 2012; F. Dellaert et al.
* Dynamic Covariance Scaling — P. Agarwal et al., *ICRA* 2013.
* [MCD dataset](https://mcdviral.github.io/) — T.-M. Nguyen et al., *CVPR* 2024.

This work was carried out by Duc-Anh-Quan Nguyen, Van-Phong Ho, Anh-Huy Nguyen, and Vinh-Hao Nguyen at the Faculty of Electrical and Electronics Engineering, Ho Chi Minh City University of Technology (HCMUT), VNU-HCM.

## License

SAGA-LIO is released under the **GNU General Public License v2.0** ([LICENSE](LICENSE)), the license of FAST-LIO2 on
which it builds. Third-party headers keep their own licenses (Scan Context and nanoflann adaptor: BSD).
