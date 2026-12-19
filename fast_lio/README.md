# fast_lio

FAST-LIO2 (W. Xu, Y. Cai, D. He, J. Lin, F. Zhang, *FAST-LIO2: Fast Direct LiDAR-Inertial Odometry*, IEEE T-RO 2022),
from [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO), ROS 2 port. GPL-2.0, see [LICENSE](LICENSE).

In SAGA-LIO this package provides the FAST-LIO2 library sources, messages and sensor configurations. The node that is
actually run is `fast_lio_queued` (same algorithm, deeper input queues and a separate processing thread so that no IMU
sample is dropped).

Configurations used in SAGA-LIO:

| File | Sensor set |
|---|---|
| `config/velodyne_corrected_time.yaml` | Velodyne VLP-16 + Xsens MTi-G-700 (campus rig) |
| `config/mcd_viral_mid70.yaml` | Livox Mid-70 + VectorNav VN-100/VN-200 (MCD VIRAL) |

The other files are the upstream examples (Avia, Horizon, Mid-360, Ouster, Velodyne).
