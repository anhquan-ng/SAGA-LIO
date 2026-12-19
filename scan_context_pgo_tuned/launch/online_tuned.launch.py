"""SAGA-LIO: live (or bag-replay) mapping with a Velodyne VLP-16 and an Xsens MTi-G-700.

Starts four nodes:
  * velodyne_time_normalizer  - per-point timestamps for the VLP-16 driver output
  * laser_mapping             - FAST-LIO2 front-end (queued variant, no dropped IMU samples)
  * scan_context_pgo          - SAGA-LIO back-end (Scan Context + ICP loops, iSAM2 pose graph)
  * rviz2                     - optional visualisation

All parameters live in the two YAML files (final configuration of the thesis):
  fast_lio/config/velodyne_corrected_time.yaml
  scan_context_pgo_tuned/config/vlp_xsens_queue.yaml
The FAST-LIO2 overrides below keep every point (0.2 m voxels) and run point matching on 4 threads.

Example:
  ros2 launch scan_context_pgo_tuned online_tuned.launch.py save_directory:=$HOME/saga_lio_results/run01
"""

import os
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

FAST_LIO_SHARE = Path(get_package_share_directory("fast_lio"))
PGO_SHARE = Path(get_package_share_directory("scan_context_pgo_tuned"))

FAST_LIO_OVERRIDES = {
    "point_filter_num": 1,
    "filter_size_surf": 0.2,
    "filter_size_map": 0.2,
    "common.mp_proc_num": 4,
    "common.time_offset_lidar_to_imu": 0.0,
    "common.processing_thread": True,
    "common.imu_queue_depth": 200000,
}


def make_save_directory(context):
    # FAST-LIO2 opens <save_directory>/degeneracy.txt at start-up, so the folder must exist first.
    os.makedirs(LaunchConfiguration("save_directory").perform(context), exist_ok=True)
    return []


def generate_launch_description():
    default_results = Path.home() / "saga_lio_results" / datetime.now().strftime("saga_lio_%Y%m%d_%H%M%S")
    rviz = LaunchConfiguration("rviz")
    save_directory = LaunchConfiguration("save_directory")

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="Start RViz2"),
        DeclareLaunchArgument("save_directory", default_value=str(default_results),
                              description="Folder for poses, loops and the optimised map"),
        OpaqueFunction(function=make_save_directory),
        Node(
            package="scan_context_pgo_tuned",
            executable="normalize_velodyne_time.py",
            name="velodyne_time_normalizer",
            output="screen",
        ),
        Node(
            package="fast_lio_queued",
            executable="fastlio_mapping_queued",
            name="laser_mapping",
            parameters=[
                str(FAST_LIO_SHARE / "config" / "velodyne_corrected_time.yaml"),
                FAST_LIO_OVERRIDES,
                {"degeneracy.log_path": PathJoinSubstitution([save_directory, "degeneracy.txt"])},
            ],
            output="screen",
        ),
        Node(
            package="scan_context_pgo_tuned",
            executable="scan_context_pgo_tuned",
            name="scan_context_pgo",
            parameters=[str(PGO_SHARE / "config" / "vlp_xsens_queue.yaml"),
                        {"save_directory": save_directory}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="saga_lio_rviz",
            arguments=["-d", str(PGO_SHARE / "rviz" / "all_topics.rviz")],
            condition=IfCondition(rviz),
            output="screen",
        ),
    ])
