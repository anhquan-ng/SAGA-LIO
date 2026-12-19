# Tools

| Folder | Script | Purpose |
|---|---|---|
| `recording/` | `rtk_nmea_node.py` | Read NMEA from a serial RTK receiver, publish `/fix` and `/nmea_sentence` (read-only, sends nothing to the receiver). |
| | `rtk_to_csv.py` | Convert RTK (live or from a bag) to a local ENU CSV; keeps RTK-Fixed epochs by default. |
| `replay/` | `replay_lio_pgo.sh` | Replay a bag through the normaliser, FAST-LIO2 and the SAGA-LIO back-end in an isolated ROS domain. |
| | `replay_qos_overrides.yaml` | Deep player queues so that no IMU message is lost during replay. |
| `evaluation/` | `export_evo_tum.py` | Export RTK, FAST-LIO2 and SAGA-LIO trajectories as time-matched TUM files for `evo`. |
| | `eval_lab.py` | Score a result folder (3D, XY and z ATE); edit its `DATASETS` table for your own sequences. |
| `mcd_viral/` | `prepare_bag.py` | Merge the Mid-70 and IMU bags of an MCD sequence (optionally repeated). |
| | `run_one_mcd.sh` | Run one MCD sequence through the full pipeline. |
| | `evaluate_all.py` | Evaluate all sequences listed in `datasets.tsv`; writes tables and figures. |

Environment variables used by the scripts: `SAGA_WS` (colcon workspace, default `~/saga_ws`), `LIVOX_WS`
(workspace with `livox_ros_driver2`), `MCD_OUT` (MCD output folder), `MCD_MANIFEST` (dataset list).
Edit the paths in `mcd_viral/datasets.tsv` to point at your copy of the dataset.
