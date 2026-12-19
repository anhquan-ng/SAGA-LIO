# Results

## Self-recorded campus sequences (Velodyne VLP-16 + Xsens MTi-G-700, RTK reference)

ATE in metres after SE(3) Umeyama alignment (no scale) to RTK-Fixed epochs. FAST-LIO2 and SAGA-LIO come from the same
replay of each bag; one configuration for all sequences (`scan_context_pgo_tuned/config/vlp_xsens_queue.yaml`).

| Sequence | Duration | Length | FAST-LIO2 3D | FAST-LIO2 XY | FAST-LIO2 z | SAGA-LIO 3D | SAGA-LIO XY | SAGA-LIO z |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| vlp_rtk_03 | 940 s | 536 m | 0.426 | 0.422 | 0.060 | **0.082** | 0.064 | 0.051 |
| toaA5_ThuVien | 498 s | 399 m | 0.035 | 0.029 | 0.020 | 0.037 | 0.029 | 0.024 |
| khoadien_B3 | 807 s | 801 m | 0.131 | 0.072 | 0.109 | 0.135 | 0.073 | 0.114 |
| vongvongtruong | 876 s | 778 m | 0.177 | 0.124 | 0.126 | **0.151** | 0.093 | 0.119 |
| sauthuvien | 1973 s | 1686 m | 1.098 | 1.012 | 0.427 | **0.212** | 0.161 | 0.137 |
| sauthuvien2 | 1968 s | 1811 m | 1.792 | 1.736 | 0.445 | **0.219** | 0.174 | 0.132 |
| ut2 | 1762 s | 1941 m | 8.878 | 8.858 | 0.587 | **0.210** | 0.155 | 0.142 |
| **Mean** | | | **1.791** | 1.750 | 0.253 | **0.149** | 0.107 | 0.103 |

## MCD VIRAL (16 sequences)

Per-sequence position (3D, XY, z) and rotation RMSE, number of accepted loops: [`mcd_viral_metrics.csv`](mcd_viral_metrics.csv).

Settings that differ from the campus configuration: `attitude_sigma_deg:=0.0`, `loop_kernel:=cauchy`,
`loop_cauchy_c:=3.0`; replay at 0.7×; the five TUHH sequences are concatenated twice (`tools/mcd_viral/prepare_bag.py --repeats 2`).

| Group | n | FAST-LIO2 3D | SAGA-LIO 3D | FAST-LIO2 rot. (°) | SAGA-LIO rot. (°) |
|---|---:|---:|---:|---:|---:|
| NTU | 5 | 0.753 | 0.771 | 1.45 | 1.46 |
| KTH | 6 | 0.941 | 0.850 | 1.78 | 1.80 |
| NTU + KTH | 11 | 0.856 | 0.814 | 1.63 | 1.65 |
| TUHH (two passes) | 5 | 22.827 | 2.591 | 8.97 | 3.19 |
| All | 16 | 7.722 | 1.369 | 3.92 | 2.13 |
