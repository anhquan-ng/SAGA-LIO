<div align="center">

# SAGA-LIO

### Scan-context And Gravity-Anchored LiDAR–Inertial Odometry

**Khối tối ưu đồ thị tư thế toàn cục giúp giảm sai số tích lũy của FAST-LIO2**

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/22.04/)
[![GTSAM](https://img.shields.io/badge/GTSAM-4.1-2E7D32)](https://gtsam.org/)
[![License: GPL v2](https://img.shields.io/badge/License-GPLv2-blue.svg)](LICENSE)

[English](README.md) · [Tiếng Việt](README.vi.md) · [Luận văn (PDF)](docs/thesis/SAGA-LIO_thesis_vi.pdf)

<img src="docs/images/traj_ut2.png" width="46%" alt="ut2: FAST-LIO2, SAGA-LIO và RTK"/>
<img src="docs/images/map_topdown.jpg" width="49%" alt="Bản đồ đám mây điểm khuôn viên"/>

*Trái: tuyến 1,9 km trong khuôn viên; FAST-LIO2 sai 8,88 m (ATE), SAGA-LIO còn 0,21 m so với RTK.
Phải: bản đồ đám mây điểm của một bài ghi trong khuôn viên.*

</div>

---

## Giới thiệu

Các hệ đo đường LiDAR–quán tính như [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) chạy nhanh và chính xác cục bộ,
nhưng là bộ lọc nên không sửa được sai số tích lũy khi robot quay lại nơi đã đi qua. **SAGA-LIO** bổ sung cho FAST-LIO2
một khối tối ưu đồ thị tư thế toàn cục:

* khung khóa từ FAST-LIO2 được nối bằng **nhân tử odometry** với mô hình nhiễu riêng cho từng trục;
* vòng lặp được phát hiện bằng **Scan Context** và đo bằng **ICP hai tầng**;
* góc nghiêng của mọi khung khóa được **neo theo hướng trọng lực** từ AHRS của IMU;
* nhân tử vòng lặp dùng hàm mất mát bền vững **DCS**, bước nhảy của LIO được hấp thụ bằng **cạnh odometry nới lỏng**;
* toàn bộ quỹ đạo được tối ưu gia tăng bằng **iSAM2** (GTSAM) theo thời gian thực.

Thuật toán FAST-LIO2 được giữ nguyên. RTK-GNSS **chỉ dùng làm quỹ đạo tham chiếu** để chấm điểm, không bao giờ đưa vào hệ thống.

## Kết quả nổi bật

| | FAST-LIO2 | **SAGA-LIO** |
|---|---:|---:|
| ATE 3D trung bình, 7 bài ghi tự thu (0,4–1,9 km) | 1,791 m | **0,149 m** |
| Ba tuyến dài (sauthuvien, sauthuvien2, ut2) | 1,1 – 8,9 m | **≈ 0,21 m** |
| Số bài SAGA-LIO tốt hơn hoặc tương đương | – | **7 / 7** |
| Bộ dữ liệu công khai MCD VIRAL (16 chuỗi), tốt hơn hoặc tương đương | – | **14 / 16** |

---

## Phương pháp

```mermaid
flowchart LR
    subgraph Cảm biến
        L[Velodyne VLP-16<br/>10 Hz]
        I[Xsens MTi-G-700<br/>IMU 400 Hz + AHRS]
    end
    subgraph Front-end
        N[Chuẩn hóa<br/>thời gian từng điểm]
        F[FAST-LIO2<br/>IEKF]
    end
    subgraph Back-end SAGA-LIO
        K[Chọn<br/>khung khóa]
        S[Scan Context<br/>+ cổng theo độ trôi]
        C[ICP hai tầng<br/>khởi tạo bằng yaw]
        G[(Đồ thị tư thế<br/>iSAM2)]
    end
    L --> N --> F
    I --> F
    F -- odometry + bản quét --> K
    K --> S --> C -- nhân tử vòng lặp, DCS --> G
    K -- nhân tử odometry, nhiễu theo trục --> G
    I -- roll / pitch --> A[Nhân tử trọng lực] --> G
    G --> O[Quỹ đạo tối ưu<br/>và bản đồ toàn cục]
```

| # | Cải tiến | Ý nghĩa |
|---|---|---|
| 1 | **Cổng khoảng cách theo độ trôi** (100 m thay vì 20 m) | Vòng lặp thật chỉ được xét khi cổng lớn hơn độ trôi đã tích lũy. |
| 2 | **ICP hai tầng** (điểm–điểm rồi điểm–mặt phẳng, voxel 0,2 m) | Đo tư thế tương đối của vòng lặp chính xác hơn. |
| 3 | **Nhiễu riêng từng trục** + phân tích độ lợi | Vòng lặp sửa x, y, yaw; z và roll/pitch theo odometry. |
| 4 | **Bộ phương sai mới** | Tin odometry trên quãng ngắn; mỗi vòng lặp kéo nhẹ. |
| 5 | **Cổng tính trên tư thế đã tối ưu**, áp trước khi xếp hạng ứng viên | Cổng vẫn đúng sau khi đồ thị đã được sửa. |
| 6 | **Khởi tạo ICP bằng góc yaw của Scan Context** | Hội tụ cả khi đi lại ngược chiều. |
| 7 | **Nhân tử hướng trọng lực** từ AHRS | Chặn trôi góc nghiêng dài hạn ở mọi khung khóa. |
| 8 | **Cạnh odometry nới lỏng** khi LIO nhảy (> 3 m), đóng băng đồ thị khi LIO phân kỳ (> 50 m) | Mất dữ liệu hay LIO hỏng không xé rách đồ thị. |
| 9 | **Hàm mất mát DCS** cho vòng lặp | Vòng lặp muộn không nhất quán bị giảm trọng số thay vì bẻ cong bản đồ. |

Chứng minh và phân tích chi tiết: Chương 2–3 của [luận văn](docs/thesis/SAGA-LIO_thesis_vi.pdf).

---

## Phần cứng

Hệ thống được phát triển và đánh giá trên một xe đẩy thu dữ liệu cải tạo từ khung xe lăn, mang LiDAR 3D, IMU cấp
GNSS/INS, anten RTK rover trên cột và laptop chạy hệ thống. Một bộ thu RTK khác đặt trên chân máy làm trạm base.
Toàn bộ dữ liệu được thu trong khuôn viên Trường Đại học Bách khoa – ĐHQG TP.HCM.

<table align="center">
  <tr>
    <td align="center"><img src="docs/images/rig.jpg" height="420" alt="Xe đẩy thu dữ liệu SAGA-LIO"/></td>
    <td align="center"><img src="docs/images/rtk_base.jpg" height="420" alt="Trạm RTK base"/></td>
  </tr>
  <tr>
    <td align="center"><sub><b>Xe đẩy thu dữ liệu.</b> Velodyne VLP-16 trên tấm đỡ phía trên, anten RTK rover trên cột,<br/>laptop trên khay chạy SAGA-LIO trực tiếp.</sub></td>
    <td align="center"><sub><b>Trạm RTK base</b> trên chân máy tại một điểm cố định trong khuôn viên,<br/>kèm anten ngoài cho đường truyền số hiệu chỉnh.</sub></td>
  </tr>
</table>

| Thành phần | Thiết bị | Vai trò | Giao tiếp / tần số |
|---|---|---|---|
| LiDAR 3D | **Velodyne VLP-16 (Puck)** — 16 kênh, trường nhìn 360° × 30°, tầm đo tới 100 m | Bản quét cho FAST-LIO2 và cho Scan Context / ICP | Ethernet, 10 Hz |
| IMU / AHRS | **Xsens MTi-G-700** GNSS/INS | Lan truyền quán tính trong FAST-LIO2; roll/pitch AHRS cho nhân tử trọng lực | USB, 400 Hz |
| RTK-GNSS | Bộ thu **Trimble**, RTK base–rover | **Chỉ làm tham chiếu** để chấm điểm | Serial NMEA (GGA/GST), 1 Hz |
| Máy tính | Laptop 16 nhân, 15 GB RAM, Ubuntu 22.04, ROS 2 Humble | Chạy toàn bộ hệ thống thời gian thực trên xe | – |
| Nền tảng | Xe đẩy trên khung xe lăn | Thu dữ liệu quy mô khuôn viên, 0,4–1,9 km mỗi bài | Đẩy tay, tốc độ đi bộ |

---

## Kết quả

### Bảy bài ghi tự thu

ATE (m) sau căn chỉnh Umeyama SE(3) với các epoch RTK Fixed; FAST-LIO2 và SAGA-LIO lấy từ **cùng một** lần phát lại,
**một** cấu hình cho mọi bài.

| Bài ghi | Quãng đường | FAST-LIO2 3D | **SAGA-LIO 3D** | SAGA-LIO XY | SAGA-LIO z |
|---|---:|---:|---:|---:|---:|
| vlp_rtk_03 | 536 m | 0,426 | **0,082** | 0,064 | 0,051 |
| toaA5_ThuVien | 399 m | 0,035 | 0,037 | 0,029 | 0,024 |
| khoadien_B3 | 801 m | 0,131 | 0,135 | 0,073 | 0,114 |
| vongvongtruong | 778 m | 0,177 | **0,151** | 0,093 | 0,119 |
| sauthuvien | 1686 m | 1,098 | **0,212** | 0,161 | 0,137 |
| sauthuvien2 | 1811 m | 1,792 | **0,219** | 0,174 | 0,132 |
| ut2 | 1941 m | 8,878 | **0,210** | 0,155 | 0,142 |
| **Trung bình** | | **1,791** | **0,149** | 0,107 | 0,103 |

Chênh lệch 2–4 mm (toaA5_ThuVien, khoadien_B3) nhỏ hơn độ chính xác của RTK (cỡ 1–2 cm) nên được coi là tương đương.

### MCD VIRAL

| Nhóm | Số chuỗi | FAST-LIO2 3D | **SAGA-LIO 3D** |
|---|---:|---:|---:|
| NTU (xe địa hình) | 5 | 0,753 | 0,771 |
| KTH (cầm tay) | 6 | 0,941 | **0,850** |
| TUHH (cầm tay, phát hai lượt) | 5 | 22,827 | **2,591** |
| Cả 16 chuỗi | 16 | 7,722 | **1,369** |

Trên MCD, nhân tử trọng lực được tắt và vòng lặp dùng hàm Cauchy (c = 3). SAGA-LIO tốt hơn hoặc tương đương ở 14/16
chuỗi, kém hơn ở ntu_night_08 (+11 cm) và kth_day_09 (+5 cm). Các chuỗi TUHH được phát hai lượt liên tiếp nên lượt hai
gặp lại đúng các bản quét cũ; chúng cho thấy khả năng kéo quỹ đạo đã trôi xa về đúng, không phải độ chính xác điển hình.

---

## Cài đặt và sử dụng

Xem hướng dẫn đầy đủ (phụ thuộc, build, chạy trực tiếp, phát lại bag, chấm điểm RTK, MCD VIRAL) trong
[README tiếng Anh](README.md#installation). Tóm tắt:

```bash
mkdir -p ~/saga_ws/src && cd ~/saga_ws/src
git clone https://github.com/anhquan-ng/SAGA-LIO.git
cd ~/saga_ws && source /opt/ros/humble/setup.bash && source ~/ws_livox/install/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash

ros2 launch scan_context_pgo_tuned online_tuned.launch.py save_directory:=$HOME/saga_lio_results/run01
```

---

## Hạn chế

* Tham số của back-end được chọn trên chính các bài ghi được báo cáo, nên kết quả có thiên lệch lạc quan.
* Vòng lặp hầu như không sửa trục z (có chủ ý); trôi độ cao chậm ở đầu hai bài dài chưa được loại bỏ.
* Phát lại FAST-LIO2 không lặp lại chính xác giữa các lần chạy; mỗi con số là một lần chạy.
* Không có một hàm mất mát vòng lặp tốt nhất cho cả hai bộ dữ liệu (DCS cho dữ liệu tự thu, Cauchy cho MCD VIRAL).
* Cấu hình cuối mới được đánh giá bằng phát lại bag, chưa chạy trực tiếp trên xe.

## Trích dẫn

Nếu bạn sử dụng SAGA-LIO, vui lòng trích dẫn **Duc-Anh-Quan Nguyen et al. (2026)**:

```bibtex
@misc{nguyen2026sagalio,
  author       = {Nguyen, Duc-Anh-Quan and Ho, Van-Phong and Nguyen, Anh-Huy and Nguyen, Vinh-Hao},
  title        = {{SAGA-LIO}: Scan-Context and Gravity-Anchored {LiDAR}--Inertial Odometry for Long-Horizon Drift Reduction},
  howpublished = {Ho Chi Minh City University of Technology (HCMUT), VNU-HCM},
  year         = {2026},
  url          = {https://anhquan-ng.github.io/saga-lio-page/}
}
```

Công trình thực hiện bởi nhóm tác giả Nguyễn Đức Anh Quân, Hồ Văn Phong, Nguyễn Anh Huy và Nguyễn Vĩnh Hảo tại Khoa Điện – Điện tử, Trường Đại học Bách khoa – ĐHQG TP.HCM.
Giấy phép: **GPL-2.0** (theo FAST-LIO2). Cảm ơn các tác giả của FAST-LIO2, Scan Context / SC-A-LOAM, GTSAM, DCS và bộ dữ liệu MCD.
