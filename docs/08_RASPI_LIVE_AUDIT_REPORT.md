# 08. Báo cáo Audit Thực tế trên Raspberry Pi 5 & Phần cứng Thật

**Thời điểm kiểm tra:** `2026-12-09 21:03` (GMT+7)  
**Target:** `admin@172.20.10.3` (Hostname: `libbot`)  
**Phạm vi:** Kiểm tra chỉ đọc (Read-only Audit), chưa kích hoạt motor chạy bánh xe.

---

## 1. Phần cứng Máy tính & Hệ điều hành trên Robot

| Hạng mục | Giá trị thực tế đo được |
| --- | --- |
| **Board** | Raspberry Pi 5 Model B Rev 1.1 |
| **OS / Kernel** | Debian/RPi OS `aarch64`, Kernel `6.18.50+rpt-rpi-2712` |
| **RAM / Swap** | `7.9 GiB` RAM (đang dùng ~`871 MiB`, trống ~`7.0 GiB` available) + `2.0 GiB` Swap |
| **Ổ cứng (NVMe)** | `/dev/nvme0n1p2`: `235 GB` (đã dùng `126 GB` / `56%`, còn trống `100 GB`) |
| **Thư mục Repo trên Pi** | `/home/admin/Libbot/Libbot_Robot` (clean `git status`, commit mới nhất: `5ca9b70`) |
| **Firmware STM32 trên Pi** | `/home/admin/Libbot/Libbot_STM32` |

---

## 2. Thiết bị Ngoại vi, Udev & Services đang chạy

### 2.1. Cổng giao tiếp phần cứng (`/dev/`)
- **RPLIDAR A1M8:** `/dev/rplidar -> ttyUSB0` (có udev rule `99-libot.rules` & `99-rplidar.rules`, Silicon Labs `10c4:ea60`).
- **STM32F407VET6 UART:** `/dev/serial0 -> ttyAMA0` (`115200` baud).
- **AI Camera IMX500:** `/dev/video0..35` (MIPI CSI + ISP).

### 2.2. Services & Containers đang hoạt động
1. **Systemd Service trên Host (`libot-imx500-camera.service`):**
   - Trạng thái: `active (running)`
   - Chạy `/usr/local/lib/libot/imx500-venv/bin/python .../imx500_scanner_server.py`
   - Lắng nghe: `127.0.0.1:9011` (TCP scanner) và `0.0.0.0:9012` (HTTP snapshot stream; có bảo vệ token `401` khi không có Bearer token).
2. **Docker Container (`libot_ros2_hardware`, image `docker-ros2-hardware`):**
   - Trạng thái: `Up` (chạy `ros2 launch libot_bringup robot_control.launch.py`, `ROS_DOMAIN_ID=7`, `rmw_fastrtps_cpp`, `network_mode: host`).
   - Các process bên trong đang chạy:
     - `robot_state_publisher`
     - `sllidar_node`
     - `collision_monitor` + `lifecycle_manager_collision_monitor`
     - `foxglove_bridge` (port `8765`)
     - `stm32_bridge` (đang tiêu thụ ~20% CPU)
     - `robot_app/main.py` (đang tiêu thụ ~26% CPU)

---

## 3. Kết quả Đọc Dữ liệu Sống từ Cảm biến (ROS 2 Topics)

| Cảm biến / Topic | Trạng thái | Dữ liệu thực tế quan sát được |
| --- | --- | --- |
| **RPLIDAR A1M8 (`/scan`)** | **OK** | `frame_id: laser`, 360° (`-π` đến `+π`), `range_min: 0.05 m`, `range_max: 12.0 m`, `scan_time: ~0.146 s` (~6.8 Hz), trả dải khoảng cách hợp lệ (`~4.8–6.0 m`). |
| **STM32 Odometry (`/odom`)** | **OK** | `odom → base_footprint`, khi đứng yên `(0, 0, 0)`, phát TF `odom -> base_footprint` bình thường. |
| **STM32 Diagnostics (`stm32_bridge`)** | **OK** | Log liên tục: `Motor diagnostics M1=FL M2=FR M3=RL M4=RR`, `invalid_pid_periods=0`. |
| **IMU GY-BNO055 (`/imu/data`)** | **OK** | `frame_id: imu_link`, `orientation` hợp lệ (`w≈0.9999`), `linear_acceleration.z ≈ 10.07 m/s²` (đặt đúng chiều đứng). |
| **Pin INA226 (`/battery_state`)** | **OK (Voltage)** | `voltage: 11.522 V`, `percentage: 0.487` (~48.7% pin 3S), `current: NaN` (chỉ đọc áp, chưa map dòng). |
| **HC-SR04 Front (`/range/front`)** | **OK** | `frame_id: ultrasonic_front_link`, `range: 0.569 m` (hợp lệ trong `[0.02, 4.0] m`). |
| **HC-SR04 Right (`/range/right`)** | **OK (Sát vật cản)** | `frame_id: ultrasonic_right_link`, `range: 0.087 m` (~8.7 cm — kích hoạt `blocked_mask=4` trong log STM32). |
| **HC-SR04 Rear (`/range/rear`)** | **OK** | `frame_id: ultrasonic_rear_link`, `range: 4.0 m`. |
| **HC-SR04 Left (`/range/left`)** | **KHÔNG PHÁT** | Timeout 2s không nhận được message trên `/range/left` — **cần kiểm tra dây Trig/Echo (`PC2`/`PC3`) hoặc mắt cảm biến bên trái**. |

---

## 4. Cấu hình Môi trường & Bản đồ Hiện có trên Pi

- **`.env` trên Pi:**
  - `LIBOT_MQTT_HOST=20.239.60.50`, `LIBOT_MQTT_PORT=8883`, `LIBOT_MQTT_TLS=true`, `LIBOT_MQTT_USERNAME=real`
  - `LIBOT_BACKEND_URL=http://20.239.60.50:5205`
  - *(Ghi chú lúc audit: `robot_app` báo `Telemetry delivery failed: MQTT broker is disconnected` do tại thời điểm kiểm tra Pi không kết nối được tới broker `20.239.60.50:8883`)*
- **`maps/`:** Đã có sẵn nhiều bản đồ backend (`backend_*.yaml/.pgm`), các bản đồ giữ mask (`*_keepout_mask`, `*_speed_mask`), `library_map.yaml`, `library_sim.yaml`.

---

## 4.5. Xác nhận Nạp STM32 từ xa qua UART (`GPIO 17/27` + `stm32flash`)

- **Đã kiểm chứng thực tế thành công (`2026-12-10`):**
  - Đã cài `stm32flash 0.7` trên Raspberry Pi 5.
  - Đấu nối `Pin 11 (GPIO 17) → BOOT0` và `Pin 13 (GPIO 27) → NRST` hoạt động chính xác:
    - Kích `pinctrl set 17 op dh` + nháy `pinctrl set 27 op dl` (`100 ms`) → `ip pn`: `stm32flash /dev/serial0` nhận diện chuẩn **`Device ID: 0x0413 (STM32F40xxx/41xxx)`**, Bootloader `0x31`, `1024KiB Flash`, `128KiB RAM`.
    - Trả `BOOT0 = 0` + reset → STM32 chạy lại firmware bình thường, `stm32_bridge` kết nối lại ngay.

---

## 5. Việc Cần Làm Tiếp (Bắt đầu từ ngày mai)

1. **Kiểm tra phần cứng mắt siêu âm Left (`/range/left`):** Kiểm tra lại dây `PC2`/`PC3` hoặc thay mắt HC-SR04 bên trái (đang bị timeout không ra dữ liệu).
2. **Test vận hành có giá đỡ:** Đặt xe lên giá đỡ test `manual_velocity` tiến/lùi/trái/phải/xoay để xác nhận 100% chiều quay 4 bánh `M1..M4` và dấu encoder khớp thực tế.
3. **Bắt đầu Refactor theo lộ trình:**
   - Tầng Low-level: `stm32_bridge.py` (parameter hóa + `publish_tf`), `ekf.yaml` (trộn `/odom` + `/imu/data`), `twist_mux.yaml`, làm mềm `Robot_ApplySafety()` trong `robot.c`.
   - Tầng `robot_app`: tách `runtime_gateway.py` theo [04_ROBOT_APP_REFACTOR_ARCHITECTURE.md](file:///Users/mac/Projects/captones/Libbot_Robot/docs/04_ROBOT_APP_REFACTOR_ARCHITECTURE.md) và triển khai Auto-Localization tại `WAIT` + Skills thông minh theo [07_TARGET_AUTONOMY_AND_INTELLIGENCE_SPEC.md](file:///Users/mac/Projects/captones/Libbot_Robot/docs/07_TARGET_AUTONOMY_AND_INTELLIGENCE_SPEC.md).
