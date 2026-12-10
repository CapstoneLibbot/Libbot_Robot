# 09. Playbook Tham khảo ROS 2 & Nav2 (Tuning, TF & Sensor Fusion)

> [!NOTE]
> **Tính chất tài liệu:** Đây là tài liệu **mang tính tham khảo** (Reference Playbook), chắt lọc các nguyên lý thực chiến từ các bài viết kỹ thuật ROS 2 / Nav2 (bao gồm nguồn `atlasroboticsvn.com`) và **đã hiệu chỉnh lại cho phù hợp với xe 4 bánh Mecanum (Omni)** của **LiBot** (Raspberry Pi 5, STM32F407, RPLIDAR A1M8, GY-BNO055, 4× HC-SR04). Thông số cụ thể khi chạy thật vẫn phải dựa trên kết quả đo thực tế và cấu hình trong `ros2_ws/src/libot_bringup/config/`.

---

## 1. TF Tree & Quy trình Debug Nhanh

### Nguyên tắc cốt lõi
- Mỗi frame chỉ được có **đúng 1 parent** và **đúng 1 publisher**:
  - `map → odom`: chỉ do **AMCL** (khi Navigation) **hoặc** **SLAM Toolbox** (khi Mapping) phát.
  - `odom → base_footprint`: chỉ do **EKF (`ekf_node`)** phát (khi bật EKF, phải đặt `publish_tf:=false` ở `stm32_bridge.py`).
  - `base_footprint → base_link → laser / imu_link / ultrasonic_*`: do `robot_state_publisher` phát tĩnh từ URDF ([libot_core.xacro](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_description/urdf/libot_core.xacro)).
- Dữ liệu truyền qua `/tf` (động) và `/tf_static` (tĩnh).

### Lệnh debug chuẩn khi cây TF bị giật hoặc đứt
```bash
# 1. Xuất sơ đồ cây TF + tần số Hz + tên node publisher ra frames.pdf
ros2 run tf2_tools view_frames

# 2. Kiểm tra sai số & độ trễ theo thời gian thực giữa 2 frame
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo map base_footprint
```
- **Lỗi đứt cây (`Missing Transform`):** Kiểm tra xem `amcl` hoặc `ekf_node` đã chuyển sang trạng thái `active` chưa (do Nav2 Lifecycle).
- **Lỗi nhảy/giật vị trí (`Double Publisher`):** Kiểm tra `frames.pdf` xem có 2 node cùng phát `odom → base_footprint` không (hay gặp nhất là quên tắt `publish_tf` ở `stm32_bridge` hoặc Gazebo bridge).

---

## 2. EKF Sensor Fusion (`robot_localization` — `ekf.yaml`)

### Bài toán với xe Mecanum LiBot
- **Encoder (`/odom`):** Tin cậy tốt ở vận tốc tuyến tính $(v_x, v_y)$ trong ngắn hạn, nhưng bánh mecanum dễ trượt khi đi ngang (`vy`) hoặc tăng tốc trên sàn trơn.
- **IMU GY-BNO055 (`/imu/data`):** Gyro Z (`vyaw`) dùng làm vận tốc quay ngắn hạn; yaw tuyệt đối từ NDOF/la bàn cần kiểm chứng trong môi trường thật vì có thể nhiễu từ trường quanh động cơ và kệ kim loại.

### Cấu hình tham khảo cho mảng 15 trạng thái
Thứ tự mảng 15 phần tử trong `robot_localization`:  
`[X, Y, Z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]`

- **`two_d_mode: true`** (robot chạy mặt phẳng 2D, bỏ qua $Z$, roll, pitch).
- **`odom0` (`/odom` từ `stm32_bridge`):** Nên bật **`vx, vy`** (và có thể `vyaw` nếu cần đối chiếu), tắt `ax, ay, az`.
- **`imu0` (`/imu/data` từ GY-BNO055):** Cấu hình hiện tại chỉ bật **`vyaw`**. Không trộn yaw tuyệt đối từ la bàn vào EKF vì nhiễu từ trường quanh động cơ/kệ có thể làm hướng nhảy khi robot quay; AMCL dùng LiDAR để neo hướng trong map. Chỉ bật lại `yaw` tuyệt đối sau khi kiểm tra ổn định trên robot thật.
- **Bẫy cần tránh:** **Không** bật gia tốc tuyến tính (`ax`, `ay`) từ IMU MEMS phổ thông vì nhiễu bias tích phân 2 lần sẽ làm pose $(X, Y)$ trôi rất nhanh ngay cả khi đứng yên.
- **Gợi ý mở rộng (nếu trượt bánh nặng):** Có thể tham khảo thêm **`rf2o_laser_odometry`** (tính 2D odometry từ 2 lần quét LiDAR `/scan` liên tiếp bằng Range Flow) làm nguồn `odom1` đưa vào EKF khi đi ngang nhiều.

---

## 3. AMCL (`nav2_amcl`) — Lưu ý cho Xe Mecanum & RPLIDAR A1M8

1. **Motion Model (Quan trọng):**
   - Với xe 4 bánh Mecanum có chuyển động ngang (`vy`), dùng **`robot_model_type: "nav2_amcl::OmniMotionModel"`** thay vì `DifferentialMotionModel`.
   - Khi chuyển sang `OmniMotionModel`, tham số nhiễu động học gồm `alpha1` đến `alpha5` (với `alpha5` đặc trưng cho nhiễu dịch chuyển ngang/strafe). Nếu sàn trơn làm trượt bánh nhiều, tăng nhẹ các hệ số `alpha` để đám mây hạt phủ rộng hơn thay vì tự tin thái quá vào encoder.
2. **Sensor Model (`likelihood_field`) & LiDAR:**
   - RPLIDAR A1M8 có tầm quét tối đa `12.0 m`, nhưng trong hành lang thư viện nhiều kính/kệ hở, có thể giới hạn `laser_max_range` khoảng `8.0–10.0 m` (nhỏ hơn ngưỡng tối đa thực tế) để giảm tia nhiễu xa.
   - `update_min_d` (`~0.10–0.20 m`) và `update_min_a` (`~0.10–0.20 rad`): ngưỡng dịch chuyển tối thiểu để AMCL cập nhật lại hạt (đặt quá nhỏ sẽ tốn CPU Pi 5, đặt quá lớn sẽ cập nhật chậm).
3. **Particle Count & Global Localization:**
   - `min_particles: 500`, `max_particles: 2000` (tự co cụm khi đã hội tụ để nhẹ CPU).
   - Khi khởi động (`start_navigation_mode`), AMCL cần `/initialpose` gần đúng; nếu robot bị nhấc/đẩy sang vị trí khác (Kidnapped Robot), gọi service `/reinitialize_global_localization` để rải lại hạt toàn bản đồ.

---

## 4. `twist_mux` & `collision_monitor` (Phân quyền & An toàn)

- **Cơ chế `twist_mux`:** Thay vì bật/tắt process Nav2 khi người dùng lái tay trên Web/App, dùng `twist_mux` đứng giữa các nguồn `/cmd_vel_*` và `collision_monitor`:
  - **Priority (`0..255`):** Số lớn hơn thắng ngay lập tức (VD: `E-Stop` > `Manual Joystick /cmd_vel_manual` > `Shelf Micro-Align` > `Nav2 /cmd_vel_nav`).
  - **Timeout (giây):** Nếu nguồn ưu tiên cao ngừng gửi lệnh quá `timeout` (VD: `0.5 s` khi thả tay khỏi joystick), `twist_mux` tự động nhả quyền cho nguồn ưu tiên thấp hơn (Nav2). Lưu ý `timeout: 0.0` nghĩa là không bao giờ hết hạn.
- **Lớp bảo vệ cuối `collision_monitor`:** Luôn nằm ngay sau `twist_mux` và trước `stm32_bridge` (`/cmd_vel_safe`), dùng `/scan` (và polygon footprint thực tế của LiBot) để giảm tốc hoặc dừng khẩn cấp không phụ thuộc vào planner.

---

## 5. MPPI Controller & Costmap (Nav2)

- **MPPI (`nav2_mppi_controller::MPPIController`):**
  - Chạy ở `controller_frequency: 20.0 Hz`, lấy mẫu quỹ đạo (`batch_size`) và chấm điểm qua các Critics.
  - Phải cấu hình **`motion_model: "Omni"`** kèm `vy_max` và `vy_std` (khớp cấu hình `controller_profiles/mecanum/nav2.yaml` và `libot_mppi_critics`).
  - **Lưu ý Sim-to-Real:** Trên Gazebo bánh mecanum trượt ít hơn sàn thật; khi đưa lên Pi 5 thật cần tinh chỉnh lại `vy_std`, `vx_std` và `CostCritic` / `GoalCritic` nếu robot bị giật hoặc lắc khi tiếp cận kệ.
- **Costmap đa tầng (Local & Global):**
  - **Global Costmap:** `StaticLayer` (map tĩnh) + `ObstacleLayer` (`/scan`) + `InflationLayer` + `KeepoutFilter` / `SpeedFilter` (sinh từ `zones` Backend).
  - **Local Costmap:** `rolling_window: true`, kết hợp `ObstacleLayer` (`/scan` ở độ cao `z ≈ 0.25 m`) + **`ExpiringRangeLayer`** (4× HC-SR04 ở tầm thấp) + `InflationLayer`.

---

## 6. Lifecycle Nodes & Behavior Tree (BT Navigator)

- **Lifecycle Nodes:** Các server của Nav2 (`map_server`, `amcl`, `planner_server`, `controller_server`, `bt_navigator`, `behavior_server`, `collision_monitor`) đi qua vòng đời `unconfigured → inactive → active` dưới sự điều phối của `nav2_lifecycle_manager`. Tầng `robot_app` (`ProcessManager` / `LocalizationService`) chỉ nên gửi goal khi kiểm tra đủ các node đã `active` và TF `map → base_footprint` đã thông suốt.
- **Behavior Tree Recovery:** Khi `FollowPath` bị kẹt (vật cản chắn đường), BT tự kích hoạt nhánh phục hồi (`ClearEntireCostmap` → `BackUp` / `Spin` / `Wait`) trước khi trả `FAILED` về `NavigateSkill` / `PatrolSkill`.

---

## 7. ROS 2 Core: QoS & `MultiThreadedExecutor` (từ mục `ROS / ROS2`)

- **QoS (`Reliable` vs `Best Effort`):**
  - **`Reliable`:** Dùng cho lệnh điều khiển (`/cmd_vel`, `/cmd_vel_safe`), Service, Action (`/navigate_to_pose`), `/map` (kèm `Transient Local` cho map tĩnh).
  - **`Best Effort`:** Dùng cho dữ liệu cảm biến tần số cao như `/scan` (LiDAR), camera stream — ưu tiên độ trễ thấp, không retry gói cũ.
  - **Bẫy QoS Mismatch:** Khi viết `ros_node.py` trong `robot_app` subscribe `/scan` hay `/odom`, phải kiểm tra QoS profile khớp với publisher (`sllidar_node`, `stm32_bridge`); nếu lệch QoS, topic sẽ không nhận được message dù `ros2 topic list` vẫn thấy.
- **`MultiThreadedExecutor` + Callback Groups:**
  - `SingleThreadedExecutor` mặc định sẽ làm đơ toàn bộ node nếu có 1 callback bị block (VD: chờ service/HTTP/AI inference).
  - Khi refactor `robot_app/ros/ros_node.py`, nên dùng **`MultiThreadedExecutor`** kết hợp `ReentrantCallbackGroup` / `MutuallyExclusiveCallbackGroup` để các luồng đọc `/odom`, `/scan`, `/battery_state` và Action feedback của Nav2 không block lẫn nhau.

---

## 8. PID Mecanum & Docking / Căn Kệ An toàn (từ mục `AMR / AGV` & `Robotics Fundamentals`)

- **PID Động cơ Mecanum:**
  - Bánh Mecanum nhạy cảm với sự lệch tốc độ giữa 4 bánh (lệch nhẹ sẽ bị trôi góc hoặc đi xiên).
  - Trên STM32 (`motor.c`), `P` giúp bám nhanh nhưng quá cao gây giật/sốc dòng; `I` khử sai số tĩnh khi tải nặng hoặc sàn nhám; `D` giảm dao động khi đổi hướng đột ngột.
- **Quy trình 2 bước (Coarse → Fine Alignment) khi Căn Kệ / Docking:**
  1. **Coarse:** Nav2 đưa robot tới đầu kệ / vùng lân cận trạm (`0.5–1.0 m`).
  2. **Fine:** Chuyển sang cảm biến tầm gần (`shelf_face` từ LiDAR, siêu âm đối xứng, hoặc QR/camera) để triệt tiêu sai lệch $(\Delta x, \Delta y, \Delta \theta)$ — tận dụng lợi thế dịch ngang của Mecanum kèm giảm tốc tuyến tính (ramp-down) khi áp sát.
- **An toàn đa lớp:** Kết hợp **Hardware/MCU Watchdog** (`500 ms` trên STM32), **Software Interlock** (`collision_monitor`), và xác nhận vận tốc bằng `0` trước khi thao tác tĩnh (như quét ảnh hoặc đóng sạc).

---

## 9. SLAM Toolbox & Loop Closure Tuning (từ mục `ROS2 Navigation / Nav2` & `Sensor & Perception`)

- **`loop_search_maximum_distance`:** Mặc định ~`8.0 m`; nếu hành lang thư viện dài khiến odometry trôi nhiều trước khi quay lại điểm cũ, có thể tăng lên `10.0–15.0 m` (đánh đổi thêm CPU back-end trên Pi 5).
- **`minimum_travel_distance` & `minimum_travel_heading`:** Không đặt quá nhỏ (gây dày node, nặng RAM/CPU khi quét map lớn) cũng không quá lớn (dễ trượt điểm khớp loop closure).
- **Mẹo thực tế khi Mapping:**
  - Odometry tầng thấp (`stm32_bridge` + EKF) phải chuẩn trước khi vẽ map.
  - Khi quét qua góc khuất hoặc chuẩn bị khép vòng (loop closure), **lái chậm và hạn chế xoay gắt tại chỗ** để tránh mờ tia LiDAR (`/scan` blur).
  - Khi loop closure xảy ra và kéo lệch bản đồ (`map → odom` nhảy), Global Costmap của Nav2 sẽ cập nhật theo — không nên gửi goal gấp ngay đúng lúc bản đồ đang giật lớn.
