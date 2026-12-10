# 02. Kiến trúc ROS 2, Cảm biến, Định vị & Điều khiển (ROS 2 & Nav2 Stack)

Tài liệu này hệ thống hóa kiến trúc phần mềm tầng ROS 2 Jazzy cho robot thư viện LiBot (xe mecanum 4 bánh + RPLIDAR A1M8 + IMU BNO055 + 4× HC-SR04 + IMX500), giải thích rõ vai trò từng thành phần, luồng dữ liệu chuẩn công nghiệp và các điểm cần hoàn thiện từ `ros2_ws/src` hiện tại.

---

## 1. Tổng quan Luồng Dữ liệu Chuẩn (Data & Control Pipeline)

```text
[Cảm biến tầng thấp - STM32]
  ├── Encoder 4 bánh ──► stm32_bridge (/odom_raw) ──┐
  ├── IMU GY-BNO055  ──► stm32_bridge (/imu/data) ──┼─► [robot_localization EKF] ─► /odometry/filtered & TF (odom → base_footprint)
  ├── 4× HC-SR04     ──► /range_limited/* ──────────┼─► [Nav2 Costmap: ExpiringRangeLayer]
  └── INA226         ──► /battery_state ────────────┘

[RPLIDAR A1M8] ──► sllidar_node (/scan) ──┬─► [SLAM Toolbox] (khi Mapping) ──► /map + TF (map → odom)
                                          ├─► [AMCL] (khi Navigation)        ──► TF (map → odom)
                                          ├─► [Nav2 Local/Global Costmap]
                                          └─► [Collision Monitor]

[Lệnh điều khiển]
  ├── Manual (Web/App) ──► /cmd_vel_manual ──┐
  └── Nav2 MPPI        ──► /cmd_vel_nav ─────┴─► [twist_mux] ─► /cmd_vel ─► [Collision Monitor] ─► /cmd_vel_safe ─► stm32_bridge ─► UART ─► STM32 (PID → L298N)
```

---

## 2. Cây Tọa độ (TF Tree) & Mô tả Robot (URDF)

Cây TF là xương sống để toàn bộ hệ thống biết "vật cản LiDAR thấy cách 2m nằm ở đâu trên bản đồ":

```text
map
 └── odom                      (do AMCL hoặc SLAM Toolbox phát)
      └── base_footprint       (do EKF hoặc stm32_bridge phát, z = 0 trên mặt sàn)
           └── base_link       (tâm thân robot, z = +0.05m)
                ├── laser                  (RPLIDAR A1M8: x=-0.10, z=0.20)
                ├── imu_link               (GY-BNO055)
                ├── ultrasonic_front_link  (yaw = 0)
                ├── ultrasonic_left_link   (yaw = +pi/2)
                ├── ultrasonic_right_link  (yaw = -pi/2)
                ├── ultrasonic_rear_link   (yaw = pi)
                └── *_wheel_link           (4 bánh mecanum)
```

- **URDF/Xacro** ([libot_core.xacro](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_description/urdf/libot_core.xacro)) định nghĩa hình học, khối lượng, quán tính và vị trí gắn cảm biến cho cả robot thật lẫn mô phỏng Gazebo.
- **Quy tắc vàng:** Tuyệt đối chỉ có **một** node phát transform `map → odom` (hoặc AMCL, hoặc SLAM Toolbox) và **một** node phát `odom → base_footprint` (hoặc EKF, hoặc `stm32_bridge` khi chưa bật EKF). Chạy trùng sẽ làm bản đồ bị giật/lệch ngay lập tức.

---

## 3. Odometry & Sensor Fusion (`robot_localization` EKF)

### Vấn đề thực tế của xe Mecanum
1. **Encoder bánh xe bị trượt (Wheel Slip):** Bánh mecanum dùng các con lăn nghiêng 45°, khi đi ngang (`vy`) hoặc tăng tốc nhanh trên sàn trơn, bánh quay nhưng thân xe không dịch chuyển tương ứng → odometry thuần từ encoder bị sai số tích lũy rất nhanh (chạy 1 vòng có thể lệch hàng chục cm).
2. **IMU MEMS bị trôi (Bias/Drift):** Con quay hồi chuyển MEMS tích phân vận tốc góc theo thời gian sẽ bị trôi góc nếu đứng yên hoặc không được hiệu chỉnh. GY-BNO055 có bộ lọc NDOF tích hợp sẵn trên chip giúp giảm trôi nhưng vẫn có nhiễu khi rung lắc động cơ.

### Giải pháp: Trộn Encoder + IMU bằng EKF
- Sử dụng package `robot_localization` (`ekf_node`) để kết hợp:
  - `/odom` từ encoder (`stm32_bridge`): tin cậy **vận tốc tuyến tính ($v_x, v_y$)** trong ngắn hạn.
  - `/imu/data` từ GY-BNO055: tin cậy **góc yaw và vận tốc góc ($\omega_z$)**.
- **Trạng thái hiện tại trong repo:** File [ekf.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_bringup/config/ekf.yaml) đang **rỗng** và `stm32_bridge.py` đang phát trực tiếp TF `odom → base_footprint`.
- **Mục tiêu khi refactor/nâng cấp:**
  - Thêm tham số `publish_tf` vào `stm32_bridge.py` (tắt `publish_tf:=false` khi chạy EKF).
  - Cấu hình `ekf.yaml` ở tần số `30–50 Hz`, trộn `odom0` (`/odom`) và `imu0` (`/imu/data`), để `ekf_node` phát `/odometry/filtered` và TF `odom → base_footprint`.

---

## 4. SLAM & Định vị (AMCL + Global Localization)

### 4.1. Vẽ bản đồ (SLAM Toolbox)
- Dùng `slam_toolbox` chế độ `online_async` ([mapper_params_online_async.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_bringup/config/mapper_params_online_async.yaml)).
- Kết hợp `/scan` (RPLIDAR) và `/odom` để xây dựng bản đồ 2D occupancy grid (`/map`).
- **Loop Closure:** Khi robot đi hết một hành lang và quay lại khu vực đã từng quét, SLAM nhận diện sự trùng khớp cấu trúc và kéo toàn bộ bản đồ khớp lại, triệt tiêu sai số tích lũy.
- Có sẵn `frontier_explorer.py` hỗ trợ tự hành khám phá bản đồ (`autonomous_mapping.launch.py`).

### 4.2. Định vị trên bản đồ có sẵn (AMCL)
- Trong môi trường thư viện không có GPS, **AMCL (Adaptive Monte Carlo Localization)** rải tối đa ~2000 hạt (particles), mỗi hạt đại diện cho một giả thuyết $(x, y, \theta)$.
- Khi robot di chuyển và LiDAR quét thấy tường/kệ, các hạt khớp với bản đồ được chấm điểm cao và giữ lại, đám hạt dần co cụm lại đúng vị trí thật của robot.
- **Lưu ý quan trọng:**
  - *Khởi tạo ban đầu (`set_initial_pose`):* ICP/AMCL cần ước lượng ban đầu gần đúng; nếu khởi tạo sai quá xa, hạt sẽ không hội tụ.
  - *Khi robot bị nhấc/đẩy sang vị trí khác (Kidnapped Robot):* Hạt cũ chỉ tập trung quanh chỗ cũ. Cần hỗ trợ gọi service `/reinitialize_global_localization` của AMCL (hoặc kết hợp recovery) để rải lại hạt toàn bản đồ khi phát hiện độ tin cậy định vị tụt mạnh.

---

## 5. Điều hướng Nav2, MPPI & Behavior Tree

### 5.1. Lifecycle Nodes
Nav2 sử dụng kiến trúc **ROS 2 Lifecycle Nodes** (`unconfigured → inactive → active`). Các server (`map_server`, `amcl`, `planner_server`, `controller_server`, `bt_navigator`, `behavior_server`, `collision_monitor`) được đánh thức tuần tự bởi `nav2_lifecycle_manager` để đảm bảo bản đồ và TF đã sẵn sàng trước khi nhận goal.

### 5.2. Costmap & Cảm biến đa tầng
Robot không nhìn kệ sách như hình ảnh mà thấy bản đồ chi phí (Costmap: vật cản cứng, vùng lạm phát `inflation_layer`, vùng cấm `keepout_filter`, vùng giảm tốc `speed_filter`).
- **LiDAR 2D (`/scan`)** chỉ thấy mặt phẳng ở độ cao `z ≈ 0.25 m` — **không thấy** mặt bàn nhô ra hay vật thấp dưới sàn.
- **4× HC-SR04 (`libot_range_layer`):** Repo đã có plugin C++ `ExpiringRangeLayer` ([expiring_range_layer.cpp](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_range_layer/src/expiring_range_layer.cpp)) để đưa vật cản tầm gần từ siêu âm vào local costmap và tự xóa sau thời gian hết hạn.

### 5.3. Global Planner & MPPI Controller (Mecanum Omni)
- **Planner:** Vạch đường đi tối ưu trên Global Costmap (tần suất thấp, hoặc replan 1 Hz).
- **Controller (MPPI - Model Predictive Path Integral):** Chạy ở tần suất cao (~20 Hz), lấy mẫu hàng nghìn quỹ đạo khả dĩ trong không gian điều khiển $(v_x, v_y, \omega_z)$ và chọn quỹ đạo tối ưu chi phí.
  - Cấu hình `motion_model: Omni` trong [controller_profiles/mecanum/nav2.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_bringup/config/controller_profiles/mecanum/nav2.yaml).
  - Repo đã có package C++ [libot_mppi_critics](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_mppi_critics) (`mecanum_critic`, `omni_constraint_critic`) để kiểm soát chuyển động ngang và ràng buộc động học bánh mecanum.

### 5.4. Behavior Tree (BT) trong Nav2
Khi robot bị kẹt giữa hành lang (ví dụ có xe đẩy sách hoặc người đứng chắn), **BT Navigator** điều phối cây hành vi:
1. Thử lập kế hoạch lại đường đi (`ComputePathToPose` → `FollowPath`).
2. Nếu thất bại: kích hoạt nhánh **Recovery** (`ClearEntireCostmap`, `Spin`, `BackUp`, `Wait`).
3. Chỉ trả `FAILED` về tầng ứng dụng khi đã hết số lần thử recovery.

---

## 6. Lớp An toàn Điều khiển: `twist_mux` & `collision_monitor`

1. **`twist_mux` (Khuyến nghị bổ sung):**
   - Khi nhiều nguồn cùng muốn lái robot (Manual Web/App, Nav2, Shelf Alignment, Auto-Dock), không nên bật/tắt process Nav2 chỉ để lái tay như cách `runtime_gateway.py` đang làm.
   - `twist_mux` phân xử bằng **Priority** (ví dụ: Emergency Stop > Manual Joystick > Shelf Micro-Align > Nav2) và **Timeout** (nếu nguồn ưu tiên cao ngừng gửi lệnh quá `0.5s`, tự động nhả quyền).
2. **`collision_monitor` (Đã có trong repo):**
   - Nằm ngay trước `stm32_bridge`: nhận `/cmd_vel`, kiểm tra vùng đa giác (`FootprintApproach`) từ `/scan`, nếu có vật cản nguy hiểm sẽ giảm tốc hoặc xuất `/cmd_vel_safe = 0` ngay lập tức mà không cần chờ planner.
3. **PID & Watchdog tầng STM32:**
   - `stm32_bridge` nhận `/cmd_vel_safe`, giới hạn vận tốc (`velocity_limits.py`), gửi gói `VEL` xuống STM32.
   - STM32 chạy vòng lặp PID đóng cho 4 động cơ dựa trên xung encoder và có **watchdog 0.5s**: mất kết nối UART hoặc Pi treo thì STM32 tự phanh motor về 0.

---

## 7. Kế hoạch Cải thiện Tầng Low-Level để Dễ Maintain & Mở rộng

Qua kiểm tra trực tiếp [stm32_bridge.py](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libbot_stm32/libbot_stm32/stm32_bridge.py), [robot.c](file:///Users/mac/Projects/captones/Libbot_STM32/Core/Src/robot.c) và `libot_bringup/config/`, cần thực hiện các cải tiến sau:

1. **Parameter hóa [stm32_bridge.py](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libbot_stm32/libbot_stm32/stm32_bridge.py):**
   - Chuyển toàn bộ hằng số đang hardcode (`WHEEL_DIAMETER`, `ENCODER_CPR`, `WHEEL_BASE`, `TRACK_WIDTH`, `M1_SIGN..M4_SIGN`, `STM32_MAX_*`, `CMD_TIMEOUT_SEC`, covariance) thành **ROS 2 parameters** đọc từ file YAML (`stm32_bridge.yaml`) để hiệu chuẩn không cần sửa code.
   - Thêm parameter **`publish_tf`** (đặt `false` khi bật `ekf_node`) để tránh xung đột TF `odom → base_footprint`.
   - Bổ sung cơ chế **auto-reconnect Serial** khi UART bị ngắt tạm thời.
2. **Làm mềm Safety ở Firmware [robot.c](file:///Users/mac/Projects/captones/Libbot_STM32/Core/Src/robot.c):**
   - Hiện `Robot_ApplySafety()` khóa cứng `wz = 0` và hướng di chuyển khi có bất kỳ mắt HC-SR04 nào báo `blocked != 0`.
   - Bổ sung lệnh UART cho phép ROS 2 cấu hình/override `safety_mask` (hoặc giữ ngưỡng phanh cứng ở MCU chỉ cho khoảng cách cực gần `< 10–15 cm`, nhường logic né cho `collision_monitor` & `ExpiringRangeLayer`).
3. **Hoàn thiện & Dọn dẹp `libot_bringup/config/`:**
   - Cấu hình đầy đủ [ekf.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_bringup/config/ekf.yaml) (hiện 0 dòng) và bổ sung `twist_mux.yaml`.
   - Xóa hoặc hoàn thiện các file cấu hình rỗng (`slam.yaml`) để tránh nhầm lẫn khi bảo trì.
4. **Định hướng mở rộng (`stm32_bridge` vs `ros2_control`):**
   - Với đế xe Mecanum 4 bánh hiện tại, giữ `stm32_bridge.py` (đã parameter hóa) là nhẹ và dễ debug nhất trên Raspberry Pi 5.
   - Chỉ nâng cấp lên `ros2_control` (`C++ SystemInterface`) nếu sau này mở rộng thêm cơ cấu khớp chuyển động mới (như trục nâng camera quét kệ cao hoặc tay gắp).
