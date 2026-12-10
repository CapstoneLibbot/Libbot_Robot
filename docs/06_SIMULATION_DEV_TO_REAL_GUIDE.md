# 06. Quy trình Phát triển Giả lập (Simulation) & Đưa lên Robot Thật (Sim-to-Real)

Tài liệu này hướng dẫn cách **dev và test toàn bộ source mới (ROS 2 + `robot_app`) khi không có robot thật bên cạnh**, đảm bảo khi đóng gói chạy trên Raspberry Pi thật (`real`) chỉ cần đổi cấu hình runtime là hoạt động chính xác.

---

## 1. Nguyên tắc Cốt lõi để Code Chạy Giống Nhau giữa Sim và Real

1. **Giữ nguyên ranh giới ROS 2 Topics & Actions:**
   - Dù là Gazebo (`sim`) hay STM32+RPLIDAR (`real`), tầng ứng dụng (`robot_app`) chỉ làm việc với cùng một bộ giao diện ROS 2 chuẩn:
     - Input: `/scan`, `/odom` (hoặc `/odometry/filtered`), `/imu/data`, `/battery_state`, `/map`, `/amcl_pose`, `/collision_monitor_state`, TF (`map → odom → base_footprint`).
     - Output: `/cmd_vel` / `/cmd_vel_safe`, Nav2 Action `/navigate_to_pose`, Service `/initialpose`.
2. **Tách biệt Driver thật vs Mock/Sim qua HAL & `LIBOT_RUNTIME_ID`:**
   - `LIBOT_RUNTIME_ID=sim`: dùng `/clock` (`use_sim_time:=true`), Gazebo mecanum bridge, `scan_queue` / `patrol_observation_queue` hoặc mock camera/QR, và hỗ trợ `simulation_speed` (`x1..x4`).
   - `LIBOT_RUNTIME_ID=real`: dùng phần cứng thật (`sllidar`, `stm32_bridge`, `imx500_scanner_server`).
   - **Tuyệt đối không rải `if runtime_id == "sim"` vào logic nghiệp vụ của `skills/`** — chỉ đặt khác biệt ở tầng adapter/config.

---

## 2. Ba Mức Giả lập khi Dev không có Robot Thật

### Mức 1: Unit & Contract Test (Chạy cực nhanh, < 5 giây, không cần Gazebo)
Dùng `pytest` với các fixture LiDAR/ảnh/MQTT có sẵn trong `Libbot_Robot/tests/` (`tests/fixtures/*.json`, `books_v1.onnx`):
- Test `ShelfFace` fitting từ các file fixture LiDAR thật (`history_shelf_lidar.json`, `technology_shelf_lidar.json`, ...).
- Test `ShelfVision` (`books_v1.onnx`) trên ảnh kệ mẫu.
- Test `WorkflowRunner`, `Skills` state machine, `ZoneMaskBuilder` bằng mock `Nav2Client` & mock `MqttTransport`.
- Test giao thức với Backend bằng [mock_robot_mqtt.py](file:///Users/mac/Projects/captones/Libbot_BE/scripts/mock_robot_mqtt.py) hoặc chạy trực tiếp `Libbot_BE` local.

```bash
cd /Users/mac/Projects/captones/Libbot_Robot
pytest tests/
```

### Mức 2: Full ROS 2 + Gazebo Harmonic Simulation (`profile: simulation`)
Dùng để test **Nav2 MPPI Mecanum, EKF, AMCL, Costmap, Keepout/Speed Zones, Collision Monitor, và toàn bộ luồng job từ FE → BE → MQTT → Robot**:

1. **Sinh bản đồ & thế giới Gazebo:**
   - Dùng layout mẫu: `python3 tools/generate_library_layout.py`
   - Hoặc chuyển thẳng bản đồ thật từ Backend thành thế giới Gazebo để test đúng hành lang thư viện thật:
     ```bash
     python3 tools/generate_gazebo_world_from_map.py \
       --map maps/<map_file>.yaml
     ```
2. **Khởi chạy Backend (`Libbot_BE`) + MQTT Broker + Frontend (`Libbot_FE`)** ở local.
3. **Khởi chạy Robot Simulation Container:**
   ```bash
   cd /Users/mac/Projects/captones/Libbot_Robot
   docker compose -f docker/compose.yaml --profile simulation up -d --build
   ```
   *(Chi tiết tham số `world:=...`, `map:=...`, `spawn_x/y/yaw` xem thêm tại [SIMULATION.md](file:///Users/mac/Projects/captones/Libbot_Robot/SIMULATION.md)).*
4. **Kiểm tra & Debug trực quan:**
   - Mở `Libbot_FE` tại `/tasks` hoặc `/maps/1` (chế độ **Gazebo 3D** / **2D map**) để chạy thử các job thật: Book Guidance, Facility Guidance, Bookshelf Inventory, Library Patrol.
   - Kết nối **Foxglove Studio** vào `ws://localhost:8765` hoặc mở RViz để kiểm tra `/scan`, `/odom`, `/gazebo/ground_truth_pose`, local/global costmap và quỹ đạo MPPI.

### Mức 3: Hardware-in-the-Loop (HIL) giả lập Camera/QR/Patrol khi thiếu phần cứng biên
Trong lúc dev không có mạch IMX500 thật:
- Tạo một **Mock Scanner TCP Server** lắng nghe port `9011` (nói đúng giao thức JSON của `imx500_scanner_server.py`: `scan_qr`, `inspect_shelf`, `patrol_begin`, `patrol_detection`, `patrol_end`) và một **Mock Snapshot HTTP Server** trên port `9012` trả về ảnh JPEG tĩnh/quay vòng từ bộ dataset mẫu.
- Nhờ vậy, `robot_app` ở chế độ `real` hoặc `sim` đều test được trọn vẹn luồng **nhận diện sách nghiêng + quét QR + upload `inventory/evidence` & `patrol/evidence` lên Backend**.

---

## 3. Checklist Chuyển từ Sim sang Robot Thật (Deploy Checklist)

Trước khi kéo code mới lên Raspberry Pi 5 và chạy thực tế:

1. **Chuyển biến môi trường & Profile:**
   - Dùng `--profile hardware` (không dùng `--profile simulation`).
   - Đảm bảo `LIBOT_RUNTIME_ID=real`, `use_sim_time:=false`.
   - Kiểm tra `.env` có đúng `LIBOT_MQTT_HOST`, `LIBOT_MQTT_USERNAME=real`, `LIBOT_MQTT_PASSWORD`, `LIBOT_BACKEND_URL`, và file `mqtt-ca.crt`.
2. **Đồng bộ thông số Vật lý (Sim không phản ánh hết ma sát thật):**
   - Trong Gazebo, bánh mecanum lý tưởng hơn sàn gạch/thảm thật. Khi lên robot thật cần kiểm tra lại:
     - `vy_max` và `vy_std` trong `controller_profiles/mecanum/nav2.yaml`.
     - `MOTOR_MIN_PWM` (hiện `250`) trong `Libbot_STM32` nếu xe bị ì khi bắt đầu đi ngang.
     - Covariance trong `ekf.yaml` (độ tin cậy encoder `vx, vy` vs IMU `wz`).
3. **Chạy Dry-Run An toàn trên Robot Thật:**
   - **Bước A:** Đặt robot lên giá đỡ, test `manual_velocity` tiến/lùi/trái/phải/xoay và `manual_stop`.
   - **Bước B:** Hạ xuống sàn, chạy `start_navigation_mode` với bản đồ thật, gọi `set_initial_pose`, kiểm tra AMCL hội tụ (`LOCALIZED`) trong Foxglove (`ws://<pi-ip>:8765`).
   - **Bước C:** Gửi 1 goal ngắn (`1–2 m`) qua `start_navigation`, quan sát `collision_monitor` khi đưa vật cản vào trước mặt.
   - **Bước D:** Chạy thử 1 job kiểm kê 1 kệ ngắn và 1 job tuần tra ngắn, đối chiếu dữ liệu hiển thị trên `Libbot_FE`.
