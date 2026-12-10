# 04. Kiến trúc Refactor `robot_app` — Sạch, Modular & Thông minh hơn

Tài liệu này định nghĩa kiến trúc mục tiêu cho ứng dụng Python `robot_app` nhằm loại bỏ tình trạng God Object, logic nghiệp vụ rò rỉ và các đoạn code chắp vá hiện tại, đồng thời giữ nguyên 100% tương thích với `Libbot_BE`.

---

## 1. Phân loại Code hiện tại: Giữ lại vs Refactor vs Nâng cấp

| Thành phần hiện tại | Đánh giá | Quyết định |
| --- | --- | --- |
| `ros2_ws/src/*` (`libbot_stm32`, `libot_bringup`, `libot_description`, `libot_mppi_critics`, `libot_range_layer`) | Nền tảng ROS 2 tốt | **GIỮ LẠI**, bổ sung cấu hình `ekf.yaml` & `twist_mux` |
| `robot_app/core/mqtt_transport.py` | Gọn, xử lý TLS/dedup/RPC chuẩn | **GIỮ LẠI** (tách thêm `BackendMediaClient` cho HTTP upload) |
| `robot_app/hardware/shelf_vision.py`, `books_v1.onnx`, `shelf_face.py`, `imx500_scanner_server.py` | Thuật toán AI & LiDAR fitting dùng được | **GIỮ LẠI** trong tầng `perception/` |
| `robot_app/runtime_gateway.py` (3.085 dòng) | God Object, ôm đồm mọi thứ | **XÓA / TÁCH NHỎ** thành các ROS 2 service & mode manager độc lập |
| `robot_app/core/workflow_engine.py` (1.265 dòng) | Chứa hardcode `_expand_inventory_workflow`, quản lý thread/state rối | **VIẾT LẠI** gọn thành `WorkflowRunner` + `CommandRouter` |
| `robot_app/steps/move.py` (510 dòng) & `scan.py` (663 dòng) | Trộn lẫn HAL, orchestration, patrol, inventory | **TÁCH** thành `skills/` (hành vi thông minh) + `steps/` (adapter mỏng) |
| `robot_app/core/context.py` | Dict tự do, dễ rò rỉ biến nội bộ (`_inventory_*`) | **NÂNG CẤP** thành `Blackboard` phân tách `public_vars` và `internal_state` |
| `speaker.py`, `ui_controller.py`, `qr_code_reader.py` | Rời rạc / stub | **CHUẨN HÓA** thành interface HAL thống nhất |

---

## 2. Kiến trúc Phân tầng Mới (`robot_app/`)

```text
robot_app/
├── main.py                        # Composition root: khởi tạo & nối các tầng
├── config/
│   └── settings.json              # Cấu hình runtime, MQTT, hardware, tuning
├── transport/
│   ├── mqtt_client.py             # MQTT TLS, RPC, Telemetry/Map/Camera pub (từ mqtt_transport.py)
│   ├── media_client.py            # HTTP upload ảnh/evidence kèm JWT từ media.upload-token
│   └── command_router.py          # Phân tuyến command từ Backend vào ModeManager / WorkflowRunner
├── state/
│   ├── robot_mode.py              # State Machine trung tâm (IDLE, MAPPING, NAVIGATING, EXECUTING_JOB, MANUAL, CHARGING, ERROR)
│   └── blackboard.py              # Typed state cho Job đang chạy (tách biệt biến workflow vs internal)
├── ros/
│   ├── ros_node.py                # Node rclpy duy nhất + executor
│   ├── process_manager.py         # Quản lý subprocess ROS 2 (SLAM, Nav2) sạch sẽ, có healthcheck
│   ├── nav2_client.py             # Wrapper ActionClient NavigateToPose, feedback, cancel, timeout
│   ├── localization_service.py    # AMCL pose, initial_pose, global localization recovery
│   ├── zone_mask_builder.py       # Sinh ảnh PGM keepout/speed filter từ zones Backend
│   ├── telemetry_publisher.py     # Gom pose/twist/pin/nav state → robot/telemetry (5 Hz)
│   ├── map_publisher.py           # Nhận /map + retry đẩy lên robot/map
│   └── camera_stream.py           # Đọc snapshot 9012 đẩy lên robot/camera
├── perception/
│   ├── imx500_client.py           # Giao tiếp TCP tới imx500_scanner_server (QR, detect sách, patrol)
│   ├── shelf_vision.py            # ONNX books_v1.onnx & phân tầng kệ
│   ├── shelf_face.py              # LiDAR RANSAC/line-fit tìm mặt kệ & khoảng cách
│   └── patrol_detector.py         # Theo dõi vật cản tầm gần (LiDAR + Range + Camera)
├── skills/                        # Tầng hành vi thông minh (có State Machine, Recovery, Preempt)
│   ├── base_skill.py
│   ├── navigate_skill.py          # Nav2 goal + retry/recovery + zone check
│   ├── shelf_sweep_skill.py       # Toàn bộ chu trình: tới kệ → căn LiDAR → quét từng đoạn 0.15m → AI evidence
│   ├── patrol_skill.py            # Di chuyển tuần tra + giám sát vật cản + replan thông minh
│   └── auto_charge_skill.py       # Preempt an toàn & điều hướng về dock sạc
├── workflow/
│   ├── runner.py                  # Thực thi DAG/transitions workflow từ Backend, báo state/completed
│   └── steps/                     # Adapter mỏng (~30-80 dòng/file) ánh xạ Step JSON → Skills/Services
└── hal/
    ├── audio.py                   # TTS / loa thông báo
    ├── display.py                 # Màn hình tương tác & sự kiện chạm
    └── motion_safety.py           # Phanh khẩn cấp /cmd_vel
```

---

## 3. Robot Mode State Machine (Giải quyết xung đột trạng thái)

Thay vì dùng hàng chục biến cờ boolean trong `runtime_gateway.py`, mọi chuyển đổi chế độ đi qua một **State Machine** duy nhất:

```text
          ┌──────────────► MAPPING (SLAM / Autonomous)
          │
IDLE ─────┼──────────────► MANUAL (lái tay qua twist_mux)
          │
          ├──(start_navigation_mode + initial_pose)──► READY (Nav2 + AMCL LOCALIZED)
                                                          ├──► NAVIGATING (goal đơn)
                                                          ├──► EXECUTING_JOB (Workflow/Skill)
                                                          └──► CHARGING (Auto-charge preempt)
```

- **Quy tắc chuyển trạng thái rõ ràng:**
  - Chuyển sang `MAPPING` tự động dừng `Nav2` và hủy job (nếu được phép).
  - `MANUAL` không cần giết `Nav2` nếu dùng `twist_mux` — chỉ giành quyền ưu tiên `/cmd_vel`, nhả ra là `Nav2` sẵn sàng ngay.
  - `EXECUTING_JOB` chỉ chạy khi `READY` (hoặc chế độ `sim` / step không cần di chuyển).

---

## 4. Làm sao để Robot "Thông minh hơn" trong tầng `skills/`?

1. **Định vị & Phục hồi thông minh (`LocalizationService` + `NavigateSkill`):**
   - Tích hợp **EKF (`robot_localization`)** trộn encoder + BNO055 IMU để odometry không bị trôi khi bánh mecanum trượt.
   - Phát hiện khi độ lệch AMCL covariance tăng vọt hoặc bị kẹt lâu → chủ động kích hoạt **Global Localization** hoặc **Clear Costmap / Spin recovery** có kiểm soát thay vì treo chờ timeout.
2. **Quét kệ tự thích nghi (`ShelfSweepInventorySkill`):**
   - Không còn hack `_expand_inventory_workflow` trong `WorkflowEngine`. Khi gặp cặp nghiệp vụ quét kệ, `ShelfScanStep` ủy quyền toàn bộ cho `ShelfSweepInventorySkill`.
   - Skill tự quản lý: đi tới đầu kệ → dùng `shelf_face` căn song song & giữ khoảng cách chuẩn (`0.40 m`) → tịnh tiến ngang mượt theo đoạn `0.15 m` → đồng bộ quét QR 2 tầng + chạy `books_v1.onnx` gửi bằng chứng → tự dừng nếu mất LiDAR/kệ lệch quá ngưỡng.
3. **Tuần tra chủ động (`PatrolSkill`):**
   - Kết hợp `collision_monitor` (phanh phần cứng tức thời) + `ExpiringRangeLayer` (siêu âm thấy vật thấp/mặt bàn) + `PatrolDetector` (IMX500 nhận diện vật cản & chụp bằng chứng gửi Backend).
   - Phân biệt được vật cản tạm thời (người đi qua → chờ 3–5s rồi đi tiếp) vs vật cản cố định (xe đẩy chắn lối → chụp ảnh báo cáo + replan đường khác).
4. **Preemption & An toàn Pin (`AutoChargeSkill`):**
   - Khi pin yếu, chỉ đánh dấu preempt; `Skill` đang chạy tự hoàn tất bước an toàn (đóng detector, dừng motor, lưu kết quả dở dang) rồi mới nhường quyền cho `AutoChargeSkill`.

---

## 5. Lộ trình Refactor & Trạng thái Hiện tại

- [x] **Pha 1 — Nền tảng ROS 2 & State Estimation:** Hoàn thiện [ekf.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_bringup/config/ekf.yaml) (Encoder + BNO055), parameter hóa [stm32_bridge.py](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libbot_stm32/libbot_stm32/stm32_bridge.py) (`publish_tf`, auto-reconnect, [stm32_bridge.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_bringup/config/stm32_bridge.yaml)), thêm [twist_mux.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_bringup/config/twist_mux.yaml) và đấu nối vào launch/Docker. *(Xác nhận trên `Libbot_STM32`: không có xung đột `PD12` ở firmware thật).*
- [x] **Pha 2 — Tách `runtime_gateway.py`:** Đã tách `RobotModeMachine`, `Blackboard`, `ProcessManager`, `ZoneMaskBuilder`, `TelemetryPublisher`, `MapPublisher`, `CameraStreamService`, `Nav2Client`, `LocalizationService`, `BackendMediaClient`, `CommandRouter`.
- [x] **Pha 3 — Tầng `skills/` & `workflow/runner.py`:** Đã viết `NavigateSkill`, `ShelfSweepInventorySkill`, `PatrolSkill`, `AutoChargeSkill`, `WorkflowRunner` + thin adapters; xóa `runtime_gateway.py`, `workflow_engine.py`, `steps/` cũ và `68/68` unit/contract tests pass trong `docker-ros2-simulation`.
- [x] **Pha 4 — Đấu nối `main.py` & Business Logic:** Đã nối `RobotApplication` ([main.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/main.py)) với `RosRuntimeNode` (`MultiThreadedExecutor`) và 4 quy tắc nghiệp vụ bên dưới.

---

## 6. Quy tắc Business Logic đã chốt & Việc còn lại

### 6.1. Quy tắc Business Logic (đã triển khai & có unit test)
1. **Kiểm kê nhiều kệ (`ShelfSweepInventorySkill`):** Nếu 1 kệ gặp lỗi (tiếp cận/căn LiDAR/scanner), ghi nhận lỗi kệ đó và báo `inventory.report` lên Backend, sau đó **đi tiếp các kệ còn lại** thay vì dừng cả job.
2. **Tuần tra (`PatrolSkill`):** Gặp vật cản tạm thời thì chờ rồi đi tiếp; gặp vật cản cố định chắn kín thì chụp ảnh gửi `/api/patrol/evidence` + báo `patrol.observation` qua RPC, rồi **bỏ qua waypoint bị tắc để tuần tra tiếp**.
3. **Sau khi kết thúc job (`RobotApplication`):** Áp dụng cho **cả `real` và `sim`** — tự động quay về endpoint `WAIT` / `WAIT POINT` / `PARK` khi job kết thúc `COMPLETED` hoặc `FAILED` (trừ `CANCELLED` và `auto_charge`).
4. **Tự bảo vệ pin (`AutoChargeSkill`):** Nghe lệnh `start_auto_charge` (preempt an toàn) từ Backend, đồng thời tự kích hoạt `AutoChargeSkill` nếu pin xuống dưới `15%` khi robot đang ở trạng thái `IDLE` / `READY`.

### 6.2. Việc còn lại trước khi nghiệm thu cuối
- [x] **Hoàn thiện lời gọi ROS 2 / RPC thực tế trong `main.py`:** Đã nối `_cmd_save_map` với `/slam_toolbox/save_map`, `_cmd_start_navigation` với `NavigateToPose.send_goal_async`, gắn `_RosPatrolMonitorAdapter` (dữ liệu `/range_limited/*`, `/scan` + snapshot camera) vào `PatrolSkill`, nối `_cmd_inspect_shelf` / `CAPTURE_IMAGE` với `analyze_shelf_frame` & `BackendMediaClient`, và hoàn thiện `PROCESS_DATA` (RPC) / `EVALUATE` (so khớp biểu thức). (`70/70` tests pass trong `docker-ros2-simulation`).
- [ ] **Nghiệm thu Gazebo Live (`--profile simulation up`):** Chạy nối `Libbot_BE` + MQTT broker + `Libbot_FE` để kiểm thử di chuyển 3D end-to-end.
- [ ] **Phần cứng & Firmware thật (`01`, `02`, `08`):** Sửa mắt siêu âm `/range/left` (`PC2`/`PC3`), test bánh trên giá đỡ, đo chốt kích thước trục bánh thật vào URDF, và làm mềm `Robot_ApplySafety()` trong `Libbot_STM32/Core/Src/robot.c`.
