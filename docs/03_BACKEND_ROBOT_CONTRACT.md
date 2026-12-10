# 03. Đặc tả Giao tiếp Backend ↔ Robot (Contract Chuẩn)

Để source robot mới sau khi refactor có thể **cắm vào chạy ngay với `Libbot_BE` và `Libbot_FE` / `Libbot_Mobile` mà không phải sửa Backend**, toàn bộ giao thức bên dưới phải được giữ nguyên 100%.

---

## 1. Kênh truyền tải

### 1.1. MQTT over TLS (Port `8883`, MQTT 3.1.1)
- Runtime ID (`{runtime}`): chính xác là `real` (robot thật) hoặc `sim` (Gazebo simulation).
- Tài khoản Mosquitto: `real` / `sim` (robot), `backend` (server), xác thực TLS bằng `ca.crt`.
- **Envelope chuẩn:**
  ```json
  {
    "messageId": "<uuid>",
    "runtimeId": "real",
    "operation": "<tên_operation>",
    "correlationId": "<uuid>",
    "sentAtUtc": "2026-12-09T08:00:00Z",
    "expiresAtUtc": "2026-12-09T08:00:10Z",
    "payload": { ... }
  }
  ```
- **Idempotency:** Do QoS 1 có thể gửi trùng gói, Robot phải cache các `correlationId` / `messageId` lệnh đã xử lý gần đây để trả lại kết quả cũ thay vì chạy lại workflow hoặc điều hướng.

| Topic | Chiều | QoS | Mục đích |
| --- | --- | --- | --- |
| `libot/v1/{runtime}/backend/command` | BE → Robot | 1 | Gửi lệnh điều khiển, mode, workflow JSON |
| `libot/v1/{runtime}/robot/command-reply` | Robot → BE | 1 | Kết quả thực thi command (cùng `correlationId`) |
| `libot/v1/{runtime}/robot/telemetry` | Robot → BE | 0 | Pose, vận tốc, pin, trạng thái Nav2/AMCL/SLAM (~5 Hz) |
| `libot/v1/{runtime}/robot/map` | Robot → BE | 1 | OccupancyGrid JSON khi mapping hoặc load map |
| `libot/v1/{runtime}/robot/camera` | Robot → BE | 0 | Raw JPEG bytes stream camera live |
| `libot/v1/{runtime}/robot/status` | Robot → BE | 1 (Retained) | `{"status":"online"|"offline","runtimeId":"..."}` (kèm LWT) |
| `libot/v1/{runtime}/robot/rpc-request` | Robot → BE | 1 | Gọi API Backend qua operation allowlist |
| `libot/v1/{runtime}/robot/event` | Robot → BE | 1 | Callback tiến độ & kết thúc job (`job.execution.*`) |
| `libot/v1/{runtime}/backend/rpc-reply` | BE → Robot | 1 | Kết quả RPC / Event từ Backend |

### 1.2. HTTP Media Upload (`LIBOT_BACKEND_URL`)
- Ảnh chụp bằng chứng kiểm kê (`inventory/evidence`) và tuần tra (`patrol/evidence`) đi qua **HTTP POST** tới Backend.
- Trước khi upload, Robot gọi MQTT RPC `media.upload-token` để lấy `accessToken` (JWT ngắn hạn có role Robot) và gắn header `Authorization: Bearer <token>`.

---

## 2. Danh sách Lệnh từ Backend (`backend/command`)

### 2.1. Điều khiển Hệ thống, Bản đồ & Di chuyển

| Command (`payload.command`) | Tham số chính | Hành vi yêu cầu |
| --- | --- | --- |
| `start_mapping` | — | Chuyển sang chế độ SLAM Mapping, dừng Nav2 nếu đang chạy |
| `stop_mapping` | — | Dừng SLAM Mapping, gửi lệnh dừng motor |
| `start_autonomous_mapping` | — | Chạy SLAM + Nav2 + `frontier_explorer` |
| `stop_autonomous_mapping` | — | Dừng autonomous mapping & dừng motor |
| `save_map` | `file_stem` | Lưu map `.pgm` + `.yaml` và trả metadata |
| `start_navigation_mode` | `map_path`, `map_id`, `zones` | Sinh mask keepout/speed từ `zones`, khởi chạy Nav2 + AMCL |
| `stop_navigation_mode` | — | Dừng Nav2, đặt `localizationState = "UNLOCALIZED"` |
| `update_navigation_zones` | `zones` | Cập nhật lại keepout/speed masks khi bản đồ đang chạy |
| `set_initial_pose` | `pose: {x, y, theta}` | Gửi `/initialpose` cho AMCL, chờ hội tụ (`LOCALIZED`), tự động về điểm `WAIT`/`PARK` nếu cấu hình |
| `start_navigation` | `goal_id`, `target: {x, y, theta}`, `speed_mode`, `timeout_sec` | Gửi goal tới Nav2 `NavigateToPose` |
| `cancel_navigation` | `command_id` | Hủy goal Nav2 đang chạy |
| `manual_velocity` | `vx`, `vy`, `wz` (hoặc `linear_x`, `linear_y`, `angular_z`) | Lái tay trực tiếp (ưu tiên cao hơn Nav2) |
| `manual_stop` | `resume_navigation` | Dừng khẩn cấp motor, xác nhận STM32 ack; khôi phục Nav2 nếu cần |
| `start_camera_stream` | `fps` | Bắt đầu đẩy JPEG frame lên `robot/camera` |
| `stop_camera_stream` | — | Dừng stream camera |
| `inspect_shelf` | `with_overlay` | Chụp & phân tích kệ qua IMX500/ONNX trả kết quả tức thời |
| `get_simulation_speed` / `set_simulation_speed` | `multiplier` | Chỉ dành cho runtime `sim` |

### 2.2. Quản lý Workflow & Job

| Command | Tham số chính | Hành vi yêu cầu |
| --- | --- | --- |
| `preflight_workflow` | `require_hardware`, `allow_active_workflow`, `require_robot_ui` | Kiểm tra robot sẵn sàng nhận job (nav, localization, scanner, UI, không kẹt job) |
| `start_workflow` | `execution_id`, `task_id`/`job_id`, `workflow_type`, `steps`, `initial_context` | Chấp nhận (`ACCEPTED`) và chạy workflow bất đồng bộ trên robot |
| `start_auto_charge` | Như `start_workflow` (chỉ `real`) | Đặt cờ preempt ở ranh giới step an toàn nếu đang chạy job khác, sau đó chạy workflow sạc |
| `cancel_workflow` | `execution_id` | Hủy job đang chạy, dừng chuyển động, báo `CANCELLED` |
| `submit_event` | `event_type`, `data`/`value`, `execution_id` | Đẩy sự kiện tương tác (VD: `USER_TOUCH`, `BARCODE_SCANNED`) vào bước `WAIT` |
| `get_execution` | `execution_id` | Trả trạng thái snapshot của job (`currentStep`, `expectedEventType`, `allowedValues`, ...) |

---

## 3. Telemetry Schema (`robot/telemetry`)

Backend & Frontend (`LiveJobDetail`) dựa vào các trường JSON sau (camelCase):

```json
{
  "timestamp": "2026-12-09T08:00:00+00:00",
  "pose": { "x": 0.0, "y": 0.0, "theta": 0.0 },
  "twist": { "linearX": 0.0, "linearY": 0.0, "angularZ": 0.0 },
  "batteryUpdated": true,
  "battery": 87.5,
  "localizationState": "UNLOCALIZED | LOCALIZING | LOCALIZED",
  "navigationState": "IDLE | NAVIGATING | SUCCEEDED | FAILED | CANCELLED",
  "activeGoalId": null,
  "plannedPath": [],
  "error": null,
  "mappingActive": false,
  "navigationActive": true,
  "autonomousMappingState": "IDLE | EXPLORING | COVERAGE_COMPLETE | STOPPED | ERROR",
  "autonomousMappingMessage": null,
  "navigationReady": true,
  "navigationModeState": "STOPPED | FETCHING_MAP | READY | ERROR",
  "activeMapId": "<map-uuid>"
}
```

---

## 4. RPC Operations & Job Events

- **Job Events (`robot/event`):**
  - `job.execution.state`: gửi mỗi khi đổi step hoặc hoàn thành/lỗi step (`ACCEPTED`, `QUEUED`, `STEP_STARTED`, `STEP_COMPLETED`, `STEP_FAILED`, `CANCELLED`).
  - `job.execution.completed`: gửi khi kết thúc toàn bộ job (`COMPLETED`, `FAILED`, `CANCELLED`).
- **Allow-listed RPC (`robot/rpc-request`):**
  - Bản đồ: `maps.latest`, `maps.get`, `maps.zones`, `maps.endpoints`
  - Hướng dẫn sách/tiện ích: `books.search`, `books.get`, `books.feedback`, `facilities.search`, `facilities.get`, `facilities.feedback` (và bản `simulation.*`)
  - Kiểm kê: `inventory.scan`, `inventory.report`, `inventory.action`, `inventory.visual-check`
  - Tuần tra: `patrol.observation`, `patrol.report`, `patrol.action`, `patrol.capture-simulation`
  - Media: `media.upload-token`

---

## 5. Hợp đồng Workflow Steps từ Backend

Robot phải thực thi được 10 loại step chuẩn và cơ chế điều hướng rẽ nhánh:
- **Step types:** `MOVE`, `SCAN`, `PROCESS_DATA`, `EVALUATE`, `DISPLAY`, `WAIT`, `NOTIFY`, `OPEN_CAMERA`, `CAPTURE_IMAGE`, `END`.
- **Transitions:** `on_success`, `on_error`, `on_timeout`, `on_true`, `on_false`, `on_event`, `on_cancel`.
- **Variable resolution & Output mapping:** Hỗ trợ cú pháp `${variable_name}` trong params và `output_mapping` để lưu kết quả step vào ngữ cảnh chạy job.
- **Post-job behavior:** Sau khi hoàn tất job vật lý (`real`) thành công hoặc lỗi (không phải `cancelled` hay `auto_charge`), robot tự động quay về endpoint `WAIT` / `WAIT POINT` (hoặc `PARK` duy nhất) của bản đồ hiện tại.
