# 11. Đặc tả Phát hiện Sách rớt, Chụp ảnh Vật cản Không khựng & Báo cáo Tuần tra Mở rộng

Tài liệu này là bản thiết kế chuẩn để đồng bộ và nâng cấp luồng **Tuần tra Thư viện (`library-patrol`)** trên cả 3 thành phần: **`Libbot_Robot`**, **`Libbot_BE`** và **`Libbot_FE`**.

---

## 1. Bối cảnh & Các điểm nghẽn hiện tại

### 1.1. Bối cảnh phần cứng & môi trường thực tế
- **LiDAR 2D (`RPLIDAR A1M8`)** được lắp ở tầng trên của thân robot, trong khi **sách/hộp sách rớt** nằm sát mặt sàn hành lang (thấp hơn mặt phẳng quét LiDAR) và thường có kích thước nhỏ.
- **Cảm biến siêu âm (`HC-SR04`)** phát hiện được vật cản tầm thấp nhưng **không có ngữ nghĩa** (không phân biệt được sách rớt với chân người hay thùng hàng).
- **AI Camera `IMX500` góc thấp** là cảm biến duy nhất nhận diện được đúng ngữ nghĩa **sách rớt trên sàn (`FALLEN_BOOK`)**, đồng thời có thể đọc được mã QR dán trên hộp sách nếu ở khoảng cách đủ gần.

### 1.2. Các khoảng trống trong code hiện tại cần xử lý
1. **`PatrolSkill` bỏ sót sách rớt nếu robot né thành công:** Trong `robot_app/skills/patrol_skill.py` và `_RosPatrolMonitorAdapter` (`robot_app/main.py`), robot chỉ chụp ảnh sự cố khi `navigate(target)` thất bại (`PATROL_BLOCKED`). Nếu Nav2 + MPPI né qua cuốn sách rớt và tới đích (`COMPLETED`), cuốn sách rớt không hề được ghi nhận.
2. **Logic chụp ảnh vật cản cũ gây khựng robot:** Trong `robot_app/hardware/patrol_obstacle_monitor.py`, khi gặp vật cản, robot gọi `on_blocked()` hủy goal Nav2, đứng chờ `BLOCKED_AFTER_SEC = 5.0s` rồi mới chụp ảnh và upload đồng bộ (`timeout 12s`). Điều này làm robot bị khựng, mất tính linh hoạt của MPPI Omni.
3. **Lệch contract upload ảnh ở `PatrolSkill`:** `PatrolSkill._report_incident()` đang gọi `media_client.post_bytes("/api/workflow-data/patrol/evidence", ...)` (raw bytes), trong khi Backend (`WorkflowDataController.RecordPatrolEvidence`) yêu cầu JSON `PatrolEvidenceRequest` (như `PatrolEvidenceUploader` trong `robot_app/hardware/patrol_evidence.py`). Ngoài ra `actual_distance_m` trong `PatrolSkill` đang bị hardcode `0.0`.
4. **Báo cáo tuần tra lưu DB quá mỏng:** Trong `PatrolActionsController.GenerateReportAsync` (`Libbot_BE`), các chỉ số tổng quan (`plannedEndpointCount`, `visitedEndpointCount`, `skippedEndpointCount`, `coveragePercent`, ...) chỉ gửi qua SignalR `PatrolCompletedNotification` rồi trôi mất, còn `PatrolReport.Data` lưu DB chỉ chứa `{ images, observations }`. Giao diện `PatrolReportView` (`Libbot_FE`) hiện chưa có độ phủ tuyến, chưa có lộ trình theo chặng, chưa render ảnh bằng chứng và chưa ghim vị trí sự cố lên bản đồ.

---

## 2. Kiến trúc Tuần tra Thông minh (`Libbot_Robot`)

Nguyên tắc cốt lõi: **Tách tuyệt đối luồng Điều khiển & Né tránh (Control/Nav2 MPPI) khỏi luồng Nhận thức & Chụp ảnh Bằng chứng (Perception/Upload).**

```mermaid
flowchart LR
    subgraph Control["Luồng Điều khiển (Real-time, không bị chặn)"]
        Nav2["Nav2 + MPPI Omni"] --> TwistMux["twist_mux -> /cmd_vel"]
        Sensors["LiDAR + 4x HC-SR04 + Collision Monitor"] --> Nav2
    end

    subgraph Perception["Luồng Nhận thức & Chụp ảnh (Async, Zero-stop)"]
        Cam["IMX500 Ring Buffer (latest JPEG trong RAM)"]
        FallenDet["Fallen-Book Detector (async loop)"]
        ObsTrig["Obstacle Event Watcher (Avoided vs Blocking)"]
        Cam --> FallenDet
        Cam --> ObsTrig
        Sensors --> ObsTrig
    end

    subgraph Evidence["Hàng đợi Bằng chứng (Background Thread)"]
        Latch["Spatial Latch / Deduplication"]
        Queue["Async Upload Queue (retry)"]
        Latch --> Queue
        Queue -->|POST /api/workflow-data/patrol/evidence| BE["Libbot_BE + R2 Storage"]
    end

    FallenDet -->|FALLEN_BOOK + pose| Latch
    ObsTrig -->|OBSTACLE_AVOIDED / OBSTACLE_BLOCKING + pose| Latch
```

### 2.1. Phát hiện Sách rớt trên đường (`FALLEN_BOOK`)
- **Chạy song song khi đang tuần tra:** Khi `PatrolSkill` bắt đầu di chuyển trên chặng (`MOVE`), bật luồng vision nền (tần suất 2–5 Hz tùy tải CPU/IMX500) để kiểm tra sách rớt trên sàn.
- **Không dừng xe:** Khi phát hiện `FALLEN_BOOK` vượt ngưỡng tin cậy (`confidence >= threshold`, ví dụ `0.65`) và ổn định qua `N` frame liên tiếp (ví dụ `2` frame):
  1. Lấy ngay `jpeg` của frame đó từ RAM.
  2. Lấy `robot_pose = {x, y, theta}` tại thời điểm chụp từ `ros_node.pose` (AMCL + EKF).
  3. Tính `object_pose = {x, y}` ước lượng trên bản đồ (dựa trên khoảng cách chiếu từ bounding box/góc camera cố định hoặc tia cảm biến phía trước theo hướng `theta`).
  4. **Opportunistic QR decode:** Chạy `decode_qr_codes` nhanh trên vùng crop của hộp sách (không dừng xe). Nếu đọc được, gắn `qr_code` vào metadata để thủ thư biết chính xác đầu sách nào bị rớt.
  5. Kiểm tra **Spatial Latch** (bán kính `0.6–0.8 m` cho cùng `category` trong cùng `execution_id`): nếu chưa có báo cáo nào gần tọa độ `object_pose` (hoặc `robot_pose`), đẩy vào hàng đợi upload và thêm vào danh sách `observations` của chặng.

### 2.2. Chụp ảnh Vật cản Không làm khựng Robot
Thay vì hủy goal và đứng chờ `5s` cho mọi vật cản, hệ thống phân cấp thành 2 trạng thái:

1. **Vật cản né được (`OBSTACLE_AVOIDED`, severity: `LOW` / `MEDIUM`):**
   - **Điều kiện kích hoạt:** LiDAR (so sánh với bản đồ tĩnh như `patrol_lidar.py`) hoặc `HC-SR04` phát hiện vật cản mới nằm trong hành lang đường đi (`corridor_m`), **và/hoặc** MPPI phải đánh lái/giảm tốc né vật cản, nhưng robot vẫn tiếp tục di chuyển.
   - **Hành động:** Copy ngay frame JPEG mới nhất từ RAM (`< 2 ms`) + `robot_pose` + `sensor_sources` → đẩy vào Async Upload Queue → **Nav2/MPPI tiếp tục chạy mượt, không dừng 1 ms nào**.
   - **Chống nhòe (Motion Blur):** Đặt shutter speed/exposure đủ nhanh trong điều kiện ánh sáng thư viện và ưu tiên chọn frame trong ring buffer (2–3 frame gần nhất) có tốc độ góc `|angularZ|` nhỏ nhất.
   - **Spatial Latch:** Bán kính `0.8–1.0 m` để không chụp lặp lại cùng một vật cản trong lúc robot đang lách qua.

2. **Vật cản gây tắc hoàn toàn (`OBSTACLE_BLOCKING`, severity: `HIGH`):**
   - **Điều kiện kích hoạt:** Robot không thể tự lách qua (Nav2 vào recovery hoặc tiến độ dịch chuyển `< 0.05 m` trong `3–5s` liên tục dù đường vẫn có mục tiêu).
   - **Hành động:** Lúc này robot vốn dĩ đã phải dừng vì kẹt → chụp 1 frame rõ nét khi đang đứng yên, gửi bằng chứng `OBSTACLE_BLOCKING` (`notify_librarian: true`), sau đó xử lý `SKIPPED` cho waypoint hiện tại (nếu `continue_on_failure = true`) và chuyển sang waypoint tiếp theo.

### 2.3. Chuẩn hóa dữ liệu đầu ra của `PatrolSkill`
Cần cập nhật `PatrolSkill` (`robot_app/skills/patrol_skill.py`) để:
- Tính **`actual_distance_m` thực tế** từ tích lũy quãng đường odometry (`/odom` hoặc khoảng cách các mẫu pose) trong suốt quá trình thực hiện waypoint, không hardcode `0.0`.
- Ghi nhận **`duration_sec`**, **`avoided_obstacles_count`**, **`battery_start_pct`**, **`battery_end_pct`** (nếu có `/battery_state`).
- Đảm bảo mọi ảnh bằng chứng đều đi qua **JSON contract `PatrolEvidenceRequest`** (`POST /api/workflow-data/patrol/evidence`) từ Async Upload Queue, không chặn luồng workflow chính.
- Trả về `observations` (không chứa raw `image_bytes`) gồm `evidence_id`, `category`, `severity`, `object_label`, `confidence`, `qr_code`, `robot_pose`, `object_pose`, `sensor_sources`, `observed_at_utc`, `upload_status`.

---

## 3. Phân chia Trách nhiệm: Robot vs Backend

**Quyết định kiến trúc:** **Backend (`Libbot_BE`) là `Source of Truth` tổng hợp và lưu trữ Báo cáo Tuần tra (`PatrolReport`). Robot (`Libbot_Robot`) là nơi thu thập và đẩy dữ liệu thực thi thô.**

| Thành phần | Trách nhiệm chính | Lý do |
| :--- | :--- | :--- |
| **`Libbot_Robot`** | • Thực thi tuần tra từng chặng, giữ an toàn chuyển động.<br>• Chạy AI Camera & sensor fusion phát hiện `FALLEN_BOOK`, `OBSTACLE_AVOIDED`, `OBSTACLE_BLOCKING`.<br>• Upload ảnh JPEG + metadata lên `/api/workflow-data/patrol/evidence` qua Async Queue.<br>• Trả kết quả từng chặng (`move_status`, `actual_distance_m`, `duration_sec`, `observations`, `telemetry_summary`) về Workflow Runner để gọi `CLASSIFY_PATROL_OBSERVATIONS` & `UPDATE_PATH_COVERAGE`. | Robot có thể hết pin (`auto_charge`), mất Wi-Fi hoặc crash giữa chừng; không nên giữ trạng thái báo cáo cuối phiên chỉ ở bộ nhớ robot. |
| **`Libbot_BE`** | • Lưu trữ toàn bộ event từng chặng (`PATROL_OBSERVATION`, `PATROL_PATH_COVERAGE`, `PATROL_ENDPOINT_CAPTURE`).<br>• Gắn ngữ cảnh nghiệp vụ (tên Map, Floor, tên Endpoint/Kệ, thông tin Job).<br>• Tại `GENERATE_PATROL_REPORT` (dù `COMPLETED`, `PARTIAL` hay `FAILED`): tổng hợp đầy đủ **4 tầng dữ liệu** vào `PatrolReport.Data` và đẩy `PatrolCompletedNotification` qua SignalR. | Đảm bảo luôn có báo cáo nhất quán, truy vết được lịch sử, hỗ trợ thủ thư đánh dấu xử lý (`OPEN` → `RESOLVED`). |

---

## 4. Đặc tả Schema Báo cáo Tuần tra Mở rộng (`PatrolReport.Data`)

Báo cáo tuần tra được chuẩn hóa thành **4 tầng** trong `PatrolReport.Data` (JSON) để vừa phục vụ xem nhanh tổng quan, vừa phục vụ điều tra chi tiết:

```json
{
  "schema_version": "2.0",
  "summary": {
    "job_id": "uuid",
    "execution_id": "string",
    "runtime_id": "real",
    "map_id": "uuid",
    "map_name": "Tầng 2 - Khu A",
    "status": "PARTIAL",
    "started_at_utc": "2026-12-10T10:00:00Z",
    "completed_at_utc": "2026-12-10T10:12:30Z",
    "duration_sec": 750,
    "planned_endpoints": 6,
    "visited_endpoints": 5,
    "skipped_endpoints": 1,
    "planned_paths": 6,
    "covered_paths": 5,
    "coverage_percent": 83.33,
    "total_distance_m": 42.6,
    "battery_start_pct": 88.0,
    "battery_end_pct": 79.5,
    "anomaly_counts": {
      "fallen_books": 2,
      "obstacles_avoided": 3,
      "obstacles_blocking": 1,
      "leaning_books": 0,
      "other_warnings": 0
    },
    "total_evidence_images": 6
  },
  "paths": [
    {
      "path_id": "P1",
      "from_endpoint_id": "uuid",
      "from_endpoint_name": "Trạm sạc",
      "to_endpoint_id": "uuid",
      "to_endpoint_name": "Đầu kệ A1",
      "status": "COVERED",
      "duration_sec": 115,
      "actual_distance_m": 8.4,
      "avoided_obstacles_count": 1,
      "failure_message": null,
      "covered_at_utc": "2026-12-10T10:01:55Z"
    }
  ],
  "observations": [
    {
      "evidence_id": "uuid",
      "object_key": "patrol/2026-12-10/...",
      "upload_status": "UPLOADED",
      "category": "FALLEN_BOOK",
      "severity": "HIGH",
      "path_id": "P2",
      "nearest_endpoint_name": "Kệ A2",
      "robot_pose": { "x": 3.42, "y": 1.18, "theta": 1.57 },
      "object_pose": { "x": 3.45, "y": 1.95 },
      "object_label": "cardboard box",
      "confidence": 0.91,
      "qr_code": "BOOK-00123",
      "sensor_sources": ["camera"],
      "message": "Phát hiện sách rớt trên lối đi gần Kệ A2.",
      "resolution_status": "OPEN",
      "observed_at_utc": "2026-12-10T10:04:12Z"
    }
  ],
  "images": [
    {
      "evidence_id": "uuid",
      "object_key": "patrol/2026-12-10/...",
      "category": "FALLEN_BOOK",
      "observed_at_utc": "2026-12-10T10:04:12Z"
    }
  ],
  "diagnostics": {
    "amcl_relocalize_count": 0,
    "collision_brake_count": 1,
    "failed_uploads_count": 0
  }
}
```

### Giải thích các trường mở rộng quan trọng
- **`category` chuẩn hóa:**
  - `FALLEN_BOOK`: Sách/hộp sách rớt dưới sàn (severity: `HIGH`).
  - `OBSTACLE_AVOIDED`: Vật cản tạm thời hoặc vật cản robot đã tự né mượt (severity: `LOW` hoặc `MEDIUM`).
  - `OBSTACLE_BLOCKING`: Vật cản chắn kín lối đi khiến robot không qua được và phải skip waypoint (severity: `HIGH`).
  - `LEANING_BOOK`: Sách nghiêng/đổ trên kệ (nếu bật kiểm tra kệ trong lúc tuần tra).
- **`object_pose` vs `robot_pose`:** Lưu cả vị trí robot lúc chụp lẫn tọa độ ước lượng của vật thể trên map để Frontend có thể ghim đúng vị trí cần dọn/nhặt sách lên bản đồ.
- **`resolution_status` (`OPEN` / `RESOLVED` / `IGNORED`):** Cho phép thủ thư đánh dấu đã xử lý sự cố ngay trên báo cáo (tương tự luồng kiểm kê).

---

## 5. Checklist Triển khai theo từng Repo

### 5.1. `Libbot_Robot`
- [ ] Bổ sung **Zero-stop Frame Ring Buffer** và **Async Evidence Upload Queue** (dùng `PatrolEvidenceUploader` JSON contract, không dùng `post_bytes`).
- [ ] Tích hợp luồng **Async Fallen-Book Detection** chạy song song trong `PatrolSkill` khi đang `MOVE`, có `spatial_latch` chống spam, ước lượng `object_pose` và decode QR cơ hội nếu thấy rõ.
- [ ] Tách sự kiện vật cản thành `OBSTACLE_AVOIDED` (chụp on-the-fly không dừng xe) và `OBSTACLE_BLOCKING` (chỉ dừng/skip khi thực sự kẹt sau recovery).
- [ ] Tính `actual_distance_m`, `duration_sec`, `avoided_obstacles_count`, `battery_start_pct`/`battery_end_pct` thực tế trả về `WorkflowRunner`.

### 5.2. `Libbot_BE`
- [ ] Mở rộng `PatrolEvidenceRequest` / `WorkflowDataController.RecordPatrolEvidence` nhận thêm `object_pose`, `qr_code`, và các `category` mới (`OBSTACLE_AVOIDED`, `OBSTACLE_BLOCKING`, `FALLEN_BOOK`).
- [ ] Cập nhật `PatrolActionsController.UpdateCoverageAsync` lưu thêm `duration_sec`, `avoided_obstacles_count`.
- [ ] Cập nhật `PatrolActionsController.GenerateReportAsync` tổng hợp đủ 4 tầng (`summary`, `paths`, `observations`, `images`, `diagnostics`) vào `PatrolReport.Data` (không chỉ bắn qua SignalR).
- [ ] *(Tùy chọn)* Thêm endpoint `PATCH /api/reports/patrol/{reportId}/observations/{evidenceId}/resolve` để thủ thư đánh dấu `RESOLVED` / `IGNORED`.

### 5.3. `Libbot_FE`
- [ ] Cập nhật type `PatrolReportDetail` trong `src/lib/reportApi.ts` theo schema 4 tầng mới.
- [ ] Nâng cấp `PatrolReportView` trong `src/pages/reports/ReportsPage.tsx`:
  - Hiển thị thẻ KPI tổng quan (`Độ phủ %`, `Chặng hoàn tất/bỏ qua`, `Quãng đường`, `Thời gian`, `Sách rớt`, `Vật cản`).
  - Thêm bảng **Chi tiết lộ trình theo chặng** (`COVERED` / `SKIPPED`).
  - Render **ảnh bằng chứng** (qua `/api/workflow-data/patrol/evidence/{evidenceId}/download-url`) trực tiếp trong danh sách quan sát + nút phóng to.
  - Hiển thị tọa độ/ghim vị trí sự cố lên bản đồ (`LiveOccupancyMap`) khi click vào từng quan sát.

---

## 6. Tiêu chí nghiệm thu (Acceptance Criteria)

1. **Sách rớt trên sàn (như Ảnh 1 & 2):** Robot tuần tra đi ngang qua cuốn sách rớt — dù robot né qua và vẫn tới waypoint `COMPLETED` — vẫn phải phát hiện `FALLEN_BOOK`, chụp được 1–2 ảnh rõ nét (không spam), ghi nhận `robot_pose`/`object_pose` (và `qr_code` nếu đọc được) và xuất hiện trên báo cáo.
2. **Độ mượt khi gặp vật cản:** Robot gặp thùng hàng hoặc người chắn một phần hành lang phải tự lách qua mượt bằng MPPI mà **không bị đứng khựng `5s` chờ chụp ảnh/upload**. Ảnh vật cản vẫn được gửi bất đồng bộ về Backend.
3. **Báo cáo đầy đủ:** Sau khi job kết thúc (`COMPLETED`, `PARTIAL` hoặc `FAILED`), mở `PatrolReportView` thấy đầy đủ: tổng quan KPI, danh sách từng chặng đã đi/bị bỏ qua, danh sách quan sát kèm ảnh chụp thực tế và vị trí phát hiện.
