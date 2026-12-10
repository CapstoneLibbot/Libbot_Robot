# 10. Chuẩn hóa Workflow Contract giữa Backend (`Libbot_BE`) & Robot (`Libbot_Robot`)

Tài liệu này định nghĩa **Workflow Execution Contract** linh hoạt giữa Backend và Robot, cho phép team thêm/sửa các step nghiệp vụ mới trên Backend mà không cần sửa code điều phối bên Robot.

---

## 1. Kiến trúc tổng thể

- **Backend (`Libbot_BE`)** gửi toàn bộ DAG `steps` + `initial_context` xuống Robot qua lệnh MQTT `start_workflow`.
- **Robot (`WorkflowRunner`)** thực thi DAG cục bộ, quản lý `Blackboard` (hỗ trợ biến phẳng và dot-path như `${current_path.target}`), điều phối `MOVE` / `SCAN` vào tầng `skills/`, và chuyển tiếp các bước `PROCESS_DATA` về Backend qua MQTT RPC.

---

## 2. Chuẩn hóa từng loại Step

### 2.1. `PROCESS_DATA` (Generic Backend RPC)
Backend khai báo `operation` (tên MQTT RPC route) và `action` + `payload`:

```json
{
  "id": "P10",
  "type": "PROCESS_DATA",
  "name": "PATROL_SCOPE",
  "params": {
    "operation": "patrol.action",
    "action": "PATROL_SCOPE",
    "payload": {
      "job_id": "${job_id}",
      "runtime_id": "${runtime_id}",
      "map_id": "${map_id}"
    }
  },
  "output_mapping": {
    "data.map_id": "map_id",
    "data.target_endpoints": "target_endpoints"
  },
  "transitions": { "on_success": "P20", "on_error": "P85" }
}
```

- Khi `operation` được khai báo, Robot tự động đóng gói `{"jobId", "runtimeId", "action", "payload", "idempotencyKey"}` và gửi `mqtt.request_operation(operation, envelope)`.
- Nếu thiếu `operation` (workflow cũ), Robot fallback suy luận theo prefix `action` (`*PATROL*` → `patrol.action`, `*INVENTORY*` → `inventory.action`).
- Kết quả trả về được chuẩn hóa thành `{"status": "SUCCEEDED", "data": result["data"]}` để `output_mapping` trích xuất trực tiếp qua `data.<field>`.

### 2.2. `MOVE` (Policy / Skill-driven Routing)
Thay vì tạo nhiều step type riêng lẻ, Backend dùng chung `type: "MOVE"` và truyền `skill` hoặc policy flags:

- `skill: "patrol"` hoặc `obstacle_policy: "DETECT_AND_WAIT"` hoặc `speed_mode: "PATROL"` → `PatrolSkill` (chờ vật cản tạm thời, chụp bằng chứng gửi `/api/workflow-data/patrol/evidence`, báo `patrol.observation`, hỗ trợ `continue_on_failure`).
- Mặc định (`WAIT_RESUME`, `REROUTE`, di chuyển thường) → `NavigateSkill`.

**Output schema thống nhất trả về Blackboard:**
- `move_status`: `"COMPLETED" | "BLOCKED" | "FAILED" | "CANCELLED"`
- `observations`: danh sách sự cố/quan sát (không chứa raw `image_bytes`)
- `actual_distance_m`: số thực (`float`)
- `final_pose`: `{"x", "y", "theta"}`
- `message`: mô tả ngắn

### 2.3. `EVALUATE` (Biểu thức rẽ nhánh)
Hỗ trợ chuẩn Backend (`left`, `operator`, `right`) với các toán tử:
- `EQUAL` / `EQUALS`, `NOT_EQUAL` / `NOT_EQUALS`, `GREATER_THAN`, `GREATER_THAN_OR_EQUAL`, `LESS_THAN`, `LESS_THAN_OR_EQUAL`, `IN`.
- Vẫn giữ fallback cho dạng `variable` / `expected` (`equals`, `not_empty`, `truthy`).

### 2.4. `output_mapping` & `Blackboard`
- Chiều ánh xạ thống nhất: **`"<source_path_trong_result>": "<tên_biến_blackboard>"`**.
- `Blackboard.get()` và `WorkflowRunner._apply_output_mapping()` hỗ trợ cả key phẳng lẫn dot-path (`data.current_path`, `current_path.target`, `current_path.from_endpoint.endpoint_id`).
