# 07. Đặc tả Trí thông minh & Năng lực Tự chủ Mục tiêu (Target Autonomy Spec)

Tài liệu này định nghĩa rõ **robot dự kiến sẽ thông minh như thế nào sau khi refactor xong** và đưa ra **tiêu chí nghiệm thu (Acceptance Criteria)** cụ thể cho từng năng lực dựa trên phần cứng hiện có (`RPLIDAR A1M8`, `GY-BNO055 IMU`, `4× Encoder`, `4× HC-SR04`, `AI Camera IMX500`, `INA226`, `4× Mecanum`).

---

## 1. Tự định vị chuẩn & Tự phục hồi khi lạc vị trí (EKF + AMCL Global Localization)

| Hạng mục | Trước Refactor (Hiện tại) | Sau Refactor (Mục tiêu) |
| --- | --- | --- |
| **Odometry** | Chỉ dùng encoder → trượt bánh mecanum là lệch pose, xoay nhiều bị trôi góc. | Trộn **Encoder (`/odom`) + IMU GY-BNO055 (`/imu/data`)** qua **`robot_localization` EKF** (`ekf.yaml`) → quỹ đạo mượt, giảm thiểu trôi góc. |
| **Khi bị lệch/nhấc vị trí** | AMCL giữ nguyên đám hạt quanh chỗ cũ, robot đi sai hoặc đâm vào kệ. | Theo dõi độ tin cậy/covariance của `/amcl_pose`. Khi phát hiện tụt độ tin cậy nghiêm trọng → tự động kích hoạt **Global Localization** (rải lại hạt toàn bản đồ) hoặc báo `LOCALIZATION_LOST` an toàn thay vì chạy mù. |

**Tiêu chí nghiệm thu:**
- Chạy vòng khép kín 10–15 m trong hành lang thư viện rồi quay về điểm xuất phát: sai số odometry/AMCL nằm trong ngưỡng cho phép để vào kệ chính xác.
- Đặt robot lệch góc hoặc lệch vị trí khởi tạo nhẹ: AMCL hội tụ lại thành công.

---

## 2. Điều hướng Đa cảm biến & Tự gỡ kẹt (MPPI Omni + Range Layer + BT Recovery)

| Hạng mục | Trước Refactor | Sau Refactor |
| --- | --- | --- |
| **Nhận thức vật cản** | Phụ thuộc chủ yếu LiDAR 2D ở độ cao cố định (`z ≈ 0.25m`), dễ sót vật thấp/mặt bàn. | Kết hợp **3 lớp cảm biến**: LiDAR `/scan` (tầm trung 360°) + **4× HC-SR04** qua `ExpiringRangeLayer` (tầm thấp 4 hướng) + `collision_monitor` (phanh phần cứng tức thì). |
| **Quỹ đạo Mecanum** | Nhiều đoạn di chuyển còn cứng hoặc bật/tắt Nav2 thô bạo. | **MPPI Omni** (`vy_max`, `libot_mppi_critics`) tận dụng khả năng lách ngang, xoay tại chỗ mượt trong hành lang hẹp. |
| **Xử lý khi kẹt** | Thử replan máy móc hoặc abort goal sớm. | **Nav2 Behavior Tree Recovery**: tự xóa costmap tạm → lùi nhẹ / xoay tìm khoảng trống → lập lại đường vòng; chỉ báo `FAILED` khi lối đi thực sự bị bịt kín hoàn toàn. |

**Tiêu chí nghiệm thu:**
- Đưa vật cản thấp hoặc bước chắn trước mũi robot: `collision_monitor` dừng xe trước khi va chạm, không đâm vào vật cản.
- Đặt chướng ngại vật chắn giữa hành lang rộng đủ lách: robot tự vòng qua và tới đích.

---

## 3. Tuần tra Thông minh — Phân loại Vật cản Tạm thời vs Cố định (`PatrolSkill`)

- **Cơ chế hoạt động:**
  1. Trong quá trình di chuyển tuần tra, kết hợp LiDAR + siêu âm + AI Camera IMX500 để phát hiện chướng ngại vật trên đường đi.
  2. **Phân biệt tình huống:**
     - **Vật cản tạm thời** (VD: người đi ngang): giảm tốc / dừng chờ an toàn trong một khoảng thời gian cấu hình (VD: 3–5 giây); nếu đường trống lại thì tiếp tục hành trình ngay mà không cần hủy hoặc đánh dấu lỗi giả.
     - **Vật cản cố định / kéo dài** (VD: xe đẩy sách, thùng hàng chắn lối): chụp ảnh bằng chứng gửi Backend (`patrol/evidence`), ghi nhận sự cố vào báo cáo tuần tra và kích hoạt tìm đường vòng thay thế.
- **Tiêu chí nghiệm thu:**
  - Người đi qua trước mặt robot: robot chờ rồi đi tiếp bình thường, không spam báo cáo sự cố giả.
  - Thùng hàng chắn cố định: robot chụp đúng 1–N bằng chứng hợp lệ theo latch, báo Backend và tìm đường vòng (hoặc kết thúc có báo cáo rõ ràng nếu đường cụt).

---

## 4. Kiểm kê Kệ Tự thích nghi (`ShelfSweepInventorySkill`)

- **Cơ chế hoạt động:**
  1. Tách hoàn toàn khỏi hack `_expand_inventory_workflow` trong `WorkflowEngine`.
  2. Điều hướng tới đầu kệ → dùng **LiDAR (`shelf_face`)** tự căn song song với mặt kệ và giữ đúng khoảng cách tiêu chuẩn (`0.40 m ± 0.03 m`), bù sai số góc đỗ của Nav2.
  3. Tịnh tiến ngang mượt dọc theo mặt kệ từng đoạn (`0.15 m`), liên tục kiểm tra độ lệch ngang/khoảng cách để tự chỉnh lại nếu bị trôi.
  4. Đồng bộ quét **QR 2 tầng** + chạy **AI `books_v1.onnx`** phát hiện sách nghiêng/đổ song song và đẩy bằng chứng lên Backend.
  5. Tự dừng an toàn nếu mất mặt kệ từ LiDAR hoặc có người/vật cản chen vào giữa robot và kệ.
- **Tiêu chí nghiệm thu:**
  - Robot tự căn thẳng hàng với mặt kệ dù góc tiếp cận ban đầu lệch nhẹ, quét đủ cả 2 tầng sách và gửi visual-check/evidence sạch sẽ không rò rỉ tài nguyên nếu bị hủy giữa chừng.

---

## 5. Chuyển Chế độ Tức thời & Điều phối Lệnh Sạch (`State Machine` + `twist_mux`)

- **Cơ chế hoạt động:**
  - Toàn bộ trạng thái robot đi qua **Robot Mode State Machine** duy nhất (`IDLE`, `MAPPING`, `READY`, `NAVIGATING`, `EXECUTING_JOB`, `MANUAL`, `CHARGING`, `ERROR`).
  - Dùng **`twist_mux`** phân quyền `/cmd_vel`:
    - Ưu tiên cao nhất: Phanh an toàn / E-Stop.
    - Ưu tiên cao: Lái tay (`manual_velocity` từ Web/App) — cướp quyền ngay lập tức và tự nhả khi hết timeout (`0.5s`) hoặc nhận `manual_stop`, **không cần tắt/bật lại process Nav2**.
    - Ưu tiên chuẩn: `ShelfMotion` / `Nav2 MPPI`.
- **Tiêu chí nghiệm thu:**
  - Chuyển từ Nav2 sang Manual và ngược lại dưới 1 giây, không có xung đột lệnh giữa 2 nguồn.

---

## 6. Tự bảo vệ Pin & Ngắt An toàn (`AutoChargeSkill` + Graceful Preemption)

- **Cơ chế hoạt động:**
  - Giám sát điện áp/dòng điện từ **INA226** (`/battery_state`).
  - Khi Backend gửi `start_auto_charge` lúc robot đang làm job:
    1. Đặt cờ preempt tại ranh giới an toàn.
    2. Skill đang chạy chủ động hoàn tất bước hiện tại, tắt camera detector/scanner, phanh motor, gửi trạng thái dừng an toàn về Backend.
    3. Tự động chuyển sang `AutoChargeSkill` đưa robot về điểm sạc / `WAIT` / `PARK`.
- **Tiêu chí nghiệm thu:**
  - Gửi `start_auto_charge` giữa lúc đang quét kệ hoặc tuần tra: không treo process camera, không mất báo cáo bước dở dang, robot quay về trạm an toàn.
