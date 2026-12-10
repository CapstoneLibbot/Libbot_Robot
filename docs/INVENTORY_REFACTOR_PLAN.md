# Kế hoạch Tối ưu Luồng Kiểm kê Kệ sách (`BOOKSHELF_INVENTORY`) & Gom Giao diện Tạo Job

> Mục tiêu: Làm rõ ràng, minh bạch và ổn định toàn bộ hành động kiểm kê dưới Robot (xử lý kệ có chiều ngang khác nhau, phát hiện sách + phân tầng 1/2 thông minh, đọc QR nghiêng/lệch sáng, bỏ bước ẩn `_expand_inventory_workflow`), đồng thời dọn gọn giao diện Tạo Job trên Frontend.

---

## Bước 1 (Chi tiết): Tối ưu Logic Kiểm kê & Xử lý Vision dưới Robot

### 1.1. Các vấn đề hiện tại cần khắc phục
1. **Phân tầng 1 / 2 cố định ở 50% ảnh (`robot_app/hardware/qr_code_reader.py`):**
   - Hiện tại `decode_qr_codes` chia cứng `level_number = 2 if center_y < frame_height / 2 else 1`.
   - Khi robot đứng gần/xa khác nhau hoặc sàn/camera lệch góc, thanh ngăn giữa 2 tầng không nằm ở giữa ảnh dẫn đến gán sai tầng.
2. **Đọc QR trực tiếp toàn ảnh:**
   - `pyzbar` chạy thẳng trên toàn khung hình gốc: dễ bỏ sót sách đặt nghiêng, ánh sáng chói hoặc QR nhỏ; không phát hiện được sách có trên kệ nhưng bị che/mất mã QR.
3. **Bước ẩn `_expand_inventory_workflow` (`robot_app/core/workflow_engine.py`):**
   - Robot tự chèn thêm `__inventory_scan_move`, `__inventory_scan_scan`, `__inventory_scan_evaluate` dựa trên tên bước cố định (`MOVE_TO_INVENTORY_SHELF`, `SCAN_QR_ON_BOTH_SHELF_LEVELS`).
   - Sơ đồ Workflow trên FE/BE không phản ánh đúng hành động di chuyển nhích ngang thật của Robot.
4. **Dừng toàn bộ Job khi 1 kệ gặp sự cố:**
   - Lỗi tại 1 kệ hiện nhảy thẳng sang nhánh lỗi chung (`I900`), làm gián đoạn các kệ còn lại trong danh sách.

---

### 1.2. Nâng cấp Vision: Nhận diện Thanh chia tầng, Object Sách & QR (`Libbot_Robot`)

#### A. Tìm thanh ngăn tầng màu đỏ (`detect_shelf_divider_y`)
- **File:** `robot_app/hardware/qr_code_reader.py`
- **Thuật toán:**
  1. Chuyển khung hình BGR/RGB sang không gian màu **HSV**.
  2. Lọc mask màu đỏ cam của khung kệ (2 dải Hue đỏ: `[0..12]` và `[168..180]`, `S >= 80`, `V >= 70`).
  3. Tính **mật độ pixel đỏ theo từng hàng ngang** (Horizontal Projection Profile) trong khoảng chiều cao `25% .. 75%` của ảnh.
  4. Tìm hàng `y` có độ phủ pixel đỏ liên tục lớn nhất (vượt ngưỡng tối thiểu, ví dụ `>= 35%` chiều rộng khung hình) → gán làm `divider_y`.
  5. **Phân tầng:**
     - `center_y < divider_y` → **Tầng 2** (`level_number = 2`).
     - `center_y >= divider_y` → **Tầng 1** (`level_number = 1`).
     - *Fallback:* Nếu không phát hiện được thanh ngang đỏ đủ tin cậy, fallback về `frame_height / 2` và gắn cờ `divider_source = "fallback_mid"`.

#### B. Phát hiện Object Sách & Đọc QR 2 giai đoạn (`decode_books_and_qrs`)
- **Files:** `robot_app/hardware/qr_code_reader.py`, `robot_app/hardware/imx500_scanner_server.py`, `robot_app/hardware/inventory_detection.py`
- **Pipeline xử lý mỗi khung hình tại điểm dừng:**
  1. **Giai đoạn 1 — Phát hiện vùng sách (`book` bounding boxes):**
     - Lấy danh sách bounding box sách từ model detect trên IMX500 (hoặc contour hộp sách nằm giữa các thanh đỏ nếu chạy fallback OpenCV).
     - Gán tầng cho từng box sách dựa theo `divider_y`.
  2. **Giai đoạn 2 — Crop & Tăng cường ảnh để đọc QR:**
     - Với từng box sách, crop ROI (mở rộng padding `~10%`).
     - Áp dụng **CLAHE** (cân bằng sáng cục bộ) + sharpen nhẹ trước khi chạy `pyzbar.decode`.
     - Nếu `pyzbar` chưa đọc được, thử fallback bằng `cv2.QRCodeDetector` trên ROI đã xoay/cải thiện tương phản.
     - Kết hợp chạy `pyzbar` toàn ảnh để không bỏ sót QR nằm ngoài box.
  3. **Giai đoạn 3 — Đối chiếu sách chưa đọc được mã:**
     - Nếu một box sách có độ tin cậy cao nhưng không giải mã được QR nào → ghi nhận cảnh báo `unread_books` (kèm tọa độ box, `level_number`) để báo cáo cho thủ thư.

---

### 1.3. Luồng Step Tường minh Thay thế Bước ẩn (`SWEEP_AND_SCAN_SHELF`)

#### A. Cập nhật Workflow Template (`Libbot_BE/src/LiBot.Application/Workflow/WorkflowTemplates.cs`)
Thay thế cặp bước có logic ẩn (`I40` + `I50` + `_expand_inventory_workflow`) bằng trình tự tường minh:
1. `I10` (`PROCESS_DATA` — `RESOLVE_INVENTORY_SCOPE`):
   - Đầu vào: `map_id`, `floor_id`, `target_shelves`.
   - Đầu ra mỗi kệ trong `inventory_shelves`: `shelf_id`, `shelf_code`, `start_endpoint { x, y, theta }`, `end_endpoint { x, y, theta }`, `shelf_width_m`.
2. `I20` – `I30` (`SELECT_FIRST_INVENTORY_SHELF` / `CHECK_INITIAL_INVENTORY_SHELF`): Lấy kệ đầu tiên.
3. `I40` (`MOVE` — `MOVE_TO_SHELF_START`):
   - Di chuyển Nav2 tới `current_shelf.start_endpoint` và căn hướng vuông góc vào mặt kệ.
4. `I50` (`SCAN` — `SWEEP_AND_SCAN_SHELF`):
   - **Hành động tường minh:** Robot nhích ngang dọc theo đoạn `[start_endpoint → end_endpoint]` của kệ hiện tại, dừng êm tại từng điểm chụp, nhận diện tầng + sách + QR và gom kết quả chống trùng cho cả kệ.
   - **Tham số cấu hình rõ ràng (`params`):**
     - `step_width_m`: bước nhích mỗi chặng (mặc định `0.35` m, đảm bảo chồng lấn ~30% khung hình camera để xử lý mọi kệ có chiều ngang khác nhau).
     - `settle_ms`: thời gian dừng ổn định chống rung trước khi chụp (`350` ms).
     - `scan_levels`: `[1, 2]`.
     - `continue_on_shelf_error`: `true` (lỗi 1 kệ vẫn đi tiếp kệ sau).
5. `I60` – `I80` (`VERIFY_SCANNED_BOOKS` / `UPDATE_BOOK_ITEM_INVENTORY_STATUS`):
   - Đối soát toàn bộ `scanned_items` của kệ hiện tại với Backend (`đủ / thiếu / sai vị trí / sách không đọc được QR`).
6. `I90` – `I100` (`ADVANCE_TO_NEXT_INVENTORY_SHELF`):
   - Chuyển sang kệ tiếp theo cho đến hết danh sách (nếu kệ hiện tại lỗi, ghi nhận `shelf_error` vào tổng hợp rồi vẫn chuyển tiếp).
7. `I110` – `I130`: `GENERATE_INVENTORY_REPORT` → `NOTIFY_INVENTORY_COMPLETED` → `END`.

#### B. Cập nhật Robot Engine & Steps (`Libbot_Robot`)
- **`robot_app/core/workflow_engine.py`:**
  - Gỡ bỏ cơ chế chèn bước ẩn `_expand_inventory_workflow` (hoặc giữ tương thích ngược tạm thời nếu nhận template cũ, nhưng mặc định chạy trực tiếp `SWEEP_AND_SCAN_SHELF`).
- **`robot_app/steps/scan.py` & `robot_app/steps/move.py`:**
  - `SWEEP_AND_SCAN_SHELF` tính tự động số đoạn theo chiều ngang kệ thật:
    - `length = hypot(end.x - start.x, end.y - start.y)`
    - `segments = max(1, ceil(length / step_width_m))`
  - Tại mỗi đoạn `i = 0 .. segments`:
    1. Nếu `i > 0`: gọi `shelf_motion.move_to(segment_target, context)` + `wait_stopped(context)` để nhích ngang.
    2. Chờ `settle_ms` cho camera ổn định.
    3. Chụp/lấy frame mới nhất từ `imx500_scanner_server.py` (không dùng frame cũ trước khi di chuyển).
    4. Gọi `decode_books_and_qrs(frame)` → gom vào dictionary chống trùng theo khóa `(qr_code.casefold(), level_number)`.
    5. Phát sự kiện tiến độ (`segment_index / segments`) qua MQTT/telemetry để UI theo dõi trực tiếp.

---

### 1.4. Kế hoạch Kiểm thử Bước 1
- **Unit test (Vision):** Chạy `decode_books_and_qrs` trên bộ ảnh thực tế (kệ 1 tầng/2 tầng, sách đứng, sách nằm nghiêng, ảnh đứng gần/xa khác nhau) để xác nhận `divider_y` và tỉ lệ đọc đúng tầng & QR.
- **Unit test (Sweep):** Kiểm tra công thức chia đoạn với kệ dài `0.6m`, `1.2m`, `2.4m` và chống trùng QR qua vùng overlap.
- **Integration test trên Robot thật:** Chạy kiểm kê 2 kệ liền kề có chiều ngang khác nhau, kiểm tra log từng chặng, kết quả đối soát trên BE và báo cáo cuối Job.

---

## Bước 2 (Tổng quan): Gom & Dọn Giao diện Tạo Job trên Frontend (`Libbot_FE`)

1. **Gom về 1 màn hình duy nhất tại `src/pages/tasks/TaskCreate.tsx`:**
   - Bỏ việc nhảy sang 2 trang rời cũ (`BookshelfInventoryJobCreate.tsx`, `LibraryPatrolJobCreate.tsx`) và bỏ toàn bộ lựa chọn `SIM` thừa thãi (chỉ dùng **Robot Thật**).
2. **Giao diện thích ứng theo loại Workflow được chọn:**
   - **`BOOKSHELF_INVENTORY` (Kiểm kê):** Cột trái chỉ hiển thị danh sách **Kệ sách** thuộc bản đồ để tick chọn (kèm nút chọn nhanh tất cả kệ hợp lệ); cột phải xem sơ đồ hoặc bản đồ vị trí kệ. Payload gửi lên: `scope_type: "SHELVES"`, `target_shelves: [...]`.
   - **`LIBRARY_PATROL` (Tuần tra):** Cột phải tự động mở **Bản đồ chọn điểm (`LiveOccupancyMap`)** để click chọn nhiều **Endpoint** theo thứ tự 1, 2, 3...; cột trái quản lý danh sách thứ tự điểm đã chọn. Payload gửi lên: `scope_type: "ENDPOINTS"`, `target_endpoints: [...]`.
   - **`GENERAL` (Quy trình tùy chỉnh):** Giữ nguyên form tham số động theo từng bước (`MOVE`, `NOTIFY`, `WAIT`...) và chọn điểm trực quan trên bản đồ.
3. **Đồng bộ nút thao tác chung:** Dùng chung 1 form Tên Job / Độ ưu tiên / Mô tả và 2 nút **Tạo Job** / **Tạo & Chạy ngay** cho cả 3 loại.
