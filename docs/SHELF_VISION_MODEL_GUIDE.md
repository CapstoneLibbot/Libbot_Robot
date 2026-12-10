# Hướng dẫn cải thiện, Train, Export ONNX và Bảo trì Model Nhận diện Kệ Sách (`shelf_vision`)

Tài liệu này mô tả cách hệ thống camera kiểm kê sách đang hoạt động với file model `.onnx`, và quy trình chuẩn để thu thập thêm ảnh, gắn nhãn trên Roboflow, train lại YOLOv8, export ra `.onnx` và cập nhật lên robot.

---

## 1. Tổng quan kiến trúc hiện tại

Luồng nhận diện sách trên kệ gồm 4 thành phần chính:

1. **Model YOLOv8 ONNX**: [books_v1.onnx](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/models/books_v1.onnx)
   - Nhiệm vụ: phát hiện bounding box từng cuốn sách và phân loại trạng thái thẳng / nghiêng (`class 0` vs `class 1`).
2. **Pipeline thị giác máy tính**: [shelf_vision.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/hardware/shelf_vision.py)
   - Load model ONNX bằng `onnxruntime` (`CPUExecutionProvider`).
   - Tìm thanh ngang màu đỏ chia tầng (`detect_shelf_tiers`) để suy ra tầng 1 / tầng 2 (`level_number`).
   - Decode mã QR đa tầng (`_decode_qrs_multi_stage`) trên ảnh gốc, ảnh crop theo từng box sách và ảnh tăng tương phản.
   - Ghép QR với từng box sách và tách box nếu nhiều QR nằm cạnh nhau trong cùng một vùng detect.
3. **Camera Server trên Pi**: [imx500_scanner_server.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/hardware/imx500_scanner_server.py)
   - Chạy dưới dạng systemd service `libot-imx500-camera.service` trên Raspberry Pi (cổng TCP `9011` cho lệnh `inspect_shelf` và MJPEG stream cổng `9012`).
4. **Bước quét trong Workflow**: [scan.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/steps/scan.py)
   - Gọi lệnh `inspect_shelf` tới camera server trong lúc robot quét dọc kệ (`SWEEP_AND_SCAN_SHELF`), gom danh sách QR theo từng tầng (`seen_qrs`) và sách nghiêng (`tilted_books`).

---

## 2. Cách `shelf_vision.py` đang dùng file `.onnx`

### 2.1. Đường dẫn nạp model
Trong [shelf_vision.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/hardware/shelf_vision.py#L13-L34):
- Mặc định đọc file: `robot_app/models/books_v1.onnx`.
- Có thể ghi đè đường dẫn qua biến môi trường `LIBOT_SHELF_MODEL_PATH` (ví dụ muốn thử `books_v2.onnx` mà chưa xóa file cũ).
- Nếu file `.onnx` không tồn tại hoặc lỗi load `onnxruntime`, hệ thống tự fallback sang thuật toán heuristic (`detect_book_objects`).

### 2.2. Tiền xử lý & Hậu xử lý (rất quan trọng khi train/export)
Trong hàm `_detect_books_onnx` ([shelf_vision.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/hardware/shelf_vision.py#L60-L131)):
- **Kích thước đầu vào (`imgsz`)**: tự động đọc từ input shape của model ONNX (`inp.shape[2]`, nếu dynamic thì mặc định `512`).
- **Letterbox**: ảnh RGB được resize giữ tỉ lệ, pad viền xám `(114, 114, 114)`, chuẩn hóa `[0..1]`, layout `NCHW` `(1, 3, imgsz, imgsz)`.
- **Định dạng output YOLOv8**: tensor shape `(1, 4 + nc, N)` (chuẩn mặc định của `ultralytics` khi export YOLOv8 detect sang ONNX, với `4` là `cx, cy, w, h` theo pixel trên ảnh `imgsz x imgsz` và `nc` là số class).
- **Ngưỡng lọc & NMS**:
  - Confidence threshold mặc định: `conf_thresh = 0.50`
  - IoU NMS threshold: `iou_thresh = 0.45`
  - Bỏ qua box quá nhỏ (`width < 12` hoặc `height < 12` px).
- **Quy ước Class ID hiện tại**:
  - `cls_id == 0`: sách đặt thẳng (`is_tilted = False`, `tilt_angle_deg = 0.0`)
  - `cls_id == 1`: sách bị nghiêng (`is_tilted = True`, `tilt_angle_deg = 15.0`)
  - > **Lưu ý**: Nếu thay đổi thứ tự class trên Roboflow (ví dụ `0` là `tilted`, `1` là `normal`), phải cập nhật lại dòng `is_tilted = int(cls_ids[i]) == 1` trong [shelf_vision.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/hardware/shelf_vision.py#L116).

### 2.3. Xác định tầng & Missing QR
- **Tầng (`level_number`)**: được quyết định dựa trên tâm Y (`bcy`) của box sách so với đường chia tầng `tiers["divider_y"]` (trên divider là tầng 2, dưới divider là tầng 1).
- **Missing QR (`include_missing_qr`)**: hiện mặc định `include_missing_qr=False` vì sách không có QR hoặc QR mờ/khuất dễ gây báo nhầm khi góc chụp lệch; chỉ giữ lại sách đọc được QR và sách nghiêng.

---

## 3. Quy trình cải thiện Dataset & Export trên Roboflow

### Bước 1: Thu thập ảnh thực tế từ robot
- Khi cần lấy thêm ảnh thật từ góc nhìn của robot:
  - Có thể bật biến môi trường `LIBOT_SAVE_DATASET_PHOTOS=1` (ảnh sẽ được lưu vào `/home/admin/Libbot/dataset_books` trên Pi theo [scan.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/steps/scan.py#L380-L385)).
  - Hoặc chụp qua tab Test Camera trên FE rồi lưu các frame bị nhận diện thiếu / nhận diện nhầm (ánh sáng yếu, sách sát nhau, sách nghiêng nhẹ, góc chéo).
- **Không nên** để `LIBOT_SAVE_DATASET_PHOTOS=1` khi chạy production để tránh đầy thẻ nhớ SD của Pi.

### Bước 2: Gắn nhãn (Annotate) trên Roboflow
- Giữ **đúng tên và thứ tự class** (hoặc kiểm tra lại `data.yaml` sau khi export):
  - `0`: sách bình thường (ví dụ `book` / `normal`)
  - `1`: sách nghiêng (ví dụ `tilted` / `tilted_book`)
- Mẹo gắn nhãn để model ổn định:
  - Kẻ bounding box ôm sát gáy/bìa cuốn sách, tách riêng từng cuốn kể cả khi đứng sát nhau.
  - Nếu có thêm tình huống đặc thù (sách nằm ngang, sách che khuất một phần), bổ sung ảnh đa dạng góc sáng thay vì vẽ box quá rộng.

### Bước 3: Generate Dataset Version trên Roboflow
- **Preprocessing**:
  - `Auto-Orient`: Bật (ON)
  - `Resize`: `Stretch to 512x512` (khớp chuẩn `imgsz=512` đang chạy nhanh trên Pi 4; có thể dùng `640x640` nếu muốn bắt sách nhỏ hơn nhưng tốc độ CPU trên Pi sẽ chậm hơn).
- **Augmentations** (khuyến nghị giữ nhẹ):
  - Flip Horizontal: có thể bật (nếu vẫn giữ đúng bản chất thẳng/nghiêng).
  - Brightness / Exposure nhẹ (`±15%`): nên bật để chống chênh lệch ánh sáng phòng.
  - **Tránh** xoay ảnh lớn (`Rotation > ±5°`) nếu bạn đang phân loại `normal` vs `tilted` bằng góc đứng, vì xoay ảnh sẽ làm nhãn `normal` bị nghiêng giống `tilted`!
- **Export Dataset**:
  - Chọn format: **YOLOv8** (`Download zip to computer`).
  - Giải nén ra thư mục, kiểm tra file `data.yaml` xem `names:` có đúng thứ tự class `0`, `1` chưa.

---

## 4. Quy trình Train & Export ra file `.onnx`

Thực hiện trên máy cá nhân (Mac/PC có Python >= 3.9, khuyến nghị có GPU hoặc Apple Silicon MPS; không train trực tiếp trên Raspberry Pi).

### Bước 1: Cài thư viện `ultralytics` và `onnx`
```bash
python3 -m venv .venv-yolo
source .venv-yolo/bin/activate
pip install ultralytics onnx onnxslim onnxruntime
```

### Bước 2: Train YOLOv8n (hoặc YOLOv8s)
Nên dùng **YOLOv8n** (`yolov8n.pt`) vì nhẹ (~12 MB ONNX) và chạy CPU ổn định trên Raspberry Pi 4:

```bash
yolo detect train \
  model=yolov8n.pt \
  data=/duong_dan_toi_dataset/data.yaml \
  epochs=80 \
  imgsz=512 \
  batch=16 \
  patience=20 \
  project=runs/books \
  name=v2
```

- Nếu train trên Mac M1/M2/M3/M4, có thể thêm `device=mps`.
- Sau khi train xong, kiểm tra chất lượng tại `runs/books/v2/results.png`, `confusion_matrix.png` và `weights/best.pt` (`mAP50` nên đạt > `0.90`).

### Bước 3: Export `best.pt` sang `.onnx`
```bash
yolo export \
  model=runs/books/v2/weights/best.pt \
  format=onnx \
  imgsz=512 \
  opset=12 \
  simplify=True
```

File output sẽ nằm tại `runs/books/v2/weights/best.onnx`.

> **Kiểm tra nhanh file `.onnx` trước khi đưa lên Pi:**
> ```bash
> python3 -c "
> import onnxruntime as ort
> s = ort.InferenceSession('runs/books/v2/weights/best.onnx', providers=['CPUExecutionProvider'])
> print('Input:', s.get_inputs()[0].name, s.get_inputs()[0].shape)
> print('Output:', s.get_outputs()[0].name, s.get_outputs()[0].shape)
> "
> ```
> Output chuẩn phải có dạng `Input: images [1, 3, 512, 512]` và `Output: output0 [1, 6, 5376]` (với `nc = 2`, `4 + 2 = 6`).

---

## 5. Cập nhật model mới lên Robot (Raspberry Pi)

1. **Thay thế hoặc thêm file mới vào repo `Libbot_Robot`**:
   - Cách 1 (thay trực tiếp): copy đè vào `Libbot_Robot/robot_app/models/books_v1.onnx`.
   - Cách 2 (versioning khuyến nghị): đặt thành `robot_app/models/books_v2.onnx`, rồi cập nhật `_DEFAULT_ONNX_PATH` trong [shelf_vision.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/hardware/shelf_vision.py#L13) (hoặc set env `LIBOT_SHELF_MODEL_PATH=/home/admin/Libbot/Libbot_Robot/robot_app/models/books_v2.onnx`).
2. **Test cục bộ trước khi đẩy lên Pi**:
   - Có thể chạy [test_shelf_camera.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/scripts/test_shelf_camera.py) hoặc test hàm `inspect_shelf(image)` với vài ảnh mẫu để kiểm tra `detector == "yolov8_onnx"`, `books`, `is_tilted`, `level_number`.
3. **Đẩy code lên Pi & khởi động lại Camera Service**:
   - Commit & push lên Git, sau đó SSH vào Pi (`admin@172.20.10.3`) và chạy:
     ```bash
     cd /home/admin/Libbot/Libbot_Robot
     git pull origin flow3
     sudo systemctl restart libot-imx500-camera.service
     sudo systemctl status libot-imx500-camera.service
     ```
   - **Lưu ý quan trọng**: `imx500_scanner_server.py` (nơi load `shelf_vision.py` và `books_v1.onnx`) chạy dưới **systemd service `libot-imx500-camera.service`** trên host Pi, **không** nằm trong container `libot_ros2_hardware`. Vì vậy sau khi cập nhật `.onnx` hoặc `shelf_vision.py`, bắt buộc phải restart `libot-imx500-camera.service`!
4. **Kiểm tra trên Web FE**:
   - Mở tab **Test Camera** để xem live bounding box, QR và tầng (`level_number`) trước khi chạy job kiểm kê thật.

---

## 6. Hướng mở rộng về sau

- **Thêm class mới (ví dụ `missing_qr` hoặc `empty_slot`)**:
  - Cần cập nhật lại phần đọc `cls_ids` trong `_detect_books_onnx` ([shelf_vision.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/hardware/shelf_vision.py#L116-L128)) để map đúng `cls_id` mới thay vì chỉ `cls_id == 1`.
- **Bật lại cảnh báo thiếu QR**:
  - Khi dataset đã đủ sạch và góc camera ổn định, có thể bật `include_missing_qr=True` tại nơi gọi `inspect_shelf` trong [imx500_scanner_server.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/hardware/imx500_scanner_server.py) hoặc truyền flag từ cấu hình scanner.
- **Tối ưu hiệu năng Pi**:
  - Nếu dùng model nặng hơn (`yolov8s`), nên đo thời gian suy luận 1 frame trên Pi để đảm bảo không vượt quá timeout `12s` của `_inspect_live_frame` trong [scan.py](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/steps/scan.py#L467).
