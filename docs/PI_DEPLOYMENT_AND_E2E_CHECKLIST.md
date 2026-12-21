# Hướng dẫn Kiểm tra Raspberry Pi & Chạy E2E (`Libbot_Robot`)

> [!NOTE]
> Tài liệu dành cho team khi SSH vào Raspberry Pi trên robot thật để kiểm tra môi trường (Docker / Host), cập nhật code mới nhất từ nhánh `fix/robot`, và chạy nghiệm thu đủ luồng **E2E** với Server VM (`103.72.96.219`).

---

## 1. Cập nhật code mới & Kiểm tra cách Pi đang chạy

SSH vào Raspberry Pi và kiểm tra repo + tiến trình đang chạy:

```bash
cd ~/Libbot_Robot   # hoặc đường dẫn chứa repo trên Pi
git status -sb
git pull origin fix/robot

# Kiểm tra các container Docker đang chạy
docker ps --format "table {{.Names}}\t{{.Status}}\t{{.Ports}}"

# Kiểm tra xem robot_app/main.py đang chạy trên host hay trong container
ps aux | grep -E "main\.py|imx500|robot_control"
```

---

## 2. Kiểm tra 4 điều kiện bắt buộc trên Pi (tránh lỗi khi chạy E2E)

### 2.1 Kiểm tra `ffmpeg` (Camera WebRTC qua MediaMTX) & `nmcli` (Hotspot `LIBBOT-SETUP`)
- **Nếu `robot_app/main.py` chạy trực tiếp trên OS host của Pi:**
  ```bash
  which ffmpeg && ffmpeg -version | head -n 1
  which nmcli && nmcli -t -f DEVICE,TYPE,STATE device
  ```
- **Nếu `robot_app/main.py` chạy BÊN TRONG container Docker (`libot_ros2_hardware`):**
  Kiểm tra bên trong container xem có `ffmpeg` và `nmcli` chưa:
  ```bash
  docker exec libot_ros2_hardware bash -lc "which ffmpeg && which nmcli"
  ```
  > [!WARNING]
  > Trong [Dockerfile](file:///Users/mac/Projects/captones/Libbot_Robot/docker/Dockerfile) và [compose.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/docker/compose.yaml) mặc định **chưa cài `ffmpeg` và `network-manager` (`nmcli`)**, cũng **chưa mount `/run/dbus:/run/dbus`**.
  > Nếu chạy `main.py` trong container mà thiếu 2 món này:
  > - Bấm **Xem Camera** trên FE sẽ lỗi thiếu `ffmpeg`.
  > - Bật Hotspot `LIBBOT-SETUP` / đổi Wi-Fi sẽ báo `"nmcli not available"`.
  >
  > **Cách khắc phục (nếu chạy `main.py` trong container):**
  > 1. Thêm `ffmpeg` và `network-manager` vào `apt-get install` trong `docker/Dockerfile`.
  > 2. Thêm `- /run/dbus:/run/dbus` vào `volumes` của `docker/compose.yaml` (cần `network_mode: host`, `privileged: true` hoặc `cap_add: [NET_ADMIN]`).
  > 3. Build lại image: `docker compose -f docker/compose.yaml --profile hardware up -d --build`.

### 2.2 Kiểm tra phần cứng & thư mục lưu state
```bash
# Kiểm tra thiết bị phần cứng (LiDAR, STM32, Loa, Camera)
ls -l /dev/rplidar /dev/serial0 /dev/snd /dev/video* 2>/dev/null

# Kiểm tra thư mục lưu device.json, last_pose.json, cache bản đồ
ls -la /etc/libot /var/lib/libot
```
*(Lưu ý: Nếu muốn test lại từ đầu như xe mới xuất xưởng, có thể dùng chức năng **Đặt lại thiết bị gốc (`Factory Reset`)** trên FE hoặc xóa `/etc/libot/device.json` & `/var/lib/libot/*`).*

### 2.3 Kiểm tra kết nối mạng từ Pi tới Server VM (`103.72.96.219`)
```bash
# Kiểm tra BE API (5205), EMQX MQTT (1883), MediaMTX RTSP (8554)
curl -s -o /dev/null -w "BE_API:%{http_code}\n" http://103.72.96.219:5205/api/health || nc -zv 103.72.96.219 5205
nc -zv 103.72.96.219 1883
nc -zv 103.72.96.219 8554
```

---

## 3. Kiểm tra biến môi trường (`.env` / `docker/compose.yaml`)

Đảm bảo các biến môi trường cho runtime robot được set đúng (đặc biệt `LIBOT_BACKEND_URL` và `LIBOT_MEDIAMTX_HOST` không bị trỏ nhầm về `127.0.0.1` nếu VM ở `103.72.96.219`):

```env
LIBOT_BACKEND_URL=http://103.72.96.219:5205
LIBOT_MEDIAMTX_HOST=103.72.96.219
LIBOT_MEDIAMTX_RTSP_PORT=8554
LIBOT_WIFI_IFACE=wlan0
LIBOT_SETUP_PORT=8088
# LIBOT_FACTORY_SETUP_PIN=<nếu có đặt PIN>
# LIBOT_CAMERA_V4L2_DEVICE=/dev/video0   # nếu lấy trực tiếp từ V4L2 thay vì MJPEG :9012
```

> [!TIP]
> Nếu `device.json` được tải từ FE trên VM `103.72.96.219`, BE hiện đã tự điền sẵn `broker_host: "103.72.96.219"`, `broker_port: 1883`, `broker_use_tls: false`. Không cần cấu hình thêm `mqtt-ca.crt` trên Pi.

---

## 4. Quy trình chạy & Nghiệm thu E2E (5 mốc tuần tự)

### Mốc 1: Khởi động & Provisioning (`REGISTERED` → `ACTIVE` + `ONLINE`)
1. Khởi động container phần cứng ROS2 (`docker compose -f docker/compose.yaml --profile hardware up -d`), sidecar AI/camera (`imx500_scanner_server.py` nếu dùng), và `robot_app/main.py`.
2. Nếu Pi chưa có `/etc/libot/device.json`:
   - Pi tự phát Wi-Fi **`LIBBOT-SETUP`** (IP tĩnh `192.168.4.1`).
   - Dùng laptop/điện thoại bắt `LIBBOT-SETUP`, mở `http://192.168.4.1:8088` → nhập PIN + nạp `device.json` + cấu hình Wi-Fi thư viện.
3. **Kết quả kỳ vọng:**
   - Pi gọi `GET /api/device/config` thành công, kết nối EMQX, gửi telemetry.
   - Trên FE (**Quản lý Robot**): robot tự chuyển từ `REGISTERED` → **`ACTIVE`** và **`ONLINE`**.

### Mốc 2: Quét bản đồ SLAM (`CreateMap` → `DRAFT` → `READY`)
1. Trên FE, vào **Quản lý Bản đồ** → **+ Tạo bản đồ mới** → chọn Tầng, nhập tên, chọn robot đang `ONLINE` → bấm **Bắt đầu quét**.
   - *(Kể cả robot trước đó đang bật Nav2 của map cũ, bản vá mới sẽ tự tắt Nav2, clear `activeMapId` cũ và khởi chạy `mapping.launch.py`).*
2. Dùng phím **WASD** / D-pad lái robot đi hết không gian cần quét.
3. Bấm **Lưu** → Pi chạy `finish_mapping`, tắt SLAM, upload `.pgm` + `.yaml` lên BE.
4. **Kết quả kỳ vọng:** Bản đồ chuyển sang **`READY`** và mở trang Chi tiết bản đồ. Gắn tối thiểu **1 `CHARGER`**, **1 `PARK`**, các `WAYPOINT` / **`SHELF_ANCHOR`** và **`ZONE`** (`KEEP_OUT` / `SPEED_LIMIT`).

### Mốc 3: Kích hoạt bản đồ & Tự định vị (`activate_map` → `LOCALIZED`)
1. Vào **Quản lý Robot** (hoặc Chi tiết Robot) → gán bản đồ vừa tạo (`PUT /api/robots/{id}/active-map`).
2. **Kết quả kỳ vọng:**
   - `DesiredActiveMapId` = `ReportedActiveMapId` = ID map mới.
   - Robot chạy Auto-Localization 4 lớp (nếu đặt đúng `CHARGER` sẽ khớp ngay; nếu chưa hội tụ trong timeout sẽ về `UNLOCALIZED` để bạn chấm **Initial Pose** thủ công trên FE).
   - Khi định vị xong: `LocalizationState = LOCALIZED`, `NavigationReady = true`.

### Mốc 4: Camera WebRTC, Lái tay & Cập nhật Zone nóng
1. Mở **Trung tâm vận hành (`/operations`)** → bấm **Xem Camera**: kiểm tra `ffmpeg` đẩy RTSP lên `103.72.96.219:8554` và trình duyệt phát WebRTC từ `:8889` mượt (< 1s trễ).
2. Thử bấm **Lái thủ công** trên `/operations`: robot di chuyển nhẹ bình thường khi Nav2 đang idle.
3. Thử thêm/sửa 1 vùng `KEEP_OUT` hoặc `SPEED_LIMIT` trên map trong lúc robot đang chạy tới điểm đích → kiểm tra robot tự replan né vùng mới ngay.

### Mốc 5: Chạy thử 5 luồng Nhiệm vụ chuẩn
1. **Dẫn đường (`BOOK_GUIDANCE`)**
2. **Kiểm kê (`BOOKSHELF_INVENTORY`)**: kiểm tra đọc `shelf_clearance_m`, `book_detect_conf_threshold` từ `EffectiveParams` và đẩy `inventory/evidence` lên BE thành công.
3. **Tuần tra (`PATROL`)**: kiểm tra di chuyển qua các điểm và bước `CAPTURE_IMAGE` chụp & upload ảnh bằng chứng không lỗi.
4. **Sạc pin (`ROBOT_RETURN_AND_CHARGING`)**
5. **Idle Return về `PARK`**: sau khi hoàn thành job và đứng chờ hết `idle_return_park_sec`, kiểm tra BE tự điều robot về điểm `PARK` trống.

---

## 5. Lệnh Debug nhanh khi gặp sự cố trên Pi

```bash
# Xem log container ROS2
docker logs -f --tail 100 libot_ros2_hardware

# Kiểm tra các node & action server ROS2 đang sống
docker exec libot_ros2_hardware bash -lc "source /opt/ros/jazzy/setup.bash && ros2 node list && ros2 action list"

# Kiểm tra topic /cmd_vel, /scan, /amcl_pose
docker exec libot_ros2_hardware bash -lc "source /opt/ros/jazzy/setup.bash && ros2 topic list | grep -E 'scan|cmd_vel|amcl_pose|map'"
```
