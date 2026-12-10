# 05. Runbook Kiểm tra Phần cứng & Đấu nối trên Raspberry Pi 5 (SSH Audit)

Tài liệu này dùng để **Agent hoặc kỹ sư SSH vào Raspberry Pi 5** đang chạy robot thật, tự động kiểm tra toàn bộ tầng phần cứng thấp (STM32, LiDAR, Camera IMX500, IMU BNO055, INA226, 4× HC-SR04, Docker/ROS 2) và đối chiếu xem dây đấu nối thực tế có khớp 100% với code `Libbot_STM32` & `Libbot_Robot` hay không.

---

## 1. Thông tin cần lấy trước khi SSH
- `SSH_HOST`, `SSH_USER`, `SSH_PORT` (hoặc Tailscale/LAN IP của Raspberry Pi 5).
- Quy tắc an toàn: **Đặt robot lên giá đỡ (bánh xe không chạm đất)** trước khi chạy bất kỳ lệnh test motor/PID nào.

---

## 2. Bước 1 — Kiểm tra Môi trường, Thiết bị Linux & Container

Chạy các lệnh sau ngay khi vào shell của Raspberry Pi 5:

```bash
# 1. Thông tin hệ thống & cổng USB/UART/Camera
uname -a
ls -l /dev/rplidar /dev/serial0 /dev/ttyAMA* /dev/ttyUSB* /dev/ttyACM* /dev/video* 2>/dev/null
v4l2-ctl --list-devices 2>/dev/null || true

# 2. Kiểm tra Docker / systemd đang chạy gì
docker ps -a
systemctl list-units --type=service --state=running | grep -iE "libot|ros|camera|imx500|lidar|mqtt" || true

# 3. Kiểm tra process camera IMX500 (port 9011 scanner & 9012 snapshot)
ss -tulpn | grep -E "9011|9012|8765|8883" || netstat -tulpn 2>/dev/null | grep -E "9011|9012|8765|8883"
```

**Kỳ vọng:**
- `/dev/rplidar` trỏ về cổng USB của RPLIDAR A1M8.
- `/dev/serial0` tồn tại (UART nối `PC10`/`PC11` của STM32).
- Port `9011` (IMX500 TCP scanner) và `9012` (HTTP snapshot stream) đang lắng nghe.
- Container `libot_ros2_hardware` (hoặc service ROS 2 tương ứng) đang chạy.

---

## 3. Bước 2 — Kiểm tra Dữ liệu Sống từ ROS 2 Topics & TF

Nếu robot đang chạy trong container `libot_ros2_hardware`, thực thi bên trong container:

```bash
docker exec -it libot_ros2_hardware bash -lc "
source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash &&
echo '=== NODES ===' && ros2 node list &&
echo '=== TOPICS ===' && ros2 topic list
"
```

Kiểm tra tần số và nội dung từng cảm biến:

```bash
# 1. LiDAR (/scan) — kỳ vọng ~7-10 Hz, 360 độ
ros2 topic hz /scan --window 20

# 2. STM32 Bridge status & Odometry (/odom) — kỳ vọng ~50 Hz
ros2 topic echo /stm32_bridge/status --once
ros2 topic hz /odom --window 30
ros2 topic echo /odom --once

# 3. IMU GY-BNO055 (/imu/data) — kiểm tra orientation & angular_velocity
ros2 topic echo /imu/data --once

# 4. Pin INA226 (/battery_state) — kiểm tra voltage (~11.1V - 12.6V cho pin 3S)
ros2 topic echo /battery_state --once

# 5. 4 cảm biến siêu âm HC-SR04
for dir in front left right rear; do
  echo "--- range/$dir ---"
  timeout 2 ros2 topic echo /range/$dir --once
done

# 6. Cây TF hiện tại
ros2 run tf2_ros tf2_echo odom base_footprint
```

---

## 4. Bước 3 — Kiểm tra Giao tiếp UART trực tiếp với STM32 (Khi nghi ngờ mất gói / sai chân)

> [!IMPORTANT]
> Chỉ đọc trực tiếp `/dev/serial0` sau khi **tạm dừng** node `stm32_bridge` (vì 2 process không thể đọc chung 1 cổng serial cùng lúc).

```bash
# Kiểm tra gói tin raw từ STM32 (115200 baud)
python3 -c "
import serial, time
ser = serial.Serial('/dev/serial0', 115200, timeout=1)
t0 = time.time()
while time.time() - t0 < 3:
    line = ser.readline().decode(errors='replace').strip()
    if line: print(line)
"
```

**Các bản tin chuẩn cần thấy từ `Libbot_STM32/Core/Src/uart_protocol.c`:**
- `ENC,<m1>,<m2>,<m3>,<m4>` (xung encoder tích lũy hoặc delta)
- `IMU,<qx>,<qy>,<qz>,<qw>,<wx>,<wy>,<wz>,<ax>,<ay>,<az>,<cal>`
- `RNG,<front_mm>,<left_mm>,<right_mm>,<rear_mm>,<valid_mask>,<blocked_mask>`
- `BAT,<voltage>,<percentage>` (hoặc tương đương theo `stm32_bridge.py`)

---

## 5. Bước 4 — Checklist Xác minh Đấu nối Đúng Chiều (Motor, Encoder, IMU, Siêu âm)

Khi có SSH + đặt robot trên giá đỡ (hoặc test trực tiếp trên sàn có giám sát):

| Hạng mục | Cách test nhanh | Kết quả đúng kỳ vọng | Nếu sai thì sửa ở đâu |
| --- | --- | --- | --- |
| **Chiều tiến (`+vx`)** | Gửi `VEL,150,0,0` (hoặc `/cmd_vel` `linear.x = 0.15`) | Cả 4 bánh quay đẩy xe **tiến về phía trước** (`+X`); cả 4 encoder tăng theo dấu trong `stm32_bridge.py` (`M1+, M2-, M3+, M4-` hoặc đã chuẩn hóa) | Đảo dây motor tại L298N hoặc đảo dấu trong `motor.c` / `stm32_bridge.py` |
| **Chiều đi ngang (`+vy`)** | Gửi `VEL,0,150,0` | Xe mecanum dịch sang **trái** (`+Y` theo chuẩn ROS REP-103) | Kiểm tra vị trí gắn bánh M1..M4 (FL, FR, RL, RR) & hướng con lăn X-pattern |
| **Chiều xoay (`+wz`)** | Gửi `VEL,0,0,500` | Xe xoay **ngược chiều kim đồng hồ (CCW)** nhìn từ trên xuống | Kiểm tra `wz` sign trong `Motor_SetVelocity` |
| **IMU GY-BNO055** | Xoay tay robot CCW nhìn từ trên xuống | `angular_velocity.z > 0` và góc yaw từ quaternion **tăng** | Kiểm tra trục gắn chip BNO055 / transform `base_link -> imu_link` |
| **4× HC-SR04** | Đưa tay chắn lần lượt trước từng mắt Front / Left / Right / Rear | Đúng topic `/range/<hướng>` giảm về `~0.1 - 0.2 m` | Kiểm tra đúng cặp dây `Trig/Echo` (`PC0/1`, `PC2/3`, `PC4/5`, `PD2/PC12`) |
| **RPLIDAR A1M8** | Đứng trước mũi robot ở khoảng cách `1 m` | Trong RViz/Foxglove (`8765`), tia laser hiện ở phía `+X` cách tâm `~1 m` | Chỉnh `rpy` của `base_link_to_laser` trong `libot_core.xacro` |
| **AI Camera IMX500** | Gọi `curl -s http://127.0.0.1:9012/snapshot.jpg -o /tmp/test.jpg` & test port `9011` | Ảnh rõ, không bị ngược, nhận diện được QR/sách | Kiểm tra góc gắn camera & `imx500_scanner_server.py` |

---

## 6. Bước 5 — Thu thập Snapshot Config Hiện tại trên Pi về Repo

Sau khi kiểm tra xong, Agent cần đối chiếu và đồng bộ lại về repo:
1. Kiểm tra `robot_app/config/settings.json` và `.env` trên Pi (`LIBOT_BACKEND_URL`, `LIBOT_MQTT_HOST`, `LIBOT_SCANNER_DEVICE`, `LIBOT_RUNTIME_ID`).
2. Kiểm tra bản đồ đang lưu trong `/ros2_ws/maps/` trên Pi.
3. Kiểm tra `git status` / `git diff` trên Pi xem có patch nóng nào chưa được commit về repo chính không.
