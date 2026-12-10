# 01. Đặc tả Phần cứng, Cơ khí & Sơ đồ Đấu nối (Hardware & Wiring Spec)

Tài liệu này tổng hợp thông số chuẩn xác từ bản vẽ lắp ráp (`robot_assembly_design.jpg`) và sơ đồ đấu nối tổng thể (`robot_overall_wwiring_diagram.jpg`), đồng thời đối chiếu với cấu hình phần mềm hiện tại trong `ros2_ws/` và `robot_app/` để làm chuẩn cho quá trình refactor.

---

## 1. Danh mục Thiết bị (BOM)

| STT | Thành phần | Số lượng | Vai trò chính | Giao tiếp / Nguồn |
| --- | --- | --- | --- | --- |
| 1 | **Raspberry Pi 5** | 1 | Máy tính trung tâm (ROS 2 Jazzy, Nav2, MQTT, AI/Workflow) | 5.1V (Buck), USB, CSI, UART |
| 2 | **STM32F407VET6 (F4VE V2.0)** | 1 | MCU thời gian thực (PID động cơ, đọc encoder, IMU, siêu âm, pin) | 5.1V (Buck), UART, I2C, PWM/GPIO |
| 3 | **RPLIDAR A1M8 (360°)** | 1 | LiDAR 2D quét 360° phục vụ SLAM, AMCL, Costmap, căn kệ | USB → Raspberry Pi 5 |
| 4 | **Raspberry Pi AI Camera IMX500** | 1 | Camera AI biên: quét QR sách, phát hiện sách/nghiêng, phát hiện vật cản | MIPI CSI → Raspberry Pi 5 |
| 5 | **GA25-370 DC Gear Motor + Encoder** | 4 | Động cơ DC giảm tốc có encoder kênh A/B quadrature | 11.1V (qua L298N), Encoder → STM32 |
| 6 | **Bánh xe Mecanum (60 mm)** | 4 | Truyền động đa hướng (holonomic: tiến/lùi, đi ngang, xoay tại chỗ) | Gắn trục 4 động cơ GA25-370 |
| 7 | **L298N Motor Driver Module** | 2 | Mạch cầu H điều khiển 4 động cơ (Driver 1: M1, M2; Driver 2: M3, M4) | 11.1V từ pin, PWM/DIR từ STM32 |
| 8 | **Pin Li-ion 3S (11.1V / 12.6V, 7500mAh)** | 1 | Nguồn chính cho toàn robot | 11.1V trực tiếp tới L298N & Buck |
| 9 | **DC-DC Buck Converter (11.1V → 5.1V, 20A)** | 1 | Hạ áp ổn định cấp cho Pi 5 và STM32 | In: 11.1V, Out: 5.1V |
| 10 | **HC-SR04 Ultrasonic Sensor** | 4 | Cảm biến siêu âm tầm gần 4 hướng (Front, Left, Right, Rear) | Trig/Echo GPIO → STM32 |
| 11 | **GY-BNO055 IMU Sensor (9-DOF)** | 1 | Cảm biến quán tính (gia tốc, con quay hồi chuyển, từ trường, quaternion) | I2C (`PB10`/`PB11`) → STM32 |
| 12 | **INA226 Voltage & Current Sensor** | 1 | Đo điện áp/dòng điện pin phục vụ telemetry & auto-charge | I2C (`PB10`/`PB11`) → STM32 |
| 13 | **Khung Acrylic (3 tầng)** | 3 | Kết cấu cơ khí 3 lớp (đáy 5 mm, tầng trên 3 mm) | — |

---

## 2. Thông số Cơ khí & Hình học

- **Kích thước khung Acrylic (Length × Width):** `300 × 240 mm`
  - Tấm đáy (base plate): dày `5 mm`
  - Các tấm tầng trên (upper plates): dày `3 mm`
  - Khoảng cách giữa các tầng: `50 mm`
- **Bánh xe Mecanum:** đường kính `60 mm` (bán kính `0.03 m`, chu vi $\approx 0.1885\text{ m}$).

> [!WARNING]
> **Sai lệch cần hiệu chuẩn giữa bản vẽ và code hiện tại:**
> 1. Trong [libot_core.xacro](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_description/urdf/libot_core.xacro), `base_link` đang khai báo hộp `0.30 × 0.30 × 0.16 m` (khung thực tế là `0.30 × 0.24 m`), và tâm bánh xe đặt tại `x = ±0.135 m, y = ±0.165 m` (`WHEEL_BASE = 0.27 m`, `TRACK_WIDTH = 0.33 m` trong `stm32_bridge.py`).
> 2. Trong [collision_monitor.yaml](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libot_bringup/config/collision_monitor.yaml) và [settings.json](file:///Users/mac/Projects/captones/Libbot_Robot/robot_app/config/settings.json), footprint đang là `[[0.165, 0.1825], [0.165, -0.1825], [-0.165, -0.1825], [-0.165, 0.1825]]` (`0.33 × 0.365 m`, đã tính phần bánh nhô ra ngoài khung).
> 3. Cần đo thực tế khoảng cách tâm trục bánh (front-to-rear và left-to-right) trên robot thật để đồng bộ 1 giá trị duy nhất vào URDF, `stm32_bridge.py` và `nav2.yaml`.

---

## 3. Kiến trúc Nguồn & Liên kết Tín hiệu

```text
[Pin Li-ion 3S 11.1V 7500mAh]
   ├──(11.1V)──► [INA226 Power Monitor] ──(I2C PB10/PB11)──► [STM32F407VET6]
   ├──(11.1V)──► [L298N Driver 1 (M1, M2)] & [L298N Driver 2 (M3, M4)]
   └──(11.1V)──► [DC-DC Buck 5.1V 20A]
                    ├──(5.1V)──► [Raspberry Pi 5]
                    └──(5.1V)──► [STM32F407VET6]

[RPLIDAR A1M8] ────(USB)────────► [Raspberry Pi 5]
[AI Camera IMX500] ─(MIPI CSI)──► [Raspberry Pi 5]
[STM32F407VET6] ───(UART PC10/PC11, 115200bps)──► [Raspberry Pi 5]
```

---

## 4. Bảng Đấu nối Chân STM32F407VET6

### 4.1. Giao tiếp với Raspberry Pi 5 & Bus I2C

| Chức năng | Chân STM32 | Kết nối tới | Ghi chú |
| --- | --- | --- | --- |
| **UART TX** | `PC10` | RPi 5 `RX` | Giao thức gói tin văn bản/binary với `stm32_bridge` (`115200` baud) |
| **UART RX** | `PC11` | RPi 5 `TX` | Nối chung `GND` giữa Pi 5 và STM32 |
| **I2C SCL** | `PB10` | GY-BNO055 `SCL`, INA226 `SCL` | Bus I2C dùng chung cho IMU và cảm biến nguồn |
| **I2C SDA** | `PB11` | GY-BNO055 `SDA`, INA226 `SDA` | Cần điện trở kéo lên (pull-up) phù hợp mức 3.3V |

### 4.2. Động cơ & Encoder (4× GA25-370)

> [!NOTE]
> Bảng dưới đây lấy **theo code firmware thật** trong `Libbot_STM32` ([motor.h](file:///Users/mac/Projects/captones/Libbot_STM32/Core/Inc/motor.h), [motor.c](file:///Users/mac/Projects/captones/Libbot_STM32/Core/Src/motor.c)) và [stm32_bridge.py](file:///Users/mac/Projects/captones/Libbot_Robot/ros2_ws/src/libbot_stm32/libbot_stm32/stm32_bridge.py) (làm chuẩn chính xác; ảnh sơ đồ dây trước đó bị AI sinh nhầm nhãn M2/M3 và nhầm `PD12`).

| Kênh | Vị trí chuẩn (theo Code STM32 & ROS 2) | PWM (Timer) | DIR (L298N) | Encoder (Timer) |
| --- | --- | --- | --- | --- |
| **M1** | **Front Left** (Trước trái, sign `+1`) | `PA0` (`TIM2_CH1`) | `PA1`, `PA2` | `PA6`, `PA7` (`TIM3`) |
| **M2** | **Front Right** (Trước phải, sign `-1`) | `PA3` (`TIM2_CH4`) | `PA4`, `PA5` | `PD12`, `PD13` (`TIM4`) |
| **M3** | **Rear Left** (Sau trái, sign `+1`) | `PB14` (`TIM12_CH1`) | `PB8`, `PB9` | `PE9`, `PE11` (`TIM1`) |
| **M4** | **Rear Right** (Sau phải, sign `-1`) | `PB15` (`TIM12_CH2`) | `PB12`, `PB13` | `PC6`, `PC7` (`TIM8`) |

- **Thông số PID & Giới hạn trong Firmware STM32** ([motor.h](file:///Users/mac/Projects/captones/Libbot_STM32/Core/Inc/motor.h), [robot.h](file:///Users/mac/Projects/captones/Libbot_STM32/Core/Inc/robot.h)):
  - `MOTOR_PWM_MAX = 4199`, `MOTOR_MIN_PWM = 250` (thắng ma sát tĩnh)
  - `MOTOR_ENCODER_CPR = 1980.0`, `MOTOR_WHEEL_DIAMETER_MM = 60.0`
  - `ROBOT_L = 0.135 m`, `ROBOT_W = 0.165 m` (`WHEEL_BASE = 0.27 m`, `TRACK_WIDTH = 0.33 m`)
  - `MOTOR_PID_PERIOD_MS = 20 ms` (50 Hz), `MOTOR_MAX_WHEEL_MM_S = 400.0 mm/s`
  - `MAX_VX_MM_S = 1000`, `MAX_VY_MM_S = 1000`, `MAX_WZ_MRAD_S = 3000`
  - `ROBOT_CMD_TIMEOUT_MS = 500 ms` (tự phanh dừng nếu mất lệnh UART từ Raspberry Pi)
  - Động học ngược trong `Motor_SetVelocity`:
    - `m1 = vx + vy + k * wz`
    - `m2 = vx - vy - k * wz`
    - `m3 = vx - vy + k * wz`
    - `m4 = vx + vy - k * wz` (với `k = ROBOT_L + ROBOT_W = 0.30`)

### 4.3. Cảm biến Siêu âm (4× HC-SR04)

Theo [main.h](file:///Users/mac/Projects/captones/Libbot_STM32/Core/Inc/main.h#L60-L75), chân thực tế như sau (**không bị trùng `PD12`**, ảnh sơ đồ trước đó ghi nhầm `PD12` thay vì `PC12`):

| Hướng | Trig | Echo | Topic ROS 2 tương ứng |
| --- | --- | --- | --- |
| **Front** | `PC0` | `PC1` | `/range/front`, `/range_limited/front` |
| **Left** | `PC2` | `PC3` | `/range/left`, `/range_limited/left` |
| **Right** | `PC4` | `PC5` | `/range/right`, `/range_limited/right` |
| **Rear** | `PD2` | `PC12` | `/range/rear`, `/range_limited/rear` |

### 4.4. Kết nối 2 dây GPIO để Pi 5 Tự động nạp Firmware STM32 qua UART (Không chạm tay)

Để Raspberry Pi 5 tự đưa STM32F407VET6 vào chế độ ROM Bootloader (`USART3 PC10/PC11`) và nạp firmware từ xa qua SSH:

| Tín hiệu | Chân Raspberry Pi 5 (40-pin Header) | Chân STM32F407VET6 (F4VE V2.0) | Điện trở bảo vệ (Khuyến nghị) |
| --- | --- | --- | --- |
| **BOOT0** | **Pin 11 (`GPIO 17`)** | Chân **`BOOT0`** (chân giữa của hàng jumper `BOOT0`, **không** nối trực tiếp vào `GND`/`3V3`) | Nối tiếp điện trở `1 kΩ` |
| **NRST** | **Pin 13 (`GPIO 27`)** | Chân **`NRST`** (hoặc `RST` trên header SWD/GPIO) | Nối tiếp điện trở `1 kΩ` (hoặc điều khiển Open-Drain/Hi-Z) |

> [!CAUTION]
> **3 Quy tắc An toàn Bắt buộc khi đấu 2 dây này:**
> 1. **Phải tháo hẳn jumper `BOOT0` trên board STM32 trước khi cắm dây từ Pin 11 (`GPIO 17`)!** Nếu để nguyên jumper `BOOT0` đang cắm sang `GND` mà `GPIO 17` xuất mức HIGH (`3.3V`), chân GPIO của Pi 5 sẽ bị chập thẳng xuống `GND`.
> 2. **Trạng thái bình thường của `GPIO 27` (`NRST`):** Chỉ xuất `LOW (0)` trong `50–100 ms` để reset STM32, sau đó trả ngay về chế độ **Input / Hi-Z (thả nổi)** để dùng chung an toàn với điện trở kéo lên sẵn trên board và nút bấm `RESET` vật lý.
> 3. **Quy trình nạp chuẩn trên Pi 5:**
>    - Dừng container `libot_ros2_hardware` (nhả `/dev/serial0`).
>    - Kéo `GPIO 17 (BOOT0) = 1` → nháy `GPIO 27 (NRST) = 0` (`100 ms`) rồi thả Hi-Z → chờ `100 ms`.
>    - Chạy `stm32flash -w Libbot_STM32.bin -v -g 0x08000000 /dev/serial0`.
>    - Trả `GPIO 17 (BOOT0) = 0` → nháy `GPIO 27 (NRST) = 0` (`100 ms`) rồi thả Hi-Z để chạy firmware mới.
