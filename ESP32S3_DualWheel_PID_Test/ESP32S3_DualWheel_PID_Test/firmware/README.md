# HỆ THỐNG ĐIỀU KHIỂN TỐC ĐỘ 2 BÁNH XE ROBOT (CLOSED-LOOP PID)
**ESP32-S3 N16R8 • 2x BTS7960 • 2x GA25-370 Encoders • Web Serial Cyberpunk Dashboard**

---

## 1. TỔNG QUAN HỆ THỐNG
Dự án cung cấp giải pháp điều khiển vận tốc góc độc lập hai bánh xe (Differential Drive) vòng kín chất lượng cao cho robot tự hành:
- **Vi điều khiển**: ESP32-S3 N16R8 (Dual-core 240MHz, 8MB Octal PSRAM, 16MB Flash).
- **Mạch công suất**: 2x Module cầu H BTS7960 (43A Max, điều khiển PWM 20kHz êm ái, không có tiếng rít).
- **Động cơ**: 2x Động cơ giảm tốc GA25-370 (12V DC, tốc độ định mức tối đa 130 RPM).
- **Cảm biến góc (Encoder)**: Cảm biến từ Hall 2 pha (Quadrature), độ phân giải ~1967.10 xung/vòng trục ra (chế độ giải mã phần cứng 4X).
- **Giao diện người dùng**: Dashboard Web Cyberpunk thời gian thực xây dựng bằng Tailwind CSS, kết nối trực tiếp với ESP32-S3 qua **Web Serial API** (không cần cài đặt thêm phần mềm trung gian).

---

## 2. SƠ ĐỒ ĐẤU NỐI PHẦN CỨNG (PIN MAP)

### 2.1. Bánh Trái (Left Motor & Encoder)
| Thiết bị | Chân thiết bị | Chân ESP32-S3 | Chức năng |
| :--- | :--- | :--- | :--- |
| **BTS7960 Trái** | RPWM | **GPIO 4** | Xung PWM chiều tiến |
| | LPWM | **GPIO 5** | Xung PWM chiều lùi |
| | R_EN | **GPIO 6** | Kích hoạt nửa cầu phải (Enable HIGH) |
| | L_EN | **GPIO 7** | Kích hoạt nửa cầu trái (Enable HIGH) |
| | VCC (Logic) | **5V (ESP32)** | Nguồn logic 5V |
| | GND | **GND (ESP32)** | Mass logic chung |
| | B+ / B- | **Pin 3S (11.1V - 12V)** | Nguồn động lực riêng |
| **Encoder Trái** | Dây Vàng (Pha A) | **GPIO 8** | Kênh xung A (PCNT Unit 0 Ch0) |
| | Dây Xanh lá (Pha B) | **GPIO 9** | Kênh xung B (PCNT Unit 0 Ch1) |
| | VCC Encoder | **3V3 (ESP32)** | Nguồn nuôi cảm biến Hall |
| | GND Encoder | **GND (ESP32)** | Mass cảm biến |

### 2.2. Bánh Phải (Right Motor & Encoder)
| Thiết bị | Chân thiết bị | Chân ESP32-S3 | Chức năng |
| :--- | :--- | :--- | :--- |
| **BTS7960 Phải** | RPWM | **GPIO 15** | Xung PWM chiều tiến |
| | LPWM | **GPIO 16** | Xung PWM chiều lùi |
| | R_EN | **GPIO 17** | Kích hoạt nửa cầu phải (Enable HIGH) |
| | L_EN | **GPIO 18** | Kích hoạt nửa cầu trái (Enable HIGH) |
| | VCC (Logic) | **5V (ESP32)** | Nguồn logic 5V |
| | GND | **GND (ESP32)** | Mass logic chung |
| | B+ / B- | **Pin 3S (11.1V - 12V)** | Nguồn động lực riêng |
| **Encoder Phải** | Dây Vàng (Pha A) | **GPIO 10** | Kênh xung A (PCNT Unit 1 Ch0) |
| | Dây Xanh lá (Pha B) | **GPIO 11** | Kênh xung B (PCNT Unit 1 Ch1) |
| | VCC Encoder | **3V3 (ESP32)** | Nguồn nuôi cảm biến Hall |
| | GND Encoder | **GND (ESP32)** | Mass cảm biến |

> ⚠️ **LƯU Ý NGUỒN CẤP AN TOÀN:**
> - Tuyệt đối không nối nguồn 12V vào chân 5V hoặc 3V3 của ESP32.
> - Mass (GND) của nguồn pin 12V và GND của ESP32 phải được nối chung để đồng mức tham chiếu logic.
> - Các chân R_IS và L_IS trên mạch BTS7960 để hở (không sử dụng).

---

## 3. CÔNG NGHỆ NỔI BẬT TRONG FIRMWARE

### 3.1. Đọc Encoder bằng Khối Phần Cứng ESP32-S3 PCNT (Pulse Counter 4X)
- Toàn bộ tín hiệu xung encoder được đếm bằng khối phần cứng silicon **PCNT** (`PCNT_UNIT_0` cho bánh trái, `PCNT_UNIT_1` cho bánh phải).
- **Bộ lọc nhiễu phần cứng (Hardware Glitch Filter)**: Khử toàn bộ các xung nhiễu điện từ < 2.5 µs sinh ra do đóng cắt PWM 20kHz từ BTS7960.
- **Tải CPU 0%**: CPU không phải xử lý hàng nghìn ngắt/giây, không bao giờ bị nghẽn ngắt hay nhảy lùi xung ("chạy loạn").

### 3.2. Chuẩn Hoá Chiều Quay Đối Xứng
- Do động cơ lắp đối xứng hai bên xe, chiều quay trục cơ khí của bánh phải bị ngược so với bánh trái.
- Firmware tích hợp sẵn cờ đảo pha phần cứng:
```cpp
constexpr bool LEFT_ENC_INVERT  = true;
constexpr bool RIGHT_ENC_INVERT = true;
```
Đảm bảo cả 2 bánh **luôn đếm số Dương (+)** khi xe chạy tiến và đếm số Âm (-) khi chạy lùi.

### 3.3. Thuật Toán Vận Tốc PID & Chống Bão Hòa Tích Phân (Anti-Windup)
- **Tần số điều khiển**: 20 Hz (chu kỳ `CONTROL_PERIOD_MS = 50ms`), phản hồi êm ái, bám đích mượt mà.
- **Mở rộng trần tích phân (`INTEGRAL_TERM_MAX = 255.0f`)**: Giải phóng 100% công suất PWM, giúp động cơ đạt đúng dải vận tốc tối đa **120 – 130 RPM**.
- **Clamping Anti-Windup**: Tự động ngắt khâu tích phân ngay khi PWM chạm trần 255 để triệt tiêu hiện tượng vọt lố (overshoot).
- **Đạo hàm trên biến đo (Derivative on Measurement)**: Dập tắt hiện tượng giật cục (derivative kick) khi đổi đột ngột tốc độ đặt (Setpoint).
- **Bù vùng chết hộp số**: Ngưỡng `PWM_MIN_RUNNING = 25.0f` giúp bánh xe khởi động mượt ở tốc độ thấp.

---

## 4. GIAO THỨC TRUYỀN THÔNG SERIAL (BAUDRATE: 115200)

Firmware giao tiếp hai chiều với máy tính qua cổng USB CDC ảo với các cú pháp chuẩn:

### 4.1. Lệnh Điều Khiển Gửi Từ PC / Web
| Lệnh | Ý nghĩa | Ví dụ |
| :--- | :--- | :--- |
| `SET,side,rpm,kp,ki,kd,cpr` | Cài đặt thông số PID & CPR cho bánh (side = `L` hoặc `R`) | `SET,L,30,1.8,3.0,0.02,1967.10` |
| `RUN,side` | Bắt đầu chạy bánh (`L`: Trái, `R`: Phải, `B`: Cả hai) | `RUN,B` |
| `STOP,side` | Dừng động cơ (`L`, `R`, hoặc `B`) | `STOP,B` |
| `ZERO,side` | Đặt lại số xung encoder về 0 | `ZERO,B` |
| `PWM,side,val` | Chạy vòng hở trực tiếp mức PWM (-255 đến 255) để test phần cứng | `PWM,B,70` |
| `DIAG` | Quét chẩn đoán logic và đếm xung 4 chân GPIO 8, 9, 10, 11 | `DIAG` |
| `PING` | Heartbeat giữ kết nối (trả về `PONG`) | `PING` |
| `GET` | Yêu cầu đọc cấu hình thông số hiện tại | `GET` |

### 4.2. Gói Tin Telemetry Nhận Từ ESP32-S3 (Mỗi 200ms)
```text
TEL,L,targetRPM,actualRPM,pwm,error,leftCount,R,targetRPM,actualRPM,pwm,error,rightCount
```
- Ví dụ: `TEL,L,30.00,29.85,78.2,0.15,1450,R,30.00,30.12,79.0,-0.12,1462`

---

## 5. HƯỚNG DẪN SỬ DỤNG GIAO DIỆN WEB (`robot_dashboard.html`)

### 5.1. Khởi chạy
1. Sử dụng trình duyệt **Google Chrome** hoặc **Microsoft Edge** (hỗ trợ Web Serial API).
2. Nhấp đúp chuột mở file:
   ```text
   robot_dashboard.html
   ```
   *(Hoặc truy cập: `file:///đường_dẫn_tới_thư_mục/robot_dashboard.html`)*.

### 5.2. Kết nối và Vận hành
1. Bấm nút **"Kết nối ESP32-S3"** ở góc trên bên phải.
2. Cửa sổ trình duyệt hiện ra $ightarrow$ chọn cổng **`COM8`** (hoặc cổng tương ứng của ESP32-S3) $ightarrow$ bấm **Connect**.
3. **Lái xe bằng bàn phím**:
   - Phím **W** / **Mũi tên lên**: Tiến thẳng
   - Phím **S** / **Mũi tên xuống**: Lùi
   - Phím **A** / **Mũi tên trái**: Rẽ trái
   - Phím **D** / **Mũi tên phải**: Rẽ phải
   - Phím **Q**: Quay trái tại chỗ (Pivot Left)
   - Phím **E**: Quay phải tại chỗ (Pivot Right)
   - Phím **Space (Dấu cách)**: Dừng khẩn cấp
4. **Chuyển chế độ**:
   - **CLOSED-LOOP PID**: Điều khiển bám tốc độ theo RPM (Dải 10 – 130 RPM).
   - **OPEN-LOOP PWM**: Điều khiển công suất điện áp trực tiếp (Dải 25 – 255 PWM).
5. **Đồ thị thời gian thực (Canvas Chart 10Hz)**:
   - Màu vàng nét đứt: Tốc độ đặt mục tiêu (`Target RPM`).
   - Màu xanh Cyan: Tốc độ bánh trái (`Left RPM`).
   - Màu xanh Emerald: Tốc độ bánh phải (`Right RPM`).

---

## 6. THÔNG SỐ CÀI ĐẶT PID MẪU CHO ĐỘNG CƠ GA25-370

| Cấu hình | Kp | Ki | Kd | CPR | Đặc tính |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **Mặc định GA25** | `1.80` | `3.00` | `0.020` | `1967.10` | Cân bằng bám vệt, phản hồi nhanh, không vọt lố |
| **Êm ái (Smooth)** | `1.20` | `2.00` | `0.010` | `1967.10` | Tăng tốc từ từ, không giật khung xe, tiết kiệm pin |
| **Nhạy bén (Sport)** | `2.40` | `4.00` | `0.030` | `1967.10` | Phản ứng tức thì, bám đích dốc tải nặng |

---

## 7. BIÊN DỊCH VÀ NẠP FIRMWARE (PLATFORMIO CLI)

Khi cần chỉnh sửa code trong thư mục `firmware/`:
```powershell
# Di chuyển vào thư mục firmware
cd firmware

# Biên dịch mã nguồn
pio run

# Nạp firmware vào board ESP32-S3 qua cổng COM8
pio run -t upload --upload-port COM8

# Mở Serial Monitor theo dõi log
pio device monitor -b 115200
```

---

## 8. XỬ LÝ SỰ CỐ THƯỜNG GẶP (TROUBLESHOOTING)

1. **Bấm "Kết nối" trên web báo "Access is denied" / Không mở được cổng:**
   - *Nguyên nhân*: Cổng COM8 đang bị mở bởi 1 tab web khác hoặc Serial Monitor trong VS Code.
   - *Cách xử lý*: Tắt tab web cũ hoặc tắt Serial Monitor rồi bấm kết nối lại.
2. **Một bên bánh xe không quay dù PWM đã tăng:**
   - Kiểm tra nguồn 12V (Pin 3S) đã bật công tắc cấp vào chân `B+`, `B-` của BTS7960 chưa.
   - Kiểm tra 4 dây điều khiển (`RPWM`, `LPWM`, `R_EN`, `L_EN`) cắm đúng chân chưa.
3. **Xung encoder nhảy loạn hoặc chỉ đếm 0, 1, 2:**
   - Sử dụng nút **"Scan Chân (DIAG)"** trên web console:
     - Nếu một chân nào đó báo `0 (lvl=0)` hoặc `0 (lvl=1)` khi bánh đang quay: chân đó đang bị tuột dây hoặc chạm mass.
     - Cắm lại dây tín hiệu Pha A và Pha B của bên đó thật chặt.
