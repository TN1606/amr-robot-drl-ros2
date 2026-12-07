# BÁO CÁO CƠ SỞ LÝ THUYẾT VÀ ĐỀ XUẤT MÔ PHỎNG

### **NGHIÊN CỨU ĐỘNG HỌC, MÔ PHỎNG VÀ ĐIỀU KHIỂN ROBOT DI ĐỘNG TỰ HÀNH (AGV/AMR) HAI BÁNH VI SAI NÉ VẬT CẢN**

---

**PHẠM VI: HAI TIÊU CHÍ ĐẦU CLO1 (15% + 15%)**
1. Mô hình hóa tọa độ và sơ đồ động học robot di động.
2. Mô hình hóa quan hệ vận tốc và không gian trạng thái.

* **Hướng triển khai:** Lý thuyết $\rightarrow$ Mô hình $\rightarrow$ Thuật toán $\rightarrow$ Kiểm chứng.
* **Nền tảng nguyên mẫu:** 2 motor GA25-370 12V/130 RPM, bánh $\varnothing 65\text{ mm}$, 1 bánh caster, 2 mạch cầu H BTS7960, vi điều khiển ESP32-S3, máy tính nhúng Raspberry Pi 4B, cảm biến RPLIDAR A1M8-R6.
* **Nguyên tắc báo cáo:** Kết quả tính toán bằng Python/mô phỏng trong tài liệu là mô phỏng lý tưởng; không được gọi là đo đạc thực nghiệm hay kết quả đã chạy ROS 2/SLAM trên robot thật.

*Tháng 10 năm 2026*

---

## MỤC LỤC
* **GIỚI THIỆU VÀ PHẠM VI**
* **CHƯƠNG 1. CƠ SỞ LÝ THUYẾT ĐỦ ĐỂ LẬP MÔ HÌNH**
  * 1.1. Hệ tọa độ, bánh chủ động và tâm quay tức thời
  * 1.2. Chứng minh động học thuận và động học ngược
  * 1.3. Không gian trạng thái và ràng buộc non-holonomic
  * 1.4. Liên hệ động lực học và đo quãng đường bằng encoder
* **CHƯƠNG 2. THIẾT KẾ MÔ PHỎNG VÀ KẾT QUẢ MINH HỌA**
  * 2.1. Đầu vào, cập nhật trạng thái và đầu ra
  * 2.2. Ba bài kiểm tra chuẩn của động học vi sai
  * 2.3. Độ nhạy tham số và bài toán định vị
* **CHƯƠNG 3. THUẬT TOÁN CÓ THỂ TRIỂN KHAI VÀ CÂN NHẮC**
  * 3.1. Kiến trúc điều khiển nhiều lớp
  * 3.2. Vòng PI tốc độ bánh và mô hình motor
  * 3.3. Bám đường: Pure Pursuit trước, điều khiển tránh vật cản sau
  * 3.4. So sánh các lựa chọn để triển khai
* **CHƯƠNG 4. LỘ TRÌNH MÔ PHỎNG VÀ KIỂM CHỨNG**
  * 4.1. Các bài thử theo thứ tự ít rủi ro
  * 4.2. Tham số mô phỏng dẫn tới ràng buộc chọn linh kiện
* **KẾT LUẬN**
* **TÀI LIỆU THAM KHẢO**

---

## GIỚI THIỆU VÀ PHẠM VI

Robot hai bánh vi sai (differential drive) dùng hai bánh chủ động điều khiển độc lập và một caster đỡ thân. Báo cáo xây dựng mô hình làm lõi của bộ mô phỏng, nhằm chứng minh robot có thể tiến, quay tại chỗ, chuyển động theo cung tròn và bám quỹ đạo. Sau đó, cùng một mô hình được dùng làm cầu nối tới encoder, điều khiển tốc độ bánh và ROS 2.

### Bảng 0.1. Ánh xạ trực tiếp vào hai tiêu chí rubric
| Rubric | Minh chứng trong tài liệu | Cách kiểm chứng |
| :--- | :--- | :--- |
| **CLO1–1 (15%): tọa độ và động học** | Hệ trục; chứng minh thuận/ngược từ lăn không trượt; ICR | 3 chuyển động chuẩn, đối chiếu phương trình và quỹ đạo |
| **CLO1–2 (15%): vận tốc và không gian trạng thái** | Trạng thái $[x, y, \theta]^T$; Jacobian; non-holonomic; động lực học mức khái quát | Tích phân quỹ đạo, odometry, sai số thông số, bám đường |

**Giới hạn phạm vi:** Ảnh rubric cung cấp chi tiết cho hai tiêu chí đầu CLO1; tài liệu này chuẩn bị nền tảng cho các phần CLO2–CLO4 sau, nhưng không tuyên bố đáp ứng rubric chi tiết CLO2–CLO4 khi chưa có tiêu chí đầy đủ.

### Bảng 0.2. Tham số đầu vào để mô phỏng (phân biệt số đo/giả thiết)
| Đại lượng | Giá trị dùng | Trạng thái |
| :--- | :---: | :--- |
| Bán kính bánh $r$ | $0.0325\text{ m}$ | Từ bánh $D = 65\text{ mm}$ đã chọn |
| Khoảng tâm bánh $b$ | $0.213\text{ m}$ | Giả thiết mô phỏng; phải đo tâm bánh thật |
| Chu kỳ tích phân $\Delta t$ | $0.01\text{ s}$ | Tham số chương trình Python |
| Tốc độ yêu cầu $v_d$ | $0.25\text{ m/s}$ | Mục tiêu thiết kế, chưa xác nhận có tải |
| CPR một bánh | $1967.1\text{ count/vòng}$ | Hiệu chuẩn cũ; encoder hiện còn lỗi, chưa nghiệm thu |
| Khối lượng $m$ | $2.5\text{ kg}$ | Giả thiết chỉ để tính mô-men sơ bộ |

---

## CHƯƠNG 1. CƠ SỞ LÝ THUYẾT ĐỦ ĐỂ LẬP MÔ HÌNH

### 1.1. Hệ tọa độ, bánh chủ động và tâm quay tức thời
Chọn hệ toàn cục $O_wXY$ và hệ thân $O_bx_by_b$ tại trung điểm trục nối hai bánh. Trục $x_b$ hướng về đầu xe, $y_b$ hướng sang trái. Tư thế của robot trong mặt phẳng là vector $q = [x, y, \theta]^T$. Hai bánh cách tâm một khoảng $b/2$; bánh caster quay tự do nên không tạo lệnh vận tốc chủ động.

Tại mỗi thời điểm, khi vận tốc góc $\omega \neq 0$, robot chuyển động quay quanh tâm quay tức thời (Instantaneous Center of Rotation - ICR), với bán kính cong:
$$R = \frac{v}{\omega}$$
* Khi $\omega = 0$: Bán kính cong $R \to \infty$, quỹ đạo là đường thẳng.
* Khi $v = 0$ và $\omega \neq 0$: Bán kính $R = 0$, robot quay tròn tại chỗ quanh tâm $O_b$.

---

### 1.2. Chứng minh động học thuận và động học ngược
**Giả thiết cốt lõi:** Tiếp xúc lăn không trượt theo phương dọc bánh và không trượt ngang.  
Gọi $\Omega_L, \Omega_R$ ($\text{rad/s}$) là tốc độ góc của bánh trái và bánh phải; vận tốc dài tiếp tuyến bánh là $v_L = r\Omega_L, v_R = r\Omega_R$. Tại hai bánh, vận tốc dọc thân bằng vận tốc tiến tại tâm cộng với thành phần do quay thân:
$$r\Omega_L = v - \frac{b}{2}\omega, \quad r\Omega_R = v + \frac{b}{2}\omega \tag{1.1}$$

Cộng và trừ hai vế của phương trình (1.1) thu được **phương trình động học thuận (Forward Kinematics)**:
$$v = \frac{r}{2}(\Omega_R + \Omega_L), \quad \omega = \frac{r}{b}(\Omega_R - \Omega_L) \tag{1.2}$$

Giải lại theo tốc độ góc từng bánh cho **phương trình động học ngược (Inverse Kinematics)** dùng khi điều khiển:
$$\Omega_L^* = \frac{v^* - \frac{b}{2}\omega^*}{r}, \quad \Omega_R^* = \frac{v^* + \frac{b}{2}\omega^*}{r} \tag{1.3}$$

*Kết luận cơ học:*
* $\Omega_L = \Omega_R \implies$ Xe tiến thẳng.
* $\Omega_L = -\Omega_R \implies$ Xe quay tại chỗ.
* $\Omega_L \neq \Omega_R \implies$ Xe chuyển động theo cung tròn.  
Đây là 3 phép thử bắt buộc để xác nhận tính đúng đắn của mô hình.

---

### 1.3. Không gian trạng thái và ràng buộc non-holonomic
Không gian tư thế của robot thuộc $SE(2)$, tối giản $q = [x, y, \theta]^T$. Phép biến đổi vận tốc từ hệ thân sang hệ toàn cục cho mô hình trạng thái:
$$\dot{q} = \begin{bmatrix} \dot{x} \\ \dot{y} \\ \dot{\theta} \end{bmatrix} = \begin{bmatrix} \cos\theta & 0 \\ \sin\theta & 0 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} v \\ \omega \end{bmatrix} \tag{1.4}$$

Ràng buộc không toàn phương (non-holonomic constraint) do giả thiết không trượt ngang dẫn đến dạng Pfaffian ở cấp vận tốc:
$$-\sin\theta \cdot \dot{x} + \cos\theta \cdot \dot{y} = 0 \tag{1.5}$$

*Ý nghĩa vật lý:* Robot có 3 biến trạng thái $(x, y, \theta)$ nhưng chỉ có 2 bậc tự do điều khiển tức thời $(v, \omega)$. Robot không thể dịch ngang tức thời khi góc $\theta$ đang giữ cố định. Tuy nhiên, robot có thể chuyển vị lệch ngang bằng chuỗi thao tác tiến và xoay kết hợp, do đó không được đặt $\dot{y} = 0$ cho mọi tư thế. Khi tính đường tránh vật cản, một waypoint hợp lệ về mặt hình học chưa chắc tạo ra lệnh vận tốc hợp lệ ngay lập tức.

---

### 1.4. Liên hệ động lực học và đo quãng đường bằng encoder
Động học không xét lực. Để mở rộng sang mô phỏng có tải, cân bằng lực và mô-men dạng tối giản:
$$m\dot{v} = F_L + F_R - F_c, \quad I_z \dot{\omega} = \frac{b}{2}(F_R - F_L) - M_c \tag{1.6}$$
Trong đó $I_z, F_c, M_c$ chưa được định danh thực nghiệm, nên chưa đủ cơ sở mô phỏng chính xác động lực học motor và ma sát.

Về định vị từ hai encoder (số xung đếm từng chu kỳ $\Delta N_L, \Delta N_R$ với độ phân giải $C_i$ xung/vòng):
$$\Delta s_i = \frac{2\pi r_i}{C_i}\Delta N_i, \quad \Delta s = \frac{\Delta s_R + \Delta s_L}{2}, \quad \Delta \theta = \frac{\Delta s_R - \Delta s_L}{b} \tag{1.7}$$

Với chuyển động cong, cập nhật tư thế tại giữa góc quay một bước tích phân (Runge-Kutta bậc 2):
$$x_{k+1} \approx x_k + \Delta s \cos\left(\theta_k + \frac{\Delta \theta}{2}\right), \quad y_{k+1} \approx y_k + \Delta s \sin\left(\theta_k + \frac{\Delta \theta}{2}\right) \tag{1.8}$$
*Ý nghĩa đối với mô phỏng:* Vùng kiểm chứng quan trọng nhất là $r_L, r_R, b$ và $C_L, C_R$; sai số của chúng tích lũy trực tiếp vào odometry và ảnh hưởng chất lượng SLAM.

---

## CHƯƠNG 2. THIẾT KẾ MÔ PHỎNG VÀ KẾT QUẢ MINH HỌA

### 2.1. Đầu vào, cập nhật trạng thái và đầu ra
Bộ mô phỏng mức động học nhận đầu vào là cặp lệnh $(v^*, \omega^*)$. Tại bước $k$, tính $(\Omega_L^*, \Omega_R^*)$ từ (1.3), rồi cập nhật $q_k$ với chu kỳ $\Delta t = 0.01\text{ s}$. Đối với vận tốc hằng trên từng bước, tích phân chính xác theo cung tròn:
$$\begin{aligned}
x_{k+1} &= x_k + \frac{v}{\omega}\left[\sin(\theta_k + \omega\Delta t) - \sin\theta_k\right] \\
y_{k+1} &= y_k - \frac{v}{\omega}\left[\cos(\theta_k + \omega\Delta t) - \cos\theta_k\right] \\
\theta_{k+1} &= \theta_k + \omega\Delta t \quad (\omega \neq 0)
\end{aligned} \tag{2.1}$$
Nếu $\omega = 0$, sử dụng: $\Delta x = v\Delta t \cos\theta, \Delta y = v\Delta t \sin\theta$. Phương án này tránh sai số tích phân Euler khi robot rẽ gắt.

---

### 2.2. Ba bài kiểm tra chuẩn của động học vi sai
### Bảng 2.1. Giá trị cuối từ phép tích phân mô hình (không phải thực nghiệm)
| Kịch bản | Lệnh đầu vào | Kết quả tư thế cuối $(x, y, \theta)$ |
| :--- | :--- | :--- |
| **Tiến thẳng** | $v = 0.25\text{ m/s}$ trong $3\text{ s}$ | $(0.750\text{ m}; 0.000\text{ m}; 0.00\text{ rad})$ |
| **Quay tại chỗ** | $v = 0; \omega = 0.6\text{ rad/s}$ trong $\approx \pi/\omega\text{ s}$ | $(0.000\text{ m}; 0.000\text{ m}; 180.1^\circ)$ |
| **Quỹ đạo tròn** | $v = 0.20\text{ m/s}; \omega = 0.40\text{ rad/s}$ trong $5\text{ s}$ | $(0.455\text{ m}; 0.708\text{ m}; 2.00\text{ rad})$ |

* **Hình 1:** Quỹ đạo mô phỏng 3 lệnh chuẩn với $r = 0.0325\text{ m}, b = 0.213\text{ m}, \Delta t = 0.01\text{ s}$ (`hinh1_quy_dao_3_chuyen_dong_chuan.png`).
* **Hình 2:** Tốc độ bánh xe tính từ động học ngược $n_L, n_R$ ứng với tiến thẳng ($73.5\text{ RPM}$), quay tại chỗ ($\pm 18.8\text{ RPM}$), và đi theo cung ($46.3\text{ RPM}$ và $71.3\text{ RPM}$) (`hinh2_toc_do_banh_dong_hoc_nguoc.png`).

---

### 2.3. Độ nhạy tham số và bài toán định vị
Trong thử nghiệm số: Mô hình xe thật dùng $b = 0.213\text{ m}$, nhưng bộ thuật toán Odometry lại dùng nhầm $\hat{b} = 0.200\text{ m}$, cùng tín hiệu bánh và lệnh $v = 0.20\text{ m/s}, \omega = 0.40\text{ rad/s}$ trong $8\text{ s}$.
* **Kết quả:** Lệch vị trí cuối khoảng **$0.122\text{ m}$**, lệch góc hướng la bàn khoảng **$11.9^\circ$** (`hinh3_sai_so_dinh_vi_do_sai_b.png`).
* **Ý nghĩa:** Không được lấy chiều rộng mica làm $b$; bắt buộc phải đo khoảng cách tâm tiếp xúc của hai bánh sau khi lắp ráp và hiệu chuẩn lại trên robot.

---

## CHƯƠNG 3. THUẬT TOÁN CÓ THỂ TRIỂN KHAI VÀ CÂN NHẮC

### 3.1. Kiến trúc điều khiển nhiều lớp
```mermaid
graph TD
    A["Tầng Lập kế hoạch: A*, Pure Pursuit hoặc Nav2 (Raspberry Pi 4)"] -->|Lệnh thân: v*, w*| B["Động học ngược: Tính w_L*, w_R*"]
    B --> C["Tầng Chấp hành: 2 vòng PI tốc độ độc lập + Anti-windup + Watchdog (ESP32-S3)"]
    C -->|PWM| D["Mạch công suất: 2 BTS7960 -> 2 Motor GA25-370 -> Bánh xe"]
    D -->|Đĩa từ| E["Encoder A/B -> Đọc đếm xung có dấu -> Tính RPM & Odometry"]
    E -->|Gửi phản hồi| C
    E -->|Topic /odom| A
```

---

### 3.2. Vòng PI tốc độ bánh và mô hình motor
Đối với từng bánh $i \in \{L, R\}$, đặt sai lệch tốc độ $e_i(k) = n_i^*(k) - \hat{n}_i(k)$ tính bằng RPM. Dạng thuật toán PI rời rạc có bão hòa:
$$u_i(k) = \text{sat}_{[-255, 255]} \left[ K_p e_i(k) + K_i \Delta t \sum_{j=0}^k e_i(j) \right] \tag{3.1}$$
* Khi $u$ đạt giới hạn, cơ chế **anti-windup** phải ngừng tích lũy khâu tích phân để chống vọt lố.
* Khi mất xung encoder, khóa chân EN thay vì tăng PWM hết cỡ.
* Mô hình bậc một động cơ: $\tau_m \dot{\Omega} + \Omega = K_m u$ cần được nhận dạng thực nghiệm từ motor có tải thật.

---

### 3.3. Bám đường: Pure Pursuit trước, điều khiển tránh vật cản sau
Pure Pursuit chọn điểm nhìn trước trên quỹ đạo cách xe một khoảng nhìn trước $L_d$. Nếu điểm đó lệch một góc $\alpha$ so với hướng xe, độ cong và tốc độ quay đặt được tính bằng:
$$\kappa = \frac{2\sin\alpha}{L_d}, \quad \omega^* = v^* \kappa \tag{3.2}$$

Thử nghiệm số với $L_d = 0.32\text{ m}, v \le 0.22\text{ m/s}, |\omega| \le 0.85\text{ rad/s}$. Xuất phát từ tư thế lệch ban đầu $(-0.12\text{ m}, -0.08\text{ m}, 0.15\text{ rad})$:
* Lỗi tới đích cuối: khoảng **$0.045\text{ m}$**.
* Sai số RMS khoảng cách tới đường mẫu: **$0.029\text{ m}$** (`hinh4_bam_quy_dao_pure_pursuit.png`).
* *Lưu ý quan trọng:* Không đánh đồng Pure Pursuit với tránh vật cản. Pure Pursuit chỉ bám đường có sẵn; muốn né vật cản bắt buộc phải có khối lập đường đi động và đánh giá va chạm bằng LiDAR / Costmap (như Nav2 hoặc DRL).

---

### 3.4. So sánh các lựa chọn để triển khai
| Khối chức năng | Lựa chọn đề xuất | Vì sao / Giới hạn |
| :--- | :--- | :--- |
| **Mô hình lõi** | Động học vi sai + tích phân cung tròn chính xác | Gọn gàng, kiểm chứng trực tiếp CLO1; bỏ qua lực/trượt |
| **Tốc độ bánh** | PI độc lập + anti-windup + watchdog | Phù hợp ESP32; phải sửa lỗi đếm xung encoder |
| **Định vị ngắn hạn** | Wheel odometry, đo chính xác $r_L, r_R, b$ | Dễ triển khai; trôi dạt theo thời gian tích lũy |
| **Bám đường ban đầu**| Pure Pursuit | Dễ giải thích, có code mô phỏng; chưa có né vật cản |
| **Lập đường A–B** | A* / Smac 2D trên Occupancy Grid | Phù hợp bản đồ 2D; bắt buộc xét biên dạng robot |
| **Tránh vật cản** | Costmap + Regulated Pure Pursuit / DWB (Nav2) | Hoàn thiện hơn stop-on-range; cần kiểm thử mô phỏng |
| **Tạo bản đồ** | SLAM Toolbox + `/scan` + `/odom` + `TF` | Cần dữ liệu LiDAR và Odometry ổn định |

---

## CHƯƠNG 4. LỘ TRÌNH MÔ PHỎNG VÀ KIỂM CHỨNG

### 4.1. Các bài thử theo thứ tự ít rủi ro
### Bảng 4.1. Bộ kịch bản đề xuất và tiêu chí quan sát
| Bài thử | Đầu ra cần lưu | Điều kiện đánh giá |
| :--- | :--- | :--- |
| **M1. Tiến, quay, cung** | $x(t), y(t), \theta(t), \Omega_{L,R}$ | Khớp nghiệm giải tích công thức (1.2)–(2.1) |
| **M2. Nhiễu tham số** | Sai số tư thế khi $b, r, C$ bị lệch | Phân tích độ nhạy và lên kế hoạch hiệu chuẩn |
| **M3. PI mô phỏng** | RPM đặt/thực, PWM, thời gian xác lập | Chỉ đánh giá khi đã nhận dạng động cơ |
| **M4. Bám waypoint** | Sai số ngang, sai số góc, sai số đích | So sánh khi thay đổi $L_d$ và vận tốc $v$ |
| **M5. Môi trường có vật cản** | Quỹ đạo tránh cản, Costmap, cự ly an toàn | Chỉ xác nhận khi có kiểm tra va chạm (collision check) |
| **M6. ROS 2 trên máy ảo / Pi 4** | `/scan`, `/odom`, `TF`, `/map`, `/cmd_vel` | Kiểm tra từng topic hoạt động trước khi chạy Nav2 |

---

### 4.2. Tham số mô phỏng dẫn tới ràng buộc chọn linh kiện
* **Yêu cầu tốc độ:** Với $D = 0.065\text{ m}, v_d = 0.25\text{ m/s}$, tốc độ quay tại trục bánh cần đạt:
  $$n_{\text{req}} = \frac{60 v_d}{\pi D} \approx 73.5\text{ vòng/phút (RPM)} \tag{4.1}$$
* **Mô-men sơ bộ:** Với $m = 2.5\text{ kg}, a_d = 0.3\text{ m/s}^2, C_{rr} = 0.03$, hệ số an toàn $S = 3$:
  $$\tau_{\text{req}} \ge S \frac{(m a_d + C_{rr}mg)r}{2} \approx 0.0724\text{ N}\cdot\text{m/bánh} \tag{4.2}$$
* **Encoder:** Với $C = 1967.1\text{ count/vòng}, T_s = 0.1\text{ s}$, ở $30\text{ RPM}$ có khoảng $98.4\text{ count/chu kỳ}$, độ phân giải đo tốc độ đạt $\Delta n \approx 0.305\text{ RPM/count}$.

### Bảng chốt linh kiện và quyết định
| Linh kiện | Ràng buộc từ mô phỏng | Quyết định |
| :--- | :--- | :--- |
| **2 bánh $\varnothing 65$ + GA25-370 130RPM** | $n \ge 73.5\text{ RPM}$ có tải, $\tau \ge 0.0724\text{ N}\cdot\text{m}$ | Giữ có điều kiện, đo tốc độ/mô-men theo tải thật |
| **Encoder A/B + ESP32-S3** | Đếm 2 chiều, chu kỳ PI $0.1\text{ s}$ | Giữ, chưa nghiệm thu đường encoder |
| **2 BTS7960 + pin 3S** | Đảo chiều độc lập, PWM $20\text{ kHz}$ | Giữ, kiểm tra điện áp/dòng khởi động |
| **Raspberry Pi 4B + RPLIDAR A1** | Xử lý `/scan`, `/odom`, `TF` cho SLAM/Nav2 | Giữ để kiểm thử sau khi odometry ổn định |
| **Caster + Khung mica** | Ảnh hưởng lực cản lăn $C_{rr}$ và cân bằng | Đo chiều cao và ma sát tiếp xúc |

---

## KẾT LUẬN

Hai tiêu chí đầu của CLO1 được trình bày qua hệ tọa độ, điều kiện lăn không trượt, động học thuận/ngược và mô hình trạng thái có ràng buộc non-holonomic. Phần mô phỏng Python đã thực hiện ba chuyển động chuẩn, minh họa sai số tham số $b$ và chạy thử Pure Pursuit ở môi trường không có vật cản. 

Đây là **minh chứng mô hình số**, chưa phải xác nhận robot có khả năng tránh vật cản thực tế. Đối với giai đoạn tiếp theo, nhóm tập trung triển khai bước **M6 (Mô phỏng 3D trên ROS 2 + Gazebo)** để kiểm chứng tích hợp toàn diện các topic `/scan`, `/odom`, `TF` và thuật toán né vật cản trong môi trường vật lý số trước khi bàn giao đề tài.

---

## TÀI LIỆU THAM KHẢO
1. Tài liệu học phần, *Động học Robot di động*, Bài 3.
2. Columbia University, *CS W4733 Notes: Differential Drive Robots*.
3. Dellaert, F. và Hutchinson, S., *Introduction to Robotics and Perception*, mục 5.2.
4. ros2_control, *diff_drive_controller: User Documentation*.
5. Nav2 Documentation, *Regulated Pure Pursuit, DWB Controller*. docs.nav2.org.
6. Nav2 Documentation, *Smac Planner*.
7. Macenski, S. và cộng sự, *SLAM Toolbox*. GitHub.
