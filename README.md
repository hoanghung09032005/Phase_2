# Tài Liệu Tổng Hợp Dự Án Xe Tự Lái (Ground Station & Firmware Hệ Thống)

## 1. Tổng quan dự án

Dự án tích hợp hệ thống điều khiển xe tự lái gồm 2 phần chính:

* **Hệ thống Nhúng STM32 (Firmware):** Xử lý điều khiển động cơ, thuật toán PID bám vạch, đọc trạng thái cảm biến hồng ngoại, và quản lý an toàn thời gian thực (Watchdog).


* **Trạm Mặt Đất Python (Ground Station):** Giao diện Tkinter chạy trên máy tính, kết nối qua Wi-Fi (TCP Port 8080) và nhận luồng video trực tiếp từ ESP32-S3 (Port 81).

Giao diện Python được phân thành 2 chế độ chính:

* **Mode 1 - Lái tay (Manual Control):** Điều khiển thủ công bằng bàn phím (WASD / Mũi tên) hoặc giao diện D-pad kết hợp xem camera hành trình không độ trễ.
* **Mode 2 - Tự động (Auto Patrol):** Xe tự động chạy theo thuật toán bám line, kết hợp quản lý các trạm đo và giám sát thông số từ xa.

---

## 2. Sơ đồ kết nối phần cứng & Cấu hình chân (Pinout)

### Nguồn điện hệ thống

* **Pin 12V** $\rightarrow$ Cấp trực tiếp cho động cơ (qua L298N) và nguồn vào mạch giảm áp LM2596.


* **Ngõ ra LM2596 (5.0V)** $\rightarrow$ Cấp cho chân `VIN`/`5V` của STM32, ESP32-S3, và nguồn nuôi cảm biến.


* **GND Chung** $\rightarrow$ **Bắt buộc** nối chung toàn bộ các mạng GND của các module để tránh nhiễu tín hiệu.



### Phân bổ chân Vi điều khiển & Giao tiếp

* **Giao tiếp giữa ESP32-S3 và STM32 (UART1):**
* ESP32-S3 TX (GPIO 47) $\rightarrow$ STM32 PA10 (RX của USART1, chân D2 trên Nucleo)


* ESP32-S3 RX (GPIO 21) $\leftarrow$ STM32 PA9 (TX của USART1, chân D8 trên Nucleo)


* *Lưu ý:* Tuyệt đối không cắm nhầm vào PA2/PA3 vì chân này đã bị chiếm dụng bởi mạch nạp ST-LINK trên board Nucleo.




* **Cụm Động cơ & PWM (TIM1):**
* PA8 = PWM Bánh trái, PA9 = PWM Bánh phải (đưa vào chân ENA/ENB của L298N).


* Chân điều khiển chiều quay: PA10, PB4, PB5, PB6.




* **Cụm Cảm biến Vạch:**
* Đọc trạng thái từ 5 hoặc 8 mắt cảm biến (Ví dụ: Chân đọc qua cổng GPIO Port C hoặc quét ADC/DMA tùy phần cứng thực tế).





---

## 3. Kiến trúc phần mềm & Cấu hình hệ thống

### 3.1. Phía Trạm Mặt Đất Python (Ground Station)

* **Cấu hình mạng (`config.py`):**
* `ESP32_IP = "192.168.1.121"` (Cần thay đổi tùy theo IP thực tế in trên Serial Monitor của ESP32).


* `CAR_PORT = 8080` (Cổng TCP cầu nối lệnh).


* `DEFAULT_STREAM_URL = "http://<ESP32_IP>:81/stream"` (Cổng MJPEG Video).




* **Tối ưu hóa Video (`video_stream.py`):**
* Sử dụng luồng đọc byte thô qua `urllib`, tự tách khung hình JPEG bằng marker `\xff\xd8` và giải mã bằng `cv2.imdecode` để loại bỏ hoàn toàn lỗi demuxer của FFmpeg trên Windows.
* Lưu trữ duy nhất **1 frame mới nhất** trong bộ nhớ; các frame cũ quá hạn sẽ bị drop ngay lập tức để tránh độ trễ dồn tích theo thời gian.


* **Cơ chế An toàn Lái tay (Dead-man's switch):**
* Giao diện liên tục gửi gói lệnh lặp lại mỗi `120ms` (`MANUAL_REPEAT_MS`) khi người dùng đè phím. Nếu mất kết nối hoặc thả phím, lệnh `STOP` hoặc `M,S,0` được kích hoạt tự động.



### 3.2. Phía Vi điều khiển STM32 (Firmware chuẩn Modular)

Mã nguồn STM32 được tách module rõ ràng để dễ bảo trì và nâng cấp:

* **`hardware.c` / `hardware.h`:** Quản lý cấu hình thanh ghi phần cứng thấp, PWM, và khởi tạo các cổng UART.
* **`mode1.c` / `mode1.h`:**
* Xử lý giải mã lệnh `M,<dir>,<speed>` nhận từ TCP/UART.
* Tích hợp cơ chế **Watchdog (400ms / `MANUAL_TIMEOUT = 40`)**: Nếu trong 0.4 giây không nhận được gói tin làm mới từ máy tính, xe tự động ngắt động cơ để đảm bảo an toàn.
* Xử lý vùng chết cơ khí động cơ (`MANUAL_MIN_PWM = 300`).


* **`mode2.c` / `mode2.h`:**
* Thực thi vòng lặp ngắt định kỳ 10ms (`TIM3_IRQHandler`).
* Chạy thuật toán PID bám vạch (`Kp = 42.0`, `Kd = 120.0`) kết hợp cơ chế xử lý góc cua gắt và khóa an toàn khi xe bị nhấc bổng khỏi mặt đường.



---

## 4. Giao thức truyền thông hai chiều (UART / TCP)

* **Từ Máy tính xuống Xe (TCP qua Cổng 8080 $\rightarrow$ UART1):**
* `M,F,60\n` : Lệnh lái tay đi Tiến (`F`) với tốc độ 60%.
* `M,S,0\n`  : Lệnh phanh / Dừng tạm thời.
* `START\n`   : Chuyển sang Mode 2 (Tự động dò line).
* `STOP\n`    : Dừng khẩn cấp toàn hệ thống, đưa xe về trạng thái `MODE_IDLE`.
* `PING\n`    : Kiểm tra trạng thái phản hồi kết nối.


* **Từ Xe lên Máy tính (Telemetry trả về qua UART1 $\rightarrow$ TCP):**
* `ACK:MANUAL\n` / `ACK:START\n` / `ACK:STOP\n` : Phản hồi xác nhận trạng thái lệnh.
* `LOG,<Hex_Sensor>,<Error>,<PWM_L>,<PWM_R>\n` : Gói tin trạng thái thời gian thực gửi liên tục (trạng thái 5 mắt hồng ngoại dạng Hex, độ lệch chuẩn hóa, và thông số PWM thực tế của hai động cơ).
