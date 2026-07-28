"""
communication.py
-------------------
Nơi gom TẤT CẢ code giao tiếp với xe thật.

Đường đi của một lệnh:

    mode1_manual.py  ->  CarLink.drive("FORWARD", 60)
                     ->  gửi chuỗi "M,F,60\\n" qua TCP
                     ->  ESP32-S3 (car_bridge.cpp) nhận, đẩy nguyên si ra UART1
                     ->  STM32 (main.c) đọc trong hàm USART1_IRQHandler
                     ->  Apply_Manual_Command('F', 60) -> quay bánh

Chiều ngược lại, STM32 bắn telemetry dạng "LOG,<cảm biến hex>,<error*100>,
<pwm trái>,<pwm phải>" và các thông báo "ACK:..." theo đúng đường đó về đây.

VỀ ĐA LUỒNG (quan trọng):
Việc đọc socket chạy ở luồng nền, nhưng Tkinter KHÔNG an toàn khi bị gọi
từ luồng khác. Nên luồng nền chỉ bỏ dữ liệu vào một hàng đợi (queue), còn
giao diện tự lấy ra bằng poll_events() trong vòng lặp after() của mình.
Nhờ vậy không cần lo khoá/đồng bộ gì cả.
"""

import queue
import socket
import threading
import time

import config

# Bảng dịch tên hướng (dễ đọc trong code giao diện) sang ký tự mà STM32 hiểu
DIR_CODE = {
    "FORWARD": "F",
    "BACKWARD": "B",
    "LEFT": "L",
    "RIGHT": "R",
    "STOP": "S",
}


class CarLink:
    """Một đường dây TCP tới ESP32-S3, dùng CHUNG cho cả Mode 1 và Mode 2."""

    def __init__(self):
        self._sock = None
        self._thread = None
        self._send_lock = threading.Lock()
        self.connected = False
        self.events = queue.Queue()

        # Bộ đếm để giao diện đối chiếu: gửi đi bao nhiêu, nhận về bao nhiêu.
        # Gửi nhiều mà nhận 0 = đường về đang đứt (dây STM32->ESP32 hoặc
        # firmware STM32 chưa đúng). Đây là dấu hiệu dễ thấy nhất.
        self.sent_count = 0
        self.recv_count = 0

    # ==================================================================
    # KẾT NỐI
    # ==================================================================
    def connect(self, ip=None, port=None):
        """Mở kết nối. Trả về True nếu thành công."""
        if self.connected:
            return True

        ip = ip or config.CAR_IP
        port = port or config.CAR_PORT

        try:
            sock = socket.create_connection((ip, port), timeout=config.CONNECT_TIMEOUT)
            sock.settimeout(0.2)          # đọc kiểu không chờ lâu, để còn thoát vòng lặp
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError as e:
            self._emit("error", f"Không nối được tới {ip}:{port} - {e}")
            self._emit("error", self._diagnose(e))
            # PHẢI phát cả sự kiện này, nếu không nhãn trạng thái trên giao diện
            # sẽ kẹt mãi ở "đang kết nối..." dù đã thất bại từ lâu.
            self._emit("state", "disconnected")
            return False

        self._sock = sock
        self.connected = True
        self.sent_count = 0
        self.recv_count = 0
        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()

        self._emit("info", f"Đã kết nối xe tại {ip}:{port}")
        self._emit("state", "connected")
        return True

    def connect_async(self, ip=None, port=None):
        """
        Kết nối ở luồng nền. Dùng hàm này cho nút bấm trên giao diện.

        connect() thường phải chờ tới CONNECT_TIMEOUT giây khi IP sai hoặc
        ESP32 chưa bật - trong lúc đó cửa sổ Tkinter đứng hình và Windows
        sẽ dán nhãn "Not Responding", rất dễ tưởng nhầm là chương trình treo.
        Kết quả vẫn báo về qua hàng đợi sự kiện như bình thường.
        """
        threading.Thread(target=self.connect, args=(ip, port), daemon=True).start()

    @staticmethod
    def _diagnose(err):
        """Dịch lỗi socket khô khan sang gợi ý cụ thể nên kiểm tra cái gì."""
        text = str(err).lower()
        if "refused" in text or getattr(err, "errno", None) == 111:
            return ("→ Máy tính TỚI ĐƯỢC ESP32 nhưng cổng 8080 đang đóng. "
                    "Nhiều khả năng ESP32 chưa được nạp code mới có car_bridge.")
        if "timed out" in text or "timeout" in text or "unreachable" in text:
            return ("→ Không thấy ESP32 ở địa chỉ này. Kiểm tra IP in ở Serial Monitor, "
                    "và xem máy tính có đang chung mạng WiFi với xe không.")
        return "→ Chạy chan_doan.py để biết chính xác tầng nào đang hỏng."

    def close(self, send_stop=True):
        """Đóng kết nối. Mặc định phanh xe trước khi ngắt cho an toàn."""
        if not self.connected:
            return
        if send_stop:
            self.send_raw("STOP")
            time.sleep(0.05)   # nhường chút thời gian để gói tin kịp bay đi

        self.connected = False
        try:
            self._sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self._sock.close()
        except OSError:
            pass
        self._sock = None
        self._emit("info", "Đã ngắt kết nối xe.")
        self._emit("state", "disconnected")

    # ==================================================================
    # GỬI LỆNH
    # ==================================================================
    def send_raw(self, text):
        """Gửi một dòng lệnh thô. Tự thêm '\\n' vì STM32 chốt lệnh ở ký tự này."""
        if not self.connected or self._sock is None:
            return False
        try:
            with self._send_lock:
                self._sock.sendall((text + "\n").encode("ascii", errors="ignore"))
            self.sent_count += 1
            return True
        except OSError as e:
            self._emit("error", f"Mất kết nối khi gửi lệnh: {e}")
            self._drop()
            return False

    def enter_manual(self):
        """Chuyển xe sang chế độ lái tay (bánh chưa quay, chờ lệnh hướng)."""
        return self.send_raw("MANUAL")

    def drive(self, direction, speed):
        """
        Lệnh lái tay.
        direction : "FORWARD" | "BACKWARD" | "LEFT" | "RIGHT" | "STOP"
        speed     : 0-100 (%)
        """
        code = DIR_CODE.get(direction, "S")
        return self.send_raw(f"M,{code},{int(speed)}")

    def brake(self):
        """Phanh nhưng vẫn giữ ở chế độ lái tay."""
        return self.send_raw("M,S,0")

    def start_auto(self):
        """Bật chế độ tự động dò line (Mode 2)."""
        return self.send_raw("START")

    def stop_all(self):
        """Dừng hẳn, xe về trạng thái nằm im chờ lệnh."""
        return self.send_raw("STOP")

    def ping(self):
        return self.send_raw("PING")

    # ==================================================================
    # NHẬN DỮ LIỆU (chạy ở luồng nền)
    # ==================================================================
    def _rx_loop(self):
        buf = ""
        while self.connected:
            try:
                data = self._sock.recv(1024)
            except socket.timeout:
                continue                      # bình thường: chỉ là chưa có gì để đọc
            except OSError as e:
                if self.connected:
                    self._emit("error", f"Lỗi đọc dữ liệu: {e}")
                    self._drop()
                return

            if not data:                      # phía ESP32 đóng kết nối
                if self.connected:
                    self._emit("error", "Xe đã đóng kết nối.")
                    self._drop()
                return

            buf += data.decode("utf-8", errors="replace")
            while "\n" in buf:
                line, buf = buf.split("\n", 1)
                self._handle_line(line.strip())

            if len(buf) > 4096:               # dữ liệu rác không có xuống dòng
                buf = ""

    def _handle_line(self, line):
        if not line:
            return

        # Dòng "[ESP32-S3] ..." là do CHÍNH ESP32 tự chào, không phải STM32.
        # Đếm nó vào đây thì bộ đếm sẽ chuyển xanh ngay cả khi STM32 hoàn toàn
        # câm lặng - một chỉ báo sai còn tai hại hơn là không có chỉ báo nào.
        if not line.startswith("[ESP32-S3]"):
            self.recv_count += 1

        if line.startswith("LOG,"):
            parts = line.split(",")
            if len(parts) < 5:
                return
            try:
                self._emit("telemetry", {
                    "sensor": int(parts[1], 16),      # 5 bit ứng với 5 mắt IR
                    "error": int(parts[2]) / 100.0,   # STM32 nhân 100, ở đây chia lại
                    "pwm_l": int(parts[3]),
                    "pwm_r": int(parts[4]),
                    "t": time.time(),
                })
            except ValueError:
                pass                                   # gói tin lỗi -> bỏ qua
        else:
            # "ACK:START", "ACK:MANUAL", "[STM32] ...", "ERR:..."
            self._emit("info", line)

    def _drop(self):
        """Kết nối đứt đột ngột (khác với người dùng chủ động ngắt)."""
        self.connected = False
        try:
            if self._sock:
                self._sock.close()
        except OSError:
            pass
        self._sock = None
        self._emit("state", "disconnected")

    # ==================================================================
    # HÀNG ĐỢI SỰ KIỆN CHO GIAO DIỆN
    # ==================================================================
    def _emit(self, kind, payload):
        self.events.put((kind, payload))

    def poll_events(self):
        """
        Giao diện gọi hàm này trong vòng lặp after() của nó.
        Trả về danh sách các sự kiện đang chờ, dạng (loại, nội dung):
            ("info", "ACK:START")           -> in ra ô log
            ("error", "Mất kết nối ...")    -> in ra ô log, tô đỏ
            ("telemetry", {...})            -> cập nhật bảng số liệu
            ("state", "connected" | "disconnected")
        """
        items = []
        while True:
            try:
                items.append(self.events.get_nowait())
            except queue.Empty:
                break
        return items


# =====================================================================
# ĐƯỜNG DÂY DÙNG CHUNG
# ---------------------------------------------------------------------
# Cả Mode 1 và Mode 2 xài chung đúng 1 kết nối này. Kết nối ở mode nào
# thì mode kia cũng dùng được luôn, không phải nối lại 2 lần.
# =====================================================================
link = CarLink()


# ---------------------------------------------------------------------
# Các hàm bọc ngoài, giữ nguyên tên cũ để code cũ gọi vẫn chạy
# ---------------------------------------------------------------------
def send_drive_command(direction, speed, log_func=None):
    ok = link.drive(direction, speed)
    if log_func and not ok:
        log_func(f"[{time.strftime('%H:%M:%S')}] Chưa kết nối xe - lệnh {direction} bị bỏ.")
    return ok


def start_auto_patrol(log_func=None):
    ok = link.start_auto()
    if log_func:
        log_func("[LỆNH] Bắt đầu chế độ tự động" if ok else "[LỖI] Chưa kết nối xe.")
    return ok


def stop_auto_patrol(log_func=None):
    ok = link.stop_all()
    if log_func:
        log_func("[LỆNH] Dừng chế độ tự động" if ok else "[LỖI] Chưa kết nối xe.")
    return ok


def read_sensor_data(checkpoint_id, log_func=None):
    """
    Đọc nhiệt độ/độ ẩm tại 1 trạm đo (Mode 2).
    CHƯA làm được: mạch hiện chưa gắn cảm biến DHT nào cả.

    Khi gắn rồi thì cách làm gọn nhất là để STM32 bắn thêm một dòng
    dạng "ENV,<id trạm>,<nhiệt độ x10>,<độ ẩm x10>" theo đúng đường
    telemetry sẵn có, rồi bắt nó trong CarLink._handle_line() - không
    cần mở thêm kết nối nào khác.
    """
    if log_func:
        log_func(f"[CẢM BIẾN] Chưa gắn cảm biến - trạm {checkpoint_id} chưa đo được.")
    return None