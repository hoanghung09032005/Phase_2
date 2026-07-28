"""
mode1_manual.py
-----------------
Giao diện MODE 1: Lái xe bằng tay + xem camera hành trình.

Bố cục:
  - Trái  : kết nối, D-pad, thanh tốc độ, bảng số liệu xe gửi về
  - Phải  : khung camera (stream MJPEG từ ESP32-S3) + ô log

CÁCH LÁI:
  Nút và phím đều theo kiểu GIỮ ĐỂ CHẠY - NHẢ LÀ PHANH. Trong lúc giữ,
  giao diện gửi lại lệnh mỗi config.MANUAL_REPEAT_MS (120ms) để nuôi
  "đồng hồ an toàn" MANUAL_TIMEOUT bên STM32 (400ms). Mất WiFi hoặc treo
  giao diện thì xe tự phanh sau 0.4 giây.

ĐỌC LOG CHO ĐÚNG:
  "[ĐÃ GỬI] ..."  = giao diện đã bắn lệnh đi. KHÔNG có nghĩa là xe nhận được.
  "ACK:..."       = xe trả lời. ĐÂY mới là bằng chứng xe nghe thấy.
  Bảng XE GỬI VỀ nhấp nháy = đường truyền hai chiều đang thông.
"""

import time

import cv2
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageDraw, ImageTk

import config
import communication
from video_stream import MJPEGReader

# Phím bàn phím -> hướng lái
KEY_MAP = {
    "Up": "FORWARD",    "w": "FORWARD",    "W": "FORWARD",
    "Down": "BACKWARD", "s": "BACKWARD",   "S": "BACKWARD",
    "Left": "LEFT",     "a": "LEFT",       "A": "LEFT",
    "Right": "RIGHT",   "d": "RIGHT",      "D": "RIGHT",
}


class ManualControlFrame(tk.Frame):
    def __init__(self, parent):
        super().__init__(parent, bg=config.COLORS["bg"])

        self.is_active = False        # Mode này có đang được hiển thị không
        self.cam_connected = False
        self.mjpeg = None
        self._video_after_id = None
        self._link_after_id = None

        self.current_speed = tk.IntVar(value=60)

        self._typing = False          # Con trỏ có đang nằm trong ô nhập không
        self._kb_hint_shown = False
        self._held_dir = None         # Hướng đang được giữ (None = đang phanh)
        self._repeat_id = None        # Hẹn giờ gửi lại lệnh
        self._release_timers = {}     # keysym -> id hẹn giờ, xử lý tự lặp bàn phím
        self._dir_buttons = {}
        self._no_reply_warned = False

        self._build_layout()
        self._show_placeholder("Chưa có tín hiệu video")

        self.bind_all("<KeyPress>", self._on_key_press)
        self.bind_all("<KeyRelease>", self._on_key_release)

    # ==================================================================
    # DỰNG GIAO DIỆN
    # ==================================================================
    def _build_layout(self):
        left = tk.Frame(self, bg=config.COLORS["bg"], width=340)
        left.pack(side="left", fill="y", padx=10, pady=10)
        left.pack_propagate(False)

        right = tk.Frame(self, bg=config.COLORS["bg"])
        right.pack(side="left", fill="both", expand=True, padx=10, pady=10)

        self._build_connection_panel(left)
        self._build_dpad(left)
        self._build_speed(left)
        self._build_telemetry(left)
        self._build_video_panel(right)

    # ------------------------------------------------------------------
    def _watch_entry(self, entry):
        """
        Theo dõi RIÊNG hai ô nhập liệu để biết khi nào người dùng đang gõ chữ.

        Bản trước dùng bind_all("<Button-1>") bắt mọi cú click trong cả ứng
        dụng rồi cướp focus - quá tay, và chen vào cả những nút không liên
        quan như nút "Kết nối xe". Ở đây chỉ gắn vào đúng 2 ô Entry nên
        không widget nào khác bị ảnh hưởng.
        """
        entry.bind("<FocusIn>", lambda e: self._set_typing(True))
        entry.bind("<FocusOut>", lambda e: self._set_typing(False))
        # Gõ xong bấm Enter hoặc Esc là thoát ra, lái được ngay
        entry.bind("<Return>", lambda e: self._leave_entry())
        entry.bind("<Escape>", lambda e: self._leave_entry())

    def _set_typing(self, value):
        self._typing = value
        if not value:
            self._kb_hint_shown = False
        self._refresh_kb_status()

    def _leave_entry(self):
        self.focus_set()
        self._set_typing(False)

    def _refresh_kb_status(self):
        if not hasattr(self, "kb_status"):
            return
        if self._typing:
            self.kb_status.config(text="Bàn phím: TẮT (đang gõ trong ô nhập)",
                                  fg=config.COLORS["warn"])
        else:
            self.kb_status.config(text="Bàn phím: BẬT", fg=config.COLORS["ok"])

    # ------------------------------------------------------------------
    def _build_connection_panel(self, parent):
        tk.Label(parent, text="MODE 1 - LÁI BẰNG TAY", bg=config.COLORS["bg"],
                 fg=config.COLORS["accent"], font=("Segoe UI", 12, "bold")).pack(anchor="w")

        box = tk.Frame(parent, bg=config.COLORS["bg"])
        box.pack(fill="x", pady=(8, 6))

        # --- Kết nối điều khiển (TCP 8080 tới ESP32-S3) ---
        tk.Label(box, text="IP của ESP32-S3:", bg=config.COLORS["bg"],
                 fg=config.COLORS["text"]).grid(row=0, column=0, sticky="w")
        self.ip_entry = ttk.Entry(box, width=16)
        self.ip_entry.insert(0, config.CAR_IP)
        self.ip_entry.grid(row=0, column=1, sticky="ew", padx=(6, 0))

        self.car_btn = ttk.Button(box, text="Kết nối xe", command=self.toggle_car)
        self.car_btn.grid(row=1, column=0, columnspan=2, sticky="ew", pady=(4, 0))

        self.car_status = tk.Label(box, text="● Xe: chưa kết nối", bg=config.COLORS["bg"],
                                   fg=config.COLORS["error"], anchor="w")
        self.car_status.grid(row=2, column=0, columnspan=2, sticky="w", pady=(2, 0))

        # Bộ đếm chẩn đoán nhanh nhất: số gửi tăng đều mà số nhận đứng yên ở 0
        # nghĩa là lệnh bay đi nhưng xe không hề đáp lời. Đặt ngay đây để luôn
        # nhìn thấy - lần trước để tận dưới đáy nên bị màn hình cắt mất.
        self.link_stats = tk.Label(box, text="Đã gửi: -   |   STM32 đáp: -",
                                   bg=config.COLORS["bg"], fg="#999999",
                                   font=("Consolas", 9), anchor="w")
        self.link_stats.grid(row=3, column=0, columnspan=2, sticky="w", pady=(0, 8))

        # --- Kết nối camera (MJPEG port 81) ---
        tk.Label(box, text="URL stream camera:", bg=config.COLORS["bg"],
                 fg=config.COLORS["text"]).grid(row=4, column=0, columnspan=2, sticky="w")
        self.url_entry = ttk.Entry(box)
        self.url_entry.insert(0, config.DEFAULT_STREAM_URL)
        self.url_entry.grid(row=5, column=0, columnspan=2, sticky="ew", pady=2)

        self.cam_btn = ttk.Button(box, text="Bật camera", command=self.toggle_camera)
        self.cam_btn.grid(row=6, column=0, columnspan=2, sticky="ew", pady=(2, 0))

        self.cam_status = tk.Label(box, text="● Camera: tắt", bg=config.COLORS["bg"],
                                   fg=config.COLORS["error"], anchor="w")
        self.cam_status.grid(row=7, column=0, columnspan=2, sticky="w", pady=(2, 0))

        box.columnconfigure(1, weight=1)

        self._watch_entry(self.ip_entry)
        self._watch_entry(self.url_entry)

        ttk.Separator(parent, orient="horizontal").pack(fill="x", pady=8)

    # ------------------------------------------------------------------
    def _build_dpad(self, parent):
        pad = tk.Frame(parent, bg=config.COLORS["bg"])
        pad.pack()

        # Dùng tk.Button (không phải ttk) để tự đổi màu được khi đang giữ.
        # KHÔNG gán command= vì lái tay cần phân biệt lúc nhấn và lúc nhả.
        def make(text, direction, r, c):
            btn = tk.Button(pad, text=text, width=4, height=2,
                            bg=config.COLORS["btn_bg"], fg=config.COLORS["text"],
                            activebackground=config.COLORS["btn_active"],
                            relief="flat", font=("Segoe UI", 12), bd=0,
                            highlightthickness=0)
            btn.grid(row=r, column=c, padx=3, pady=3)
            btn.bind("<ButtonPress-1>", lambda e, d=direction: self._press_dir(d))
            btn.bind("<ButtonRelease-1>", lambda e: self._stop_drive())
            # Kéo chuột ra khỏi nút trong lúc đang giữ nút đó cũng tính là nhả
            btn.bind("<Leave>", lambda e, d=direction: self._leave_button(d))
            self._dir_buttons[direction] = btn
            return btn

        make("▲", "FORWARD", 0, 1)
        make("◀", "LEFT", 1, 0)
        make("▶", "RIGHT", 1, 2)
        make("▼", "BACKWARD", 2, 1)

        stop_btn = tk.Button(pad, text="■", width=4, height=2,
                             bg="#5a2222", fg="#ffcccc", activebackground=config.COLORS["error"],
                             relief="flat", font=("Segoe UI", 12), bd=0,
                             highlightthickness=0, command=self._emergency_stop)
        stop_btn.grid(row=1, column=1, padx=3, pady=3)

        tk.Label(parent, text="GIỮ để chạy - NHẢ là phanh\n(phím mũi tên / WASD, Space = dừng hẳn)",
                 bg=config.COLORS["bg"], fg="#999999", font=("Segoe UI", 8),
                 justify="center").pack(pady=(4, 2))

        self.kb_status = tk.Label(parent, text="Bàn phím: BẬT", bg=config.COLORS["bg"],
                                  fg=config.COLORS["ok"], font=("Segoe UI", 8, "bold"))
        self.kb_status.pack(pady=(0, 8))

    # ------------------------------------------------------------------
    def _build_speed(self, parent):
        frame = tk.Frame(parent, bg=config.COLORS["bg"])
        frame.pack(fill="x", pady=(0, 6))

        tk.Label(frame, text="Tốc độ (%)", bg=config.COLORS["bg"],
                 fg=config.COLORS["text"]).pack(anchor="w")
        tk.Scale(frame, from_=0, to=100, orient="horizontal", variable=self.current_speed,
                 bg=config.COLORS["bg"], fg=config.COLORS["text"],
                 troughcolor=config.COLORS["panel_bg"], highlightthickness=0,
                 activebackground=config.COLORS["accent"], bd=0).pack(fill="x")

        tk.Label(frame, text="Dưới ~30% motor có thể không đủ lực quay\n"
                            "(STM32 tự nâng lên mức tối thiểu MANUAL_MIN_PWM)",
                 bg=config.COLORS["bg"], fg="#999999", font=("Segoe UI", 8),
                 justify="left").pack(anchor="w")

        ttk.Separator(parent, orient="horizontal").pack(fill="x", pady=8)

    # ------------------------------------------------------------------
    def _build_telemetry(self, parent):
        tk.Label(parent, text="XE GỬI VỀ", bg=config.COLORS["bg"],
                 fg=config.COLORS["accent"], font=("Segoe UI", 10, "bold")).pack(anchor="w")

        # 5 ô vuông tương ứng 5 mắt cảm biến hồng ngoại (bit0 -> bit4).
        # Ô sáng = mắt đó đang nằm trên vạch đen.
        sensor_row = tk.Frame(parent, bg=config.COLORS["bg"])
        sensor_row.pack(anchor="w", pady=4)
        self.sensor_cells = []
        for i in range(5):
            cell = tk.Label(sensor_row, text=" ", width=3, height=1,
                            bg=config.COLORS["panel_bg"], relief="flat")
            cell.pack(side="left", padx=2)
            self.sensor_cells.append(cell)

        self.telemetry_label = tk.Label(
            parent, text="error = --    PWM  L: ----   R: ----",
            bg=config.COLORS["bg"], fg=config.COLORS["text"], font=("Consolas", 10),
            anchor="w", justify="left")
        self.telemetry_label.pack(anchor="w", pady=(2, 0))

    # ------------------------------------------------------------------
    def _build_video_panel(self, parent):
        tk.Label(parent, text="CAMERA HÀNH TRÌNH", bg=config.COLORS["bg"],
                 fg=config.COLORS["accent"], font=("Segoe UI", 12, "bold")).pack(anchor="w")

        self.video_label = tk.Label(parent, bg="black")
        self.video_label.pack(pady=(6, 8))

        tk.Label(parent, text="Log:", bg=config.COLORS["bg"],
                 fg=config.COLORS["text"]).pack(anchor="w")
        log_frame = tk.Frame(parent, bg=config.COLORS["bg"])
        log_frame.pack(fill="both", expand=True)
        self.log_box = tk.Listbox(log_frame, height=8, bg=config.COLORS["panel_bg"],
                                  fg=config.COLORS["text"], font=("Consolas", 9),
                                  highlightthickness=0, bd=0)
        scrollbar = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_box.yview)
        self.log_box.configure(yscrollcommand=scrollbar.set)
        self.log_box.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")

    # ==================================================================
    # VÀO / RỜI MODE (main.py gọi)
    # ==================================================================
    def on_enter(self):
        self.is_active = True
        if communication.link.connected:
            communication.link.enter_manual()
        self._refresh_car_status()
        self._start_link_polling()

    def on_leave(self):
        self.is_active = False
        self._stop_drive()                 # rời mode mà tay còn giữ nút -> phanh
        if communication.link.connected:
            communication.link.brake()
        if self._link_after_id is not None:
            self.after_cancel(self._link_after_id)
            self._link_after_id = None
        if self.cam_connected:
            self._stop_camera()

    # ==================================================================
    # LÁI XE
    # ==================================================================
    def _press_dir(self, direction):
        """Bấm chuột vào nút D-pad. Rời khỏi ô nhập luôn cho tiện."""
        if self._typing:
            self._leave_entry()
        self._start_drive(direction)

    def _start_drive(self, direction):
        """Bắt đầu giữ một hướng. Gọi lại nhiều lần cùng hướng thì bỏ qua."""
        if self._held_dir == direction:
            return
        if self._held_dir is not None:
            self._clear_highlight(self._held_dir)

        self._held_dir = direction
        self._highlight(direction)
        self._send_held(first=True)

    def _send_held(self, first=False):
        """Gửi (và gửi lại đều đặn) lệnh của hướng đang giữ.
        Chỉ ghi log ở lần gửi ĐẦU, không log 8 lần/giây suốt lúc giữ nút."""
        if self._held_dir is None:
            return
        if not communication.link.connected:
            self._log("[LỖI] Chưa kết nối xe - bấm 'Kết nối xe' trước.")
            self._stop_drive()
            return

        speed = self.current_speed.get()
        communication.link.drive(self._held_dir, speed)
        if first:
            code = communication.DIR_CODE.get(self._held_dir, "S")
            name = {"FORWARD": "TIẾN", "BACKWARD": "LÙI",
                    "LEFT": "XOAY TRÁI", "RIGHT": "XOAY PHẢI"}.get(self._held_dir, "?")
            # "ĐÃ GỬI" chứ không phải "xe đã nhận" - hai chuyện khác hẳn nhau.
            # Muốn biết xe có nghe thấy không thì nhìn dòng ACK / bảng XE GỬI VỀ.
            self._log(f"{self._now()} ▶ GIỮ {name:<10} → gửi \"M,{code},{speed}\"")

        self._repeat_id = self.after(config.MANUAL_REPEAT_MS, self._send_held)

    def _stop_drive(self):
        """Nhả tay -> phanh."""
        if self._repeat_id is not None:
            self.after_cancel(self._repeat_id)
            self._repeat_id = None
        if self._held_dir is None:
            return

        self._clear_highlight(self._held_dir)
        self._held_dir = None
        communication.link.brake()
        self._log(f"{self._now()} ■ NHẢ TAY              → gửi \"M,S,0\" (phanh)")

    def _leave_button(self, direction):
        """Chuột trượt ra khỏi nút. Chỉ phanh nếu đúng là nút đang được giữ,
        để không cắt ngang lệnh đang lái bằng bàn phím."""
        if self._held_dir == direction:
            self._stop_drive()

    def _emergency_stop(self):
        """Nút ■ và phím Space: dừng hẳn, thoát khỏi mọi chế độ đang chạy."""
        self._stop_drive()
        communication.link.stop_all()
        self._log(f"{self._now()} ■ DỪNG HẲN             → gửi \"STOP\"")

    def _highlight(self, direction):
        btn = self._dir_buttons.get(direction)
        if btn:
            btn.config(bg=config.COLORS["btn_active"], fg="#000000")

    def _clear_highlight(self, direction):
        btn = self._dir_buttons.get(direction)
        if btn:
            btn.config(bg=config.COLORS["btn_bg"], fg=config.COLORS["text"])

    # ------------------------------------------------------------------
    # BÀN PHÍM
    # ------------------------------------------------------------------
    def _keyboard_blocked(self):
        """Đang gõ trong ô nhập IP/URL thì đừng biến chữ 'a' thành lệnh rẽ trái."""
        if not self.is_active:
            return True
        if self._typing:
            if not self._kb_hint_shown:
                self._kb_hint_shown = True
                self._log("[CHÚ Ý] Con trỏ đang trong ô nhập nên phím lái bị bỏ qua.")
                self._log("        Bấm Enter hoặc Esc trong ô đó để thoát ra.")
            return True
        return False

    def _on_key_press(self, event):
        if self._keyboard_blocked():
            return
        if event.keysym == "space":
            self._emergency_stop()
            return

        direction = KEY_MAP.get(event.keysym)
        if direction is None:
            return

        # Hệ điều hành tự lặp phím khi giữ: hủy lệnh phanh đang chờ
        pending = self._release_timers.pop(event.keysym, None)
        if pending is not None:
            self.after_cancel(pending)

        self._start_drive(direction)

    def _on_key_release(self, event):
        if event.keysym not in KEY_MAP:
            return
        pending = self._release_timers.pop(event.keysym, None)
        if pending is not None:
            self.after_cancel(pending)

        # Chưa phanh vội. Đợi một nhịp ngắn: nếu có KeyPress của đúng phím
        # này bay tới thì biết là do bàn phím tự lặp, không phải nhả tay.
        self._release_timers[event.keysym] = self.after(
            config.KEY_RELEASE_GRACE_MS, lambda k=event.keysym: self._key_released(k))

    def _key_released(self, keysym):
        self._release_timers.pop(keysym, None)
        if KEY_MAP.get(keysym) == self._held_dir:
            self._stop_drive()

    # ==================================================================
    # KẾT NỐI XE (TCP 8080)
    # ==================================================================
    def toggle_car(self):
        if communication.link.connected:
            self._stop_drive()
            communication.link.close()
            return

        ip = self.ip_entry.get().strip() or config.CAR_IP
        self.car_status.config(text="● Xe: đang kết nối...", fg=config.COLORS["warn"])

        # Kết nối ở luồng nền để cửa sổ không bị đứng hình khi IP sai.
        # Kết quả về qua hàng đợi sự kiện, _on_link_state() xử lý tiếp.
        communication.link.connect_async(ip, config.CAR_PORT)

    def _on_link_state(self, state):
        self._refresh_car_status()
        if state == "connected":
            self._no_reply_warned = False
            self._log(f"{self._now()} ✓ Đã nối. Đang chờ xe trả lời ACK...")
            communication.link.enter_manual()   # báo STM32 chuyển sang lái tay
        else:
            self._stop_drive()

    def _refresh_car_status(self):
        if communication.link.connected:
            self.car_btn.config(text="Ngắt kết nối xe")
            self.car_status.config(text="● Xe: đã kết nối", fg=config.COLORS["ok"])
        else:
            self.car_btn.config(text="Kết nối xe")
            self.car_status.config(text="● Xe: chưa kết nối", fg=config.COLORS["error"])

    def _start_link_polling(self):
        """
        Lấy dữ liệu xe gửi về từ hàng đợi của CarLink (an toàn với Tkinter).

        Thân hàm nằm trong try/except và LUÔN tự hẹn giờ lại ở finally.
        Lý do: nếu một lỗi vặt ở phần vẽ giao diện làm vòng lặp này chết thì
        MỌI sự kiện kết nối sau đó không còn ai đọc - nút bấm đứng nguyên ở
        "đang kết nối..." và trông y hệt lỗi mạng, rất khó truy ra.
        """
        if not self.is_active:
            return
        try:
            for kind, payload in communication.link.poll_events():
                if kind == "telemetry":
                    self._update_telemetry(payload)
                elif kind == "state":
                    self._on_link_state(payload)
                else:
                    self._log(payload if kind == "info" else f"[LỖI] {payload}")
            self._refresh_link_stats()
        except Exception as e:
            self._log(f"[LỖI GIAO DIỆN] {e}")
        finally:
            if self.is_active:
                self._link_after_id = self.after(config.TELEMETRY_POLL_MS,
                                                 self._start_link_polling)

    def _now(self):
        return time.strftime("%H:%M:%S")

    def _refresh_link_stats(self):
        """Vẽ lại bộ đếm và cảnh báo nếu gửi mãi mà không ai trả lời."""
        link = communication.link
        sent, recv = link.sent_count, link.recv_count

        if not link.connected:
            self.link_stats.config(text="Đã gửi: -   |   STM32 đáp: -", fg="#999999")
            return

        color = config.COLORS["ok"] if recv > 0 else config.COLORS["error"]
        self.link_stats.config(text=f"Đã gửi: {sent}   |   STM32 đáp: {recv}", fg=color)

        # Đã bắn đi kha khá lệnh mà tuyệt nhiên không có tiếng vọng nào ->
        # nói thẳng ra thay vì để người dùng ngồi đoán.
        if sent >= 15 and recv == 0 and not self._no_reply_warned:
            self._no_reply_warned = True
            self._log("")
            self._log("!! ĐÃ GỬI 15+ LỆNH MÀ XE CHƯA TRẢ LỜI CÂU NÀO.")
            self._log("   Lệnh ra tới ESP32 bình thường, nhưng STM32 im lặng.")
            self._log("   Nhiều khả năng: dây PA2 -> GPIO21 chưa nối, thiếu GND")
            self._log("   chung, hoặc STM32 chưa nạp main.c + hardware.c mới.")
            self._log("   Chạy test_uart.py để biết chính xác.")

    def _update_telemetry(self, data):
        sensor = data["sensor"]
        for i, cell in enumerate(self.sensor_cells):
            on_line = (sensor >> i) & 1
            cell.config(bg=config.COLORS["accent"] if on_line else config.COLORS["panel_bg"])

        self.telemetry_label.config(
            text=f"error = {data['error']:+5.2f}    PWM  L:{data['pwm_l']:5d}   R:{data['pwm_r']:5d}")

    # ==================================================================
    # CAMERA
    # ==================================================================
    def toggle_camera(self):
        if self.cam_connected:
            self._stop_camera()
            return

        url = self.url_entry.get().strip()
        if not url:
            self._log("[LỖI] Vui lòng nhập URL stream.")
            return

        self.mjpeg = MJPEGReader(url, on_error=self._on_stream_error)
        self.mjpeg.start()
        self.cam_connected = True
        self.cam_btn.config(text="Tắt camera")
        self.cam_status.config(text="● Camera: đang kết nối...", fg=config.COLORS["warn"])
        self._log(f"[INFO] Đang mở stream {url}")
        self._start_video_polling()

    def _stop_camera(self):
        if self._video_after_id is not None:
            self.after_cancel(self._video_after_id)
            self._video_after_id = None
        if self.mjpeg:
            self.mjpeg.stop()
            self.mjpeg = None
        self.cam_connected = False
        self.cam_btn.config(text="Bật camera")
        self.cam_status.config(text="● Camera: tắt", fg=config.COLORS["error"])
        self._show_placeholder("Camera đã tắt")

    def _start_video_polling(self):
        """Lấy FRAME MỚI NHẤT theo nhịp cố định (config.UI_FPS); frame cũ bị
        bỏ thẳng nên hình không bị trễ dồn theo thời gian."""
        if not self.cam_connected or self.mjpeg is None:
            return

        frame = self.mjpeg.get_latest_frame()
        if frame is not None:
            self._display_frame(frame)
            self.cam_status.config(text="● Camera: đang stream", fg=config.COLORS["ok"])

        self._video_after_id = self.after(int(1000 / config.UI_FPS), self._start_video_polling)

    def _display_frame(self, bgr_frame):
        rgb_frame = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2RGB)
        tk_img = ImageTk.PhotoImage(Image.fromarray(rgb_frame))
        self.video_label.config(image=tk_img)
        self.video_label.image = tk_img   # giữ tham chiếu tránh bị dọn rác

    def _on_stream_error(self, msg):
        # Hàm này chạy ở luồng nền -> phải đẩy về luồng giao diện bằng after()
        self.after(0, lambda: self._log(f"[LỖI STREAM] {msg}"))
        self.after(0, self._stop_camera)

    def _show_placeholder(self, text):
        img = Image.new("RGB", (config.VIDEO_W, config.VIDEO_H), "#111111")
        ImageDraw.Draw(img).text((20, config.VIDEO_H // 2 - 10), text, fill="#777777")
        tk_img = ImageTk.PhotoImage(img)
        self.video_label.config(image=tk_img)
        self.video_label.image = tk_img

    # ==================================================================
    def _log(self, text):
        self.log_box.insert("end", text)
        self.log_box.see("end")
        if self.log_box.size() > 200:
            self.log_box.delete(0)