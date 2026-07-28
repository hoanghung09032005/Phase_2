"""
mode2_auto.py
---------------
Giao diện MODE 2: Xe tự động dò line (thuật toán PID chạy trên STM32),
có xem camera hành trình và bảng trạm đo nhiệt độ/độ ẩm.

Mode này DÙNG CHUNG đường kết nối với Mode 1 (communication.link), nên
nối ở mode nào thì mode kia cũng dùng được luôn, không phải nối 2 lần.

Phần dò line + PID nằm hoàn toàn trong STM32 (main.c). Giao diện chỉ:
  - gửi "START" / "STOP"
  - vẽ lại dữ liệu xe bắn về (5 mắt cảm biến, error, PWM 2 bánh)

Bảng trạm đo vẫn là khung sườn vì mạch chưa gắn cảm biến DHT nào -
xem ghi chú trong communication.read_sensor_data().
"""

import cv2
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageDraw, ImageTk

import config
import communication
from video_stream import MJPEGReader


class AutoPatrolFrame(tk.Frame):
    def __init__(self, parent):
        super().__init__(parent, bg=config.COLORS["bg"])

        self.is_active = False
        self.cam_connected = False
        self.auto_running = False
        self.mjpeg = None
        self._video_after_id = None
        self._link_after_id = None

        self.sensor_readings = {}

        self._build_layout()
        self._show_placeholder("Chưa có tín hiệu video")

    # ==================================================================
    # DỰNG GIAO DIỆN
    # ==================================================================
    def _build_layout(self):
        left = tk.Frame(self, bg=config.COLORS["bg"])
        left.pack(side="left", fill="both", expand=True, padx=10, pady=10)

        right = tk.Frame(self, bg=config.COLORS["bg"], width=300)
        right.pack(side="left", fill="y", padx=10, pady=10)
        right.pack_propagate(False)

        tk.Label(left, text="MODE 2 - TỰ ĐỘNG DÒ LINE", bg=config.COLORS["bg"],
                 fg=config.COLORS["accent"], font=("Segoe UI", 12, "bold")).pack(anchor="w")

        conn = tk.Frame(left, bg=config.COLORS["bg"])
        conn.pack(fill="x", pady=(8, 6))

        tk.Label(conn, text="URL stream camera:", bg=config.COLORS["bg"],
                 fg=config.COLORS["text"]).pack(anchor="w")
        self.url_entry = ttk.Entry(conn)
        self.url_entry.insert(0, config.DEFAULT_STREAM_URL)
        self.url_entry.pack(fill="x", pady=2)

        btn_row = tk.Frame(conn, bg=config.COLORS["bg"])
        btn_row.pack(fill="x", pady=2)
        self.cam_btn = ttk.Button(btn_row, text="Bật camera", command=self.toggle_camera)
        self.cam_btn.pack(side="left", fill="x", expand=True, padx=(0, 3))
        self.car_btn = ttk.Button(btn_row, text="Kết nối xe", command=self.toggle_car)
        self.car_btn.pack(side="left", fill="x", expand=True, padx=(3, 0))

        self.status_label = tk.Label(conn, text="● Xe: chưa kết nối   |   Camera: tắt",
                                     bg=config.COLORS["bg"], fg=config.COLORS["error"], anchor="w")
        self.status_label.pack(anchor="w", pady=(2, 0))

        self.video_label = tk.Label(left, bg="black")
        self.video_label.pack(pady=(6, 8))

        self.auto_btn = ttk.Button(left, text="▶ Bắt đầu tự động", command=self.toggle_auto)
        self.auto_btn.pack(fill="x")

        # --- Bảng số liệu xe gửi về ---
        tele = tk.Frame(left, bg=config.COLORS["bg"])
        tele.pack(fill="x", pady=(8, 0))
        self.sensor_cells = []
        cells = tk.Frame(tele, bg=config.COLORS["bg"])
        cells.pack(side="left")
        for _ in range(5):
            cell = tk.Label(cells, text=" ", width=3, bg=config.COLORS["panel_bg"], relief="flat")
            cell.pack(side="left", padx=2)
            self.sensor_cells.append(cell)
        self.telemetry_label = tk.Label(tele, text="  error = --   PWM L: ---- R: ----",
                                        bg=config.COLORS["bg"], fg=config.COLORS["text"],
                                        font=("Consolas", 10))
        self.telemetry_label.pack(side="left", padx=(10, 0))

        tk.Label(left, text="Log trạng thái:", bg=config.COLORS["bg"],
                 fg=config.COLORS["text"]).pack(anchor="w", pady=(8, 0))
        log_frame = tk.Frame(left, bg=config.COLORS["bg"])
        log_frame.pack(fill="both", expand=True)
        self.log_box = tk.Listbox(log_frame, height=6, bg=config.COLORS["panel_bg"],
                                  fg=config.COLORS["text"], font=("Consolas", 9),
                                  highlightthickness=0, bd=0)
        scrollbar = ttk.Scrollbar(log_frame, orient="vertical", command=self.log_box.yview)
        self.log_box.configure(yscrollcommand=scrollbar.set)
        self.log_box.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")

        # --- Cột phải: trạm đo ---
        tk.Label(right, text="TRẠM ĐO NHIỆT ĐỘ / ĐỘ ẨM", bg=config.COLORS["bg"],
                 fg=config.COLORS["accent"], font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 8))

        self.checkpoint_labels = {}
        for cp in config.CHECKPOINTS:
            row = tk.Frame(right, bg=config.COLORS["panel_bg"])
            row.pack(fill="x", pady=4)
            tk.Label(row, text=cp["name"], bg=config.COLORS["panel_bg"], fg=config.COLORS["text"],
                     font=("Segoe UI", 10, "bold"), width=8, anchor="w").pack(side="left", padx=6, pady=6)
            temp_label = tk.Label(row, text="-- °C", bg=config.COLORS["panel_bg"], fg=config.COLORS["text"])
            temp_label.pack(side="left", padx=4)
            humid_label = tk.Label(row, text="-- %RH", bg=config.COLORS["panel_bg"], fg=config.COLORS["text"])
            humid_label.pack(side="left", padx=4)
            self.checkpoint_labels[cp["id"]] = (temp_label, humid_label)

        tk.Label(right, text="(Chưa gắn cảm biến DHT nên\nchưa có dữ liệu.)",
                 bg=config.COLORS["bg"], fg="#999999", font=("Segoe UI", 8),
                 justify="left").pack(anchor="w", pady=(10, 0))

    # ==================================================================
    # VÀO / RỜI MODE
    # ==================================================================
    def on_enter(self):
        self.is_active = True
        self._start_link_polling()

    def on_leave(self):
        self.is_active = False
        if self.auto_running:
            self.toggle_auto()          # rời mode mà xe đang chạy -> phanh
        if self._link_after_id is not None:
            self.after_cancel(self._link_after_id)
            self._link_after_id = None
        if self.cam_connected:
            self._stop_camera()

    # ==================================================================
    # CHẾ ĐỘ TỰ ĐỘNG
    # ==================================================================
    def toggle_auto(self):
        if self.auto_running:
            self.auto_running = False
            self.auto_btn.config(text="▶ Bắt đầu tự động")
            communication.link.stop_all()
            self._log("[LỆNH] STOP")
        else:
            if not communication.link.connected:
                self._log("[LỖI] Chưa kết nối xe.")
                return
            self.auto_running = True
            self.auto_btn.config(text="■ Dừng tự động")
            communication.link.start_auto()
            self._log("[LỆNH] START - đặt xe lên vạch đen để nhả khoá ga.")

    # ==================================================================
    # KẾT NỐI XE
    # ==================================================================
    def toggle_car(self):
        if communication.link.connected:
            communication.link.close()
        else:
            communication.link.connect(config.CAR_IP, config.CAR_PORT)

    def _start_link_polling(self):
        if not self.is_active:
            return

        for kind, payload in communication.link.poll_events():
            if kind == "telemetry":
                self._update_telemetry(payload)
            elif kind == "state":
                self._refresh_status()
                if payload == "disconnected" and self.auto_running:
                    self.auto_running = False
                    self.auto_btn.config(text="▶ Bắt đầu tự động")
            else:
                self._log(payload if kind == "info" else f"[LỖI] {payload}")

        self._link_after_id = self.after(config.TELEMETRY_POLL_MS, self._start_link_polling)

    def _update_telemetry(self, data):
        sensor = data["sensor"]
        for i, cell in enumerate(self.sensor_cells):
            cell.config(bg=config.COLORS["accent"] if (sensor >> i) & 1 else config.COLORS["panel_bg"])
        self.telemetry_label.config(
            text=f"  error = {data['error']:+5.2f}   PWM L:{data['pwm_l']:5d} R:{data['pwm_r']:5d}")

    def _refresh_status(self):
        car_txt = "đã kết nối" if communication.link.connected else "chưa kết nối"
        cam_txt = "đang stream" if self.cam_connected else "tắt"
        color = config.COLORS["ok"] if communication.link.connected else config.COLORS["error"]
        self.status_label.config(text=f"● Xe: {car_txt}   |   Camera: {cam_txt}", fg=color)
        self.car_btn.config(text="Ngắt kết nối xe" if communication.link.connected else "Kết nối xe")

    # ==================================================================
    # CAMERA (giống hệt Mode 1, dùng chung MJPEGReader)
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
        self._refresh_status()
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
        self._refresh_status()
        self._show_placeholder("Camera đã tắt")

    def _start_video_polling(self):
        if not self.cam_connected or self.mjpeg is None:
            return
        frame = self.mjpeg.get_latest_frame()
        if frame is not None:
            self._display_frame(frame)
        self._video_after_id = self.after(int(1000 / config.UI_FPS), self._start_video_polling)

    def _display_frame(self, bgr_frame):
        rgb_frame = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2RGB)
        tk_img = ImageTk.PhotoImage(Image.fromarray(rgb_frame))
        self.video_label.config(image=tk_img)
        self.video_label.image = tk_img

    def _on_stream_error(self, msg):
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
