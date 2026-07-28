"""
video_stream.py
-----------------
Đọc luồng video MJPEG từ camera (ESP32-S3) và luôn giữ FRAME MỚI NHẤT.

LƯU Ý QUAN TRỌNG:
Không dùng cv2.VideoCapture(url) trực tiếp cho stream MJPEG kiểu
"multipart/x-mixed-replace" (kiểu ESP32-CAM/S3 hay phát). Trên Windows,
OpenCV dùng backend FFmpeg để tự "demux" - nhưng FFmpeg không hiểu
đúng kiểu stream này nên hay bị lỗi dạng:
    Assertion pkt->stream_index < (unsigned)s->nb_streams ... failed
=> Cách ổn định: tự đọc bytes thô (urllib) và tự tách từng ảnh JPEG
   bằng marker SOI/EOI (giống bản gốc), nhưng GIẢI MÃ bằng cv2.imdecode
   thay vì PIL - vẫn tận dụng được tốc độ decode nhanh của OpenCV mà
   không bị lỗi demuxer.

Cả Mode 1 và Mode 2 đều dùng chung class MJPEGReader này.
"""

import threading
import urllib.request

import cv2
import numpy as np

# Nếu buffer đọc mãi không tìm được 1 frame hoàn chỉnh (dữ liệu lỗi/rác),
# xóa buffer để tránh bị phình bộ nhớ vô hạn.
_MAX_BUFFER_BYTES = 300_000


class MJPEGReader:
    """Đọc luồng MJPEG bằng cách tự tách từng frame JPEG, chạy nền,
    luôn giữ frame mới nhất."""

    def __init__(self, url, on_error=None):
        """
        url      : địa chỉ stream, vd http://192.168.4.1:81/stream
        on_error : hàm được gọi khi có lỗi kết nối/mất stream,
                   nhận vào 1 chuỗi mô tả lỗi. Có thể để None.
        """
        self.url = url
        self.on_error = on_error

        self._running = False
        self._thread = None

        self._lock = threading.Lock()
        self._latest_frame = None  # ảnh BGR (numpy array) mới nhất từ camera

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False

    def get_latest_frame(self):
        """Lấy frame mới nhất hiện có (ảnh BGR dạng numpy array), hoặc
        None nếu chưa nhận được frame nào."""
        with self._lock:
            return self._latest_frame

    def _run(self):
        try:
            stream = urllib.request.urlopen(self.url, timeout=5)
            buf = b""
            while self._running:
                chunk = stream.read(4096)  # đọc chunk lớn hơn -> ít lần gọi hàm hơn
                if not chunk:
                    if self._running and self.on_error:
                        self.on_error("Mất kết nối tới stream.")
                    break
                buf += chunk

                start = buf.find(b"\xff\xd8")  # điểm bắt đầu 1 ảnh JPEG
                end = buf.find(b"\xff\xd9")    # điểm kết thúc 1 ảnh JPEG
                if start != -1 and end != -1 and end > start:
                    jpg_bytes = buf[start:end + 2]
                    buf = buf[end + 2:]  # phần còn lại giữ cho frame kế tiếp

                    arr = np.frombuffer(jpg_bytes, dtype=np.uint8)
                    frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
                    if frame is not None:
                        # GHI ĐÈ frame cũ bằng frame mới, không cộng dồn
                        # -> tránh hiển thị bị trễ dần theo thời gian.
                        with self._lock:
                            self._latest_frame = frame
                elif start == -1 and len(buf) > _MAX_BUFFER_BYTES:
                    buf = b""  # dữ liệu rác kéo dài bất thường -> reset buffer
        except Exception as e:
            if self._running and self.on_error:
                self.on_error(str(e))
