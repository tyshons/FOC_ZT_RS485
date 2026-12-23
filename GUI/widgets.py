"""Custom high-craft widgets for the Dual-Axis Turntable UI."""

import math
from threading import Lock
from urllib.parse import urlsplit
from urllib.request import urlopen

import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF, QThread, pyqtSignal
from PyQt5.QtGui import (
    QColor, QFont, QImage, QPainter, QPainterPath, QPen, QBrush,
    QPixmap, QRadialGradient
)
from PyQt5.QtWidgets import QWidget, QLabel

from protocol import (
    FY_SOFT_LIMIT_MIN_DEG,
    FY_SOFT_LIMIT_MAX_DEG,
    get_fy_soft_limits,
    normalize_angle_deg,
    fy_angle_inside_limit,
    clamp_fy_target_angle,
    fy_limited_angle_error,
)


class VideoStreamWorker(QThread):
    """在后台接收视频，优先直接解码 RK3588 的 HTTP/MJPEG。"""

    frame_ready = pyqtSignal()
    status_changed = pyqtSignal(str)

    def __init__(self, stream_url, parent=None):
        super().__init__(parent)
        self.stream_url = str(stream_url).strip()
        self._running = True
        self._frame_lock = Lock()
        self._pending_frame = None

    def stop(self):
        self._running = False

    def take_latest_frame(self):
        with self._frame_lock:
            frame = self._pending_frame
            self._pending_frame = None
            return frame

    def run(self):
        try:
            import cv2
        except ImportError:
            self.status_changed.emit(
                "缺少opencv-python，无法接收视频"
            )
            return

        url = urlsplit(self.stream_url)
        read_frames = self._read_capture
        if url.scheme in ("http", "https") and url.path.lower().endswith((".mjpg", ".mjpeg")):
            read_frames = self._read_mjpeg

        while self._running:
            try:
                self.status_changed.emit("正在连接视频流")
                read_frames(cv2)
            except Exception as exc:
                if self._running:
                    self.status_changed.emit(f"视频连接失败：{exc}，正在重试")
                    self.msleep(1000)
        self.status_changed.emit("视频已断开")

    def _read_mjpeg(self, cv2):
        with urlopen(self.stream_url, timeout=2) as response:
            self.status_changed.emit("视频已连接")
            buffer = b""
            while self._running:
                chunk = response.read1(65536)
                if not chunk:
                    raise RuntimeError("视频流已断开")
                buffer += chunk
                end = buffer.rfind(b"\xff\xd9")
                if end < 0:
                    if len(buffer) > 2_000_000:
                        buffer = buffer[-200_000:]
                    continue

                # 一次读取到多个完整帧时只解码最新的一帧。
                start = buffer.rfind(b"\xff\xd8", 0, end)
                jpeg = buffer[start:end + 2] if start >= 0 else None
                buffer = buffer[end + 2:]
                if jpeg is not None:
                    frame = cv2.imdecode(
                        np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR
                    )
                    if frame is not None:
                        self._publish_frame(frame)

    def _read_capture(self, cv2):
        capture = cv2.VideoCapture()
        try:
            # FFmpeg timeout properties must be supplied when opening the stream.
            params = [cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 2000,
                      cv2.CAP_PROP_READ_TIMEOUT_MSEC, 1500]
            if not capture.open(self.stream_url, cv2.CAP_ANY, params):
                raise RuntimeError("无法打开视频源")
            capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            self.status_changed.emit("视频已连接")
            while self._running:
                ok, frame = capture.read()
                if not ok:
                    raise RuntimeError("视频流已断开")
                self._publish_frame(frame)
        finally:
            capture.release()

    def _publish_frame(self, frame):
        height, width, _ = frame.shape
        image = QImage(
            frame.data, width, height, frame.strides[0], QImage.Format_BGR888
        ).copy()
        with self._frame_lock:
            notify = self._pending_frame is None
            self._pending_frame = image
        # 界面繁忙时只保留最新帧，避免旧帧持续排队。
        if notify:
            self.frame_ready.emit()


class DualAxisAttitudeWidget(QWidget):
    """Compact 2D Azimuth compass + Elevation arc gauge."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._az_actual = 245.0
        self._az_target = 245.0
        self._el_actual = 0.0
        self._el_target = 0.0
        self.setMinimumSize(172, 166)
        self.setMaximumSize(210, 190)

    def set_angles(self, az_actual, el_actual, az_target=None, el_target=None):
        self._az_actual = normalize_angle_deg(az_actual)
        self._el_actual = normalize_angle_deg(el_actual)
        if az_target is not None:
            self._az_target = normalize_angle_deg(az_target)
        if el_target is not None:
            self._el_target = normalize_angle_deg(el_target)
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w = self.width()
        h = self.height()
        size = min(w, h) - 16
        cx = w / 2.0
        cy = h / 2.0
        r_outer = size / 2.0
        r_inner = r_outer * 0.60

        # Subtle dial backdrop
        grad = QRadialGradient(cx, cy, r_outer)
        grad.setColorAt(0.0, QColor("#182330"))
        grad.setColorAt(1.0, QColor("#0D131A"))
        painter.setPen(QPen(QColor("#29394C"), 1.5))
        painter.setBrush(QBrush(grad))
        painter.drawEllipse(QPointF(cx, cy), r_outer, r_outer)

        # Azimuth ticks (every 15 deg, major every 90 deg)
        for deg in range(0, 360, 15):
            rad = math.radians(deg - 90.0)
            is_major = (deg % 90 == 0)
            is_mid = (deg % 45 == 0)
            tick_len = 8 if is_major else (5 if is_mid else 3)
            p1 = QPointF(cx + (r_outer - 2) * math.cos(rad), cy + (r_outer - 2) * math.sin(rad))
            p2 = QPointF(cx + (r_outer - 2 - tick_len) * math.cos(rad), cy + (r_outer - 2 - tick_len) * math.sin(rad))
            painter.setPen(QPen(QColor("#5B738C" if is_major else "#2E3F52"), 1.5 if is_major else 1.0))
            painter.drawLine(p1, p2)

        # Cardinal labels (0, 90, 180, 270)
        painter.setFont(QFont("Consolas", 8, QFont.Bold))
        painter.setPen(QColor("#7D94AB"))
        for deg, text in ((0, "0°"), (90, "90"), (180, "180"), (270, "270")):
            rad = math.radians(deg - 90.0)
            lx = cx + (r_outer - 18) * math.cos(rad)
            ly = cy + (r_outer - 18) * math.sin(rad)
            painter.drawText(QRectF(lx - 14, ly - 7, 28, 14), Qt.AlignCenter, text)

        # Inner ring for Elevation (dynamically reflects current FY soft limits)
        fy_min, fy_max = get_fy_soft_limits()
        allowed_span = (fy_max - fy_min) % 360.0
        forbidden_span = 360.0 - allowed_span
        el_rect = QRectF(cx - r_inner, cy - r_inner, r_inner * 2, r_inner * 2)
        painter.setPen(QPen(QColor(239, 68, 68, 85), 4.0, Qt.SolidLine, Qt.FlatCap))
        painter.drawArc(el_rect, int((90.0 - fy_max) * 16), int(-forbidden_span * 16))
        painter.setPen(QPen(QColor(52, 211, 153, 95), 4.0, Qt.SolidLine, Qt.FlatCap))
        painter.drawArc(el_rect, int((90.0 - fy_min) * 16), int(-allowed_span * 16))

        # Target Azimuth marker (amber dot on outer rim)
        az_t_rad = math.radians(self._az_target - 90.0)
        tx = cx + (r_outer - 4) * math.cos(az_t_rad)
        ty = cy + (r_outer - 4) * math.sin(az_t_rad)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor("#F59E0B"))
        painter.drawEllipse(QPointF(tx, ty), 3.5, 3.5)

        # Actual Azimuth pointer (cyan line + glowing tip)
        az_rad = math.radians(self._az_actual - 90.0)
        ax = cx + (r_outer - 9) * math.cos(az_rad)
        ay = cy + (r_outer - 9) * math.sin(az_rad)
        painter.setPen(QPen(QColor("#38BDF8"), 2.2, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(QPointF(cx, cy), QPointF(ax, ay))
        painter.setBrush(QColor("#38BDF8"))
        painter.drawEllipse(QPointF(ax, ay), 3.5, 3.5)

        # Actual Elevation indicator (emerald needle inside inner ring)
        el_rad = math.radians(self._el_actual - 90.0)
        ex = cx + (r_inner - 2) * math.cos(el_rad)
        ey = cy + (r_inner - 2) * math.sin(el_rad)
        painter.setPen(QPen(QColor("#34D399"), 2.2, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(QPointF(cx, cy), QPointF(ex, ey))
        painter.setBrush(QColor("#34D399"))
        painter.drawEllipse(QPointF(ex, ey), 3.0, 3.0)

        # Center hub
        painter.setPen(QPen(QColor("#38BDF8"), 1.5))
        painter.setBrush(QColor("#0F1722"))
        painter.drawEllipse(QPointF(cx, cy), 5.0, 5.0)

        # Compact legend at bottom corners
        painter.setFont(QFont("Microsoft YaHei UI", 8))
        painter.setPen(QColor("#38BDF8"))
        painter.drawText(QRectF(4, h - 16, 62, 14), Qt.AlignLeft | Qt.AlignVCenter, "● 方位")
        painter.setPen(QColor("#34D399"))
        painter.drawText(QRectF(w - 66, h - 16, 62, 14), Qt.AlignRight | Qt.AlignVCenter, "● 俯仰")


class SmartVideoCanvas(QLabel):
    """Interactive video display with optical HUD, mouse-drag ROI, and optional Virtual Trajectory overlay."""

    roi_selected = pyqtSignal(tuple)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._image = None
        self._display_rect = None
        self._drag_start = None
        self._drag_end = None

        # Optional Virtual Trajectory overlay (OFF by default; works on both standby & live video!)
        self._virtual_enabled = False
        self._virtual_pos = QPointF(0.5, 0.5)   # normalized (0..1)
        self._virtual_path = []                 # list of normalized (nx, ny) preview curve points
        self._virtual_caption = "VIRTUAL TGT"

        self._mode_label = "伺服控制"
        self._payload_tags = ["可见光"]
        self._status_text = "连接视频后可拖拽框选目标"
        self.setMinimumSize(460, 270)
        self.setAlignment(Qt.AlignCenter)
        self.setMouseTracking(True)
        self.setCursor(Qt.CrossCursor)

    def set_virtual_trajectory_visible(self, enabled):
        self._virtual_enabled = bool(enabled)
        self.update()

    def update_virtual_trajectory(self, nx, ny, caption="VIRTUAL TGT", preview_path=None):
        self._virtual_pos = QPointF(max(0.08, min(0.92, nx)), max(0.12, min(0.88, ny)))
        self._virtual_caption = caption
        if preview_path is not None:
            self._virtual_path = list(preview_path)
        if self._virtual_enabled:
            self.update()

    def set_hud_info(self, mode_label, payload_tags, status_text=None):
        self._mode_label = mode_label
        self._payload_tags = list(payload_tags)
        if status_text is not None:
            self._status_text = status_text
        self.update()

    def set_image(self, image):
        if self._image is None or self._image.size() != image.size():
            self.clear_selection()
        self._image = image
        self._update_pixmap()

    def clear_image(self):
        self._image = None
        self._display_rect = None
        self.clear()
        self.clear_selection()

    def clear_selection(self):
        self._drag_start = None
        self._drag_end = None
        self.update()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self._image is not None:
            self._update_pixmap()

    def _update_pixmap(self):
        if self._image is None or self._image.isNull():
            return
        pixmap = QPixmap.fromImage(self._image).scaled(
            self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        self.setPixmap(pixmap)
        left = (self.width() - pixmap.width()) // 2
        top = (self.height() - pixmap.height()) // 2
        self._display_rect = pixmap.rect().translated(left, top)
        self.update()

    def _active_area(self):
        if self._display_rect is not None:
            return self._display_rect
        return self.rect().adjusted(6, 6, -6, -6)

    def _image_point(self, point):
        if self._image is None or self._display_rect is None:
            return None
        rect = self._display_rect
        x = min(max(point.x(), rect.left()), rect.right())
        y = min(max(point.y(), rect.top()), rect.bottom())
        ix = round((x - rect.left()) * self._image.width() / rect.width())
        iy = round((y - rect.top()) * self._image.height() / rect.height())
        return (max(0, min(self._image.width() - 1, ix)),
                max(0, min(self._image.height() - 1, iy)))

    def _widget_point(self, image_point):
        if self._image is None or self._display_rect is None:
            return None
        rect = self._display_rect
        return (rect.left() + round(image_point[0] * rect.width() / self._image.width()),
                rect.top() + round(image_point[1] * rect.height() / self._image.height()))

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            if self._display_rect is None or not self._display_rect.contains(event.pos()):
                return
            point = self._image_point(event.pos())
            if point is not None:
                self._drag_start = point
                self._drag_end = point
                self.update()
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._drag_start is not None:
            point = self._image_point(event.pos())
            if point is not None:
                self._drag_end = point
                self.update()
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.LeftButton and self._drag_start is not None:
            point = self._image_point(event.pos()) or self._drag_end
            self._drag_end = point
            x1, y1 = self._drag_start
            x2, y2 = self._drag_end
            left, top = min(x1, x2), min(y1, y2)
            width, height = abs(x2 - x1), abs(y2 - y1)
            self._drag_start = None
            self._drag_end = None
            if width >= 8 and height >= 8:
                self.roi_selected.emit((left, top, width, height))
            self.update()
        super().mouseReleaseEvent(event)

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        rect = self.rect()
        area = self._active_area()

        # Standby background grid when no camera stream is connected
        if self._image is None:
            painter.fillRect(rect, QColor("#090E14"))
            painter.setPen(QPen(QColor(45, 65, 86, 55), 1, Qt.DotLine))
            step = 48
            for x in range(step, rect.width(), step):
                painter.drawLine(x, 0, x, rect.height())
            for y in range(step, rect.height(), step):
                painter.drawLine(0, y, rect.width(), y)

        # Center optical reticle
        cx = area.left() + area.width() / 2.0
        cy = area.top() + area.height() / 2.0
        painter.setPen(QPen(QColor(56, 189, 248, 135), 1.2))
        gap, arm = 12, 24
        painter.drawLine(QPointF(cx - gap - arm, cy), QPointF(cx - gap, cy))
        painter.drawLine(QPointF(cx + gap, cy), QPointF(cx + gap + arm, cy))
        painter.drawLine(QPointF(cx, cy - gap - arm), QPointF(cx, cy - gap))
        painter.drawLine(QPointF(cx, cy + gap), QPointF(cx, cy + gap + arm))
        painter.drawEllipse(QPointF(cx, cy), 3.0, 3.0)

        # Optional Virtual Trajectory Overlay
        if self._virtual_enabled:
            if len(self._virtual_path) >= 2:
                path = QPainterPath()
                p0 = self._virtual_path[0]
                path.moveTo(area.left() + area.width() * p0[0], area.top() + area.height() * p0[1])
                for px, py in self._virtual_path[1:]:
                    path.lineTo(area.left() + area.width() * px, area.top() + area.height() * py)
                painter.setPen(QPen(QColor(245, 158, 11, 110), 1.4, Qt.DashLine))
                painter.setBrush(Qt.NoBrush)
                painter.drawPath(path)

            tx = area.left() + area.width() * self._virtual_pos.x()
            ty = area.top() + area.height() * self._virtual_pos.y()
            target_box = QRectF(tx - 26, ty - 20, 52, 40)
            painter.setPen(QPen(QColor("#F59E0B"), 1.8))
            painter.setBrush(QColor(245, 158, 11, 32))
            painter.drawRect(target_box)
            painter.setBrush(QColor("#FCD34D"))
            painter.drawEllipse(QPointF(tx, ty), 2.5, 2.5)
            painter.setFont(QFont("Consolas", 8, QFont.Bold))
            painter.setPen(QColor("#FDE68A"))
            painter.drawText(
                QRectF(tx - 80, ty - 36, 160, 14),
                Qt.AlignCenter,
                self._virtual_caption,
            )

        # Corner framing brackets
        painter.setPen(QPen(QColor(56, 189, 248, 90), 1.5))
        m, bl = 12, 16
        w, h = rect.width(), rect.height()
        for (x0, y0, dx, dy) in (
            (m, m, 1, 1), (w - m, m, -1, 1),
            (m, h - m, 1, -1), (w - m, h - m, -1, -1)
        ):
            painter.drawLine(x0, y0, x0 + dx * bl, y0)
            painter.drawLine(x0, y0, x0, y0 + dy * bl)

        # Top-left HUD badge
        painter.setFont(QFont("Microsoft YaHei UI", 9, QFont.DemiBold))
        hud_left = f"模式: {self._mode_label}"
        if self._virtual_enabled:
            hud_left += "  |  虚拟轨迹引导中"
        if self._payload_tags:
            hud_left += "  |  " + " · ".join(self._payload_tags)
        painter.setPen(QColor("#E2E8F0"))
        painter.drawText(QRectF(20, 14, w - 40, 20), Qt.AlignLeft | Qt.AlignVCenter, hud_left)

        # Bottom-left status hint
        painter.setFont(QFont("Microsoft YaHei UI", 8))
        painter.setPen(QColor("#94A3B8" if self._image is not None else "#64748B"))
        painter.drawText(QRectF(20, h - 28, w - 40, 18), Qt.AlignLeft | Qt.AlignVCenter, self._status_text)

        # The RK3588 draws the accepted box in the live stream.
        if self._drag_start is not None and self._drag_end is not None:
            r = QRectF(QPointF(*self._widget_point(self._drag_start)),
                       QPointF(*self._widget_point(self._drag_end))).normalized()
            painter.setPen(QPen(QColor("#38BDF8"), 2.0, Qt.DashLine))
            painter.setBrush(QColor(56, 189, 248, 30))
            painter.drawRect(r)
        # Subtle outer border
        painter.setPen(QPen(QColor("#263445"), 1.0))
        painter.setBrush(Qt.NoBrush)
        painter.drawRoundedRect(rect.adjusted(0, 0, -1, -1), 8, 8)
