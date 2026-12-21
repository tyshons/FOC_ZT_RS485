import sys
import time
import socket
import serial
import serial.tools.list_ports
from pathlib import Path
from datetime import datetime
from PyQt5 import uic
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QDialog, QVBoxLayout, QHBoxLayout, QGridLayout, QWidget,
    QLabel, QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QPushButton, QGroupBox,
    QCheckBox, QMessageBox,
    QTableWidget, QTableWidgetItem, QHeaderView, QAbstractItemView
)
from PyQt5.QtCore import Qt, QTimer, QThread, pyqtSignal
from PyQt5.QtGui import QFont, QColor, QBrush, QImage, QPixmap, QPainter, QPen
import pyqtgraph as pg
import pyqtgraph.exporters
import numpy as np
import struct
from legacy_stream import extract
from serial_evidence import open_capture, record


BASE_DIR = Path(__file__).resolve().parent

# 与下位机 FOC_Control.h 保持一致：俯仰有效区间沿角度增大方向从300°跨0°到150°。
FY_SOFT_LIMIT_MIN_DEG = 300.0
FY_SOFT_LIMIT_MAX_DEG = 150.0


def normalize_angle_deg(angle_deg):
    """把角度归一化到[0, 360)。"""
    return float(angle_deg) % 360.0


def fy_angle_inside_limit(angle_deg):
    """判断角度是否处于俯仰轴允许区间。"""
    angle = normalize_angle_deg(angle_deg)
    if FY_SOFT_LIMIT_MIN_DEG <= FY_SOFT_LIMIT_MAX_DEG:
        return FY_SOFT_LIMIT_MIN_DEG <= angle <= FY_SOFT_LIMIT_MAX_DEG
    return angle >= FY_SOFT_LIMIT_MIN_DEG or angle <= FY_SOFT_LIMIT_MAX_DEG


def clamp_fy_target_angle(angle_deg):
    """把俯仰目标限制在允许区间，越界时取距离最近的边界。"""
    angle = normalize_angle_deg(angle_deg)
    if fy_angle_inside_limit(angle):
        return angle

    forward_to_min = (FY_SOFT_LIMIT_MIN_DEG - angle) % 360.0
    backward_to_max = (angle - FY_SOFT_LIMIT_MAX_DEG) % 360.0
    if forward_to_min <= backward_to_max:
        return FY_SOFT_LIMIT_MIN_DEG
    return FY_SOFT_LIMIT_MAX_DEG


def fy_limited_angle_error(target_deg, actual_deg):
    """按300°→0°→150°允许行程计算带方向的位置误差。"""
    target_position = (
        clamp_fy_target_angle(target_deg) - FY_SOFT_LIMIT_MIN_DEG
    ) % 360.0
    actual = normalize_angle_deg(actual_deg)
    if fy_angle_inside_limit(actual):
        actual_position = (actual - FY_SOFT_LIMIT_MIN_DEG) % 360.0
        return target_position - actual_position

    forward_to_min = (FY_SOFT_LIMIT_MIN_DEG - actual) % 360.0
    backward_to_max = (actual - FY_SOFT_LIMIT_MAX_DEG) % 360.0
    if forward_to_min <= backward_to_max:
        return forward_to_min
    return -backward_to_max


def build_tracking_enable_command(enabled):
    """构造上位机到下位机的跟踪模式开关帧。"""
    frame = bytearray([0xA5, 0x5A, 0x03, 0x04, 0x01 if enabled else 0x00])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


class VideoStreamWorker(QThread):
    """在后台通过OpenCV接收RTSP、HTTP/MJPEG或UDP视频流。"""

    frame_ready = pyqtSignal(QImage)
    status_changed = pyqtSignal(str)

    def __init__(self, stream_url, parent=None):
        super().__init__(parent)
        self.stream_url = str(stream_url).strip()
        self._running = True

    def stop(self):
        self._running = False

    def run(self):
        try:
            import cv2
        except ImportError:
            self.status_changed.emit(
                "缺少opencv-python，无法接收WiFi视频"
            )
            return

        capture = None
        connected = False
        while self._running:
            if capture is None:
                self.status_changed.emit(f"正在连接视频流：{self.stream_url}")
                capture = cv2.VideoCapture()
                if hasattr(cv2, "CAP_PROP_OPEN_TIMEOUT_MSEC"):
                    capture.set(cv2.CAP_PROP_OPEN_TIMEOUT_MSEC, 2000)
                if hasattr(cv2, "CAP_PROP_READ_TIMEOUT_MSEC"):
                    capture.set(cv2.CAP_PROP_READ_TIMEOUT_MSEC, 1000)
                capture.open(self.stream_url)
                capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                if not capture.isOpened():
                    capture.release()
                    capture = None
                    self.status_changed.emit("视频连接失败，1秒后重试")
                    self.msleep(1000)
                    continue
                connected = True
                self.status_changed.emit("WiFi视频已连接")

            ok, frame = capture.read()
            if not ok:
                capture.release()
                capture = None
                connected = False
                self.status_changed.emit("视频流中断，正在重新连接")
                self.msleep(300)
                continue

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
            height, width, channels = rgb.shape
            image = QImage(
                rgb.data, width, height, channels * width,
                QImage.Format_RGB888
            ).copy()
            self.frame_ready.emit(image)

        if capture is not None:
            capture.release()
        if connected:
            self.status_changed.emit("WiFi视频已断开")


class RoiVideoLabel(QLabel):
    """显示视频并把鼠标拖拽区域转换为原始帧坐标。"""

    roi_selected = pyqtSignal(tuple)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._image = None
        self._display_rect = None
        self._drag_start = None
        self._drag_end = None
        self._roi = None
        self.setMouseTracking(True)

    def set_image(self, image):
        self._image = image
        self._update_pixmap()

    def clear_image(self):
        self._image = None
        self._display_rect = None
        self.clear()
        self.clear_selection()

    def clear_selection(self):
        self._roi = None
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
            point = self._image_point(event.pos())
            if point is not None:
                self._drag_start = point
                self._drag_end = point
                self._roi = None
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
                roi = (left, top, width, height)
                self.roi_selected.emit(roi)
                # ROI 已发送给 RK3588，松开鼠标后不保留本地黄色框。
                self._roi = None
            self.update()
        super().mouseReleaseEvent(event)

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        roi = self._roi
        if self._drag_start is not None and self._drag_end is not None:
            roi = (min(self._drag_start[0], self._drag_end[0]),
                   min(self._drag_start[1], self._drag_end[1]),
                   abs(self._drag_end[0] - self._drag_start[0]),
                   abs(self._drag_end[1] - self._drag_start[1]))
            painter.setPen(QPen(QColor(60, 170, 255), 2, Qt.DashLine))
        else:
            return
        top_left = self._widget_point((roi[0], roi[1]))
        bottom_right = self._widget_point((roi[0] + roi[2], roi[1] + roi[3]))
        if top_left and bottom_right:
            painter.drawRect(top_left[0], top_left[1],
                             bottom_right[0] - top_left[0],
                             bottom_right[1] - top_left[1])

ELECTRICAL_CALIBRATION_ACTION_START = 0x01
ELECTRICAL_CALIBRATION_ACTION_CAPTURE = 0x02
ELECTRICAL_CALIBRATION_ACTION_STOP = 0x03
ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET = 0x04

ELECTRICAL_CALIBRATION_ACTION_NAMES = {
    ELECTRICAL_CALIBRATION_ACTION_START: "开始固定Ud标定",
    ELECTRICAL_CALIBRATION_ACTION_CAPTURE: "采集偏置并停机",
    ELECTRICAL_CALIBRATION_ACTION_STOP: "停止标定并停机",
    ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET: "手动应用偏置",
}


def build_electrical_calibration_command(action, axis, value=0.0):
    """构造13字节0x05/0x20电角度标定控制帧。"""
    action = int(action)
    axis = int(axis)
    value = float(value)
    if action not in ELECTRICAL_CALIBRATION_ACTION_NAMES:
        raise ValueError("未知的电角度标定动作")
    if axis not in (0x00, 0x01):
        raise ValueError("电角度标定轴必须为方位或俯仰")
    if not np.isfinite(value):
        raise ValueError("电角度标定参数必须是有限数")
    if action == ELECTRICAL_CALIBRATION_ACTION_START and value <= 0.0:
        raise ValueError("标定Ud必须大于0")

    frame = bytearray([0xA5, 0x5A, 0x05, 0x20, action, axis])
    frame.extend(struct.pack('<f', value))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def build_electrical_calibration_query_frame():
    """构造7字节0x05/0x20标定状态查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x20])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def build_adc_phase_current_query_frame(axis):
    """构造8字节0x05/0x19指定轴三相电流查询帧。"""
    axis = int(axis)
    if axis not in (0x00, 0x01):
        raise ValueError("ADC电流查询轴必须为方位或俯仰")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x19, axis])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def build_adc_current_offset_calibration_frame(axis):
    """构造9字节0x05/0x19指定轴电流零点重采帧。"""
    axis = int(axis)
    if axis not in (0x00, 0x01):
        raise ValueError("ADC电流零点标定轴必须为方位或俯仰")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x19, axis, 0x01])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def parse_adc_phase_current_report_frame(frame):
    """解析21字节0x05/0x19指定轴三相处理电流回报。"""
    frame = bytes(frame)
    if len(frame) != 21:
        raise ValueError("ADC三相电流帧长度错误")
    if frame[:4] != b'\xA5\x5A\x05\x19' or frame[-2:] != b'\x0D\x0A':
        raise ValueError("ADC三相电流帧头尾错误")
    if (sum(frame[2:18]) & 0xFF) != frame[18]:
        raise ValueError("ADC三相电流帧校验失败")
    if frame[4] not in (0x00, 0x01):
        raise ValueError("ADC三相电流帧轴号错误")
    currents = struct.unpack('<fff', frame[6:18])
    if not all(np.isfinite(value) for value in currents):
        raise ValueError("ADC三相电流帧包含无效数值")
    return {
        "axis": frame[4],
        "calibrated": bool(frame[5]),
        "current_u": currents[0],
        "current_v": currents[1],
        "current_w": currents[2],
    }


def parse_electrical_calibration_report_frame(frame):
    """解析37字节0x05/0x21双轴电角度标定状态帧。"""
    frame = bytes(frame)
    if len(frame) != 37:
        raise ValueError("电角度标定状态帧长度错误")
    if frame[:4] != b'\xA5\x5A\x05\x21' or frame[-2:] != b'\x0D\x0A':
        raise ValueError("电角度标定状态帧头尾错误")
    if (sum(frame[2:34]) & 0xFF) != frame[34]:
        raise ValueError("电角度标定状态帧校验失败")

    values = struct.unpack('<ffffff', frame[8:32])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("电角度标定状态帧包含无效数值")
    return {
        "active_mask": frame[4],
        "last_action": frame[5],
        "last_axis": frame[6],
        "accepted": bool(frame[7]),
        "current_angle_sp": values[0],
        "current_angle_fy": values[1],
        "offset_sp": values[2],
        "offset_fy": values[3],
        "ud_target_sp": values[4],
        "ud_target_fy": values[5],
        "power_state_sp": frame[32],
        "power_state_fy": frame[33],
    }

EXPERIMENT_MODE_NAMES = {
    0: "基线",
    1: "ESO",
    2: "固定前馈",
    3: "ESO + 固定前馈",
    4: "ESO + 学习前馈",
    5: "完整组合",
    6: "固定前馈扫频",
}

EXPERIMENT_SWEEP_STATE_NAMES = {
    0: "空闲/等待整圈",
    1: "正注入稳定（验收完整圈）",
    2: "正注入测量（累计合格圈）",
    3: "负注入稳定（验收完整圈）",
    4: "负注入测量（累计合格圈）",
    5: "全部完成",
}


def build_experiment_config_frame(mode, flags, learning_mode,
                                  start_order, end_order, injection_a,
                                  noise_seed=0x13579BDF):
    """构造下位机0x05/0x15实验配置帧。"""
    mode = int(mode)
    flags = int(flags)
    learning_mode = int(learning_mode)
    start_order = int(start_order)
    end_order = int(end_order)
    injection_a = float(injection_a)
    noise_seed = int(noise_seed)

    if mode not in EXPERIMENT_MODE_NAMES:
        raise ValueError("实验模式必须在0到6之间")
    if not 0 <= flags <= 0x1F:
        raise ValueError("实验标志超出范围")
    if not 0 <= learning_mode <= 2:
        raise ValueError("学习模式必须在0到2之间")
    if not 1 <= start_order <= 40:
        raise ValueError("起始阶次必须在1到40之间")
    if not start_order <= end_order <= 40:
        raise ValueError("结束阶次必须不小于起始阶次且不超过40")
    injection_limit = 0.10 if mode == 6 else 0.20
    if not np.isfinite(injection_a) or not 0.0 <= injection_a <= injection_limit:
        raise ValueError(f"注入幅值必须在0到{injection_limit:.2f} A之间")
    if not 1 <= noise_seed <= 0xFFFFFFFF:
        raise ValueError("随机扰动种子必须在1到4294967295之间")

    frame = bytearray([
        0xA5, 0x5A, 0x05, 0x15, mode, flags, learning_mode,
        start_order, end_order,
    ])
    frame.extend(struct.pack('<f', injection_a))
    frame.extend(struct.pack('<I', noise_seed))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def build_experiment_query_frame():
    """构造下位机0x05/0x15实验状态查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x15])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def parse_experiment_report_frame(frame):
    """解析下位机33字节0x05/0x16实验状态帧。"""
    frame = bytes(frame)
    if len(frame) != 33:
        raise ValueError("实验状态帧长度错误")
    if frame[:4] != b'\xA5\x5A\x05\x16' or frame[-2:] != b'\x0D\x0A':
        raise ValueError("实验状态帧头尾错误")
    if (sum(frame[2:30]) & 0xFF) != frame[30]:
        raise ValueError("实验状态帧校验失败")

    values = struct.unpack('<ffff', frame[14:30])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("实验状态帧包含无效电流")

    return {
        "active_mode": frame[4],
        "requested_mode": frame[5],
        "runtime_enabled": bool(frame[6]),
        "learning_active": bool(frame[7]),
        "learning_requested": bool(frame[8]),
        "learning_mode": frame[9],
        "sweep_state": frame[10],
        "active_order": frame[11],
        "sweep_complete": bool(frame[12]),
        "completed_order_count": frame[13],
        "iq_feedback_a": values[0],
        "iq_fixed_ff_a": values[1],
        "iq_learning_ff_a": values[2],
        "iq_eso_a": values[3],
    }


def build_eso_config_frame(bandwidth_rad_s, compensation_gain,
                           current_limit_a):
    """构造下位机0x05/0x1B ESO运行时配置帧。"""
    bandwidth_rad_s = float(bandwidth_rad_s)
    compensation_gain = float(compensation_gain)
    current_limit_a = float(current_limit_a)
    values = (bandwidth_rad_s, compensation_gain, current_limit_a)
    if not all(np.isfinite(value) for value in values):
        raise ValueError("ESO参数必须是有限数")
    if not 5.0 <= bandwidth_rad_s <= 60.0:
        raise ValueError("ESO带宽必须在5到60 rad/s之间")
    if not 0.0 <= compensation_gain <= 1.0:
        raise ValueError("ESO补偿增益必须在0到1之间")
    if not 0.0 <= current_limit_a <= 2.0:
        raise ValueError("ESO独立限幅必须在0到2 A之间")

    frame = bytearray([0xA5, 0x5A, 0x05, 0x1B, 0x01])
    frame.extend(struct.pack('<fff', *values))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def build_eso_query_frame():
    """构造下位机0x05/0x1B ESO状态查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1B])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def parse_eso_report_frame(frame):
    """解析下位机67字节0x05/0x1C ESO配置和状态帧。"""
    frame = bytes(frame)
    if len(frame) != 67:
        raise ValueError("ESO状态帧长度错误")
    if frame[:4] != b'\xA5\x5A\x05\x1C' or frame[-2:] != b'\x0D\x0A':
        raise ValueError("ESO状态帧头尾错误")
    if (sum(frame[2:64]) & 0xFF) != frame[64]:
        raise ValueError("ESO状态帧校验失败")

    values = struct.unpack('<ffffffffffff', frame[8:56])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("ESO状态帧包含无效数值")
    saturation_count, update_count = struct.unpack('<II', frame[56:64])
    return {
        "active_mode": frame[4],
        "eso_active": bool(frame[5]),
        "saturated": bool(frame[6]),
        "config_accepted": bool(frame[7]),
        "bandwidth_rad_s": values[0],
        "compensation_gain": values[1],
        "current_limit_a": values[2],
        "iq_eso_raw_a": values[3],
        "iq_eso_a": values[4],
        "iq_composite_a": values[5],
        "iq_feedback_a": values[6],
        "iq_fixed_ff_a": values[7],
        "z1_rad_s": values[8],
        "z2_rad_s2": values[9],
        "speed_error_rad_s": values[10],
        "residual_torque_nm": values[11],
        "saturation_count": saturation_count,
        "update_count": update_count,
    }


def build_lff_query_frame():
    """构造下位机0x05/0x1D学习前馈状态查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1D])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def parse_lff_report_frame(frame):
    """解析新80字节或旧51字节0x05/0x1D学习前馈状态帧。"""
    frame = bytes(frame)
    if len(frame) not in (51, 80):
        raise ValueError("学习前馈状态帧长度错误")
    if frame[:4] != b'\xA5\x5A\x05\x1D' or frame[-2:] != b'\x0D\x0A':
        raise ValueError("学习前馈状态帧头尾错误")
    checksum_index = 48 if len(frame) == 51 else 77
    if (sum(frame[2:checksum_index]) & 0xFF) != frame[checksum_index]:
        raise ValueError("学习前馈状态帧校验失败")

    current_bin = struct.unpack('<H', frame[10:12])[0]
    counters = struct.unpack('<IIII', frame[12:28])
    values = struct.unpack('<fffff', frame[28:48])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("学习前馈状态帧包含无效数值")
    status = {
        "active_mode": frame[4],
        "learning_active": bool(frame[5]),
        "learning_requested": bool(frame[6]),
        "learning_mode": frame[7],
        "active_table_index": frame[8],
        "selected_order_count": frame[9],
        "current_bin": current_bin,
        "revolution_count": counters[0],
        "covered_revolution_count": counters[1],
        "update_count": counters[2],
        "dropped_revolution_count": counters[3],
        "last_coverage": values[0],
        "rho_mean": values[1],
        "table_rms_current_a": values[2],
        "table_peak_current_a": values[3],
        "iq_learning_ff_a": values[4],
    }
    if len(frame) == 80:
        extended = struct.unpack('<ffffff', frame[48:72])
        if not all(np.isfinite(value) for value in extended):
            raise ValueError("学习前馈状态帧扩展字段包含无效数值")
        noise_seed = struct.unpack('<I', frame[72:76])[0]
        state_flags = frame[76]
        status.update({
            "global_rho": extended[0],
            "iq_learning_dc_a": extended[1],
            "iq_learning_ac_a": extended[2],
            "table_mean_current_a": extended[3],
            "iq_training_noise_a": extended[4],
            "training_noise_amplitude_a": extended[5],
            "training_noise_seed": noise_seed,
            "training_noise_enabled": bool(state_flags & 0x01),
            "learning_frozen": bool(state_flags & 0x02),
        })
    else:
        status.update({
            "global_rho": status["rho_mean"],
            "iq_learning_dc_a": 0.0,
            "iq_learning_ac_a": status["iq_learning_ff_a"],
            "table_mean_current_a": 0.0,
            "iq_training_noise_a": 0.0,
            "training_noise_amplitude_a": 0.0,
            "training_noise_seed": 0,
            "training_noise_enabled": False,
            "learning_frozen": (
                not status["learning_requested"] and status["update_count"] > 0
            ),
        })
    return status


def build_lff_order_query_frame(order):
    """构造0x05/0x1E单阶学习诊断查询帧。"""
    order = int(order)
    if not 0 <= order <= 40:
        raise ValueError("学习诊断阶次必须在0到40之间")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1E, order])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def parse_lff_order_report_frame(frame):
    """解析35字节0x05/0x1E单阶学习诊断回报。"""
    frame = bytes(frame)
    if len(frame) != 35:
        raise ValueError("学习逐阶诊断帧长度错误")
    if frame[:4] != b'\xA5\x5A\x05\x1E' or frame[-2:] != b'\x0D\x0A':
        raise ValueError("学习逐阶诊断帧头尾错误")
    if (sum(frame[2:32]) & 0xFF) != frame[32]:
        raise ValueError("学习逐阶诊断帧校验失败")
    values = struct.unpack('<fffff', frame[8:28])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("学习逐阶诊断帧包含无效数值")
    if frame[4] > 40:
        raise ValueError("学习逐阶诊断帧阶次超出范围")
    return {
        "order": frame[4],
        "selected": bool(frame[5]),
        "learning_mode": frame[6],
        "rho": values[0],
        "residual_cos_current_a": values[1],
        "residual_sin_current_a": values[2],
        "learned_cos_current_a": values[3],
        "learned_sin_current_a": values[4],
        "update_count": struct.unpack('<I', frame[28:32])[0],
    }


def build_lff_table_query_frame(start_bin):
    """构造0x05/0x1F学习交流表分块查询帧。"""
    start_bin = int(start_bin)
    if not 0 <= start_bin < 720:
        raise ValueError("学习表起始位置槽必须在0到719之间")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1F])
    frame.extend(struct.pack('<H', start_bin))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def parse_lff_table_report_frame(frame):
    """解析79字节0x05/0x1F学习交流表分块回报。"""
    frame = bytes(frame)
    if len(frame) != 79:
        raise ValueError("学习表分块帧长度错误")
    if frame[:4] != b'\xA5\x5A\x05\x1F' or frame[-2:] != b'\x0D\x0A':
        raise ValueError("学习表分块帧头尾错误")
    if (sum(frame[2:76]) & 0xFF) != frame[76]:
        raise ValueError("学习表分块帧校验失败")
    count = frame[6]
    if count > 16:
        raise ValueError("学习表分块数量错误")
    values = struct.unpack('<ffffffffffffffff', frame[12:76])
    dc_current_a = struct.unpack('<f', frame[8:12])[0]
    if (not np.isfinite(dc_current_a) or
            not all(np.isfinite(value) for value in values[:count])):
        raise ValueError("学习表分块包含无效数值")
    return {
        "start_bin": struct.unpack('<H', frame[4:6])[0],
        "count": count,
        "active_table_index": frame[7],
        "dc_current_a": dc_current_a,
        "ac_current_a": list(values[:count]),
    }


def build_sweep_result_query_frame(order):
    """构造按机械阶次读取固定前馈扫频结果的0x05/0x1A查询帧。"""
    order = int(order)
    if not 1 <= order <= 40:
        raise ValueError("扫频结果阶次必须在1到40之间")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1A, order])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b'\x0D\x0A')
    return bytes(frame)


def parse_sweep_result_report_frame(frame):
    """解析下位机37字节0x05/0x1A单阶扫频结果帧。"""
    frame = bytes(frame)
    if len(frame) != 37:
        raise ValueError("扫频结果帧长度错误")
    if frame[:4] != b'\xA5\x5A\x05\x1A' or frame[-2:] != b'\x0D\x0A':
        raise ValueError("扫频结果帧头尾错误")
    if (sum(frame[2:34]) & 0xFF) != frame[34]:
        raise ValueError("扫频结果帧校验失败")
    order = frame[4]
    if not 1 <= order <= 40:
        raise ValueError("扫频结果帧阶次超出范围")
    values = struct.unpack('<fffffff', frame[6:34])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("扫频结果帧包含无效数值")
    return {
        "order": order,
        "valid": bool(frame[5]),
        "baseline_cos_rpm": values[0],
        "baseline_sin_rpm": values[1],
        "response_cos_rpm_per_a": values[2],
        "response_sin_rpm_per_a": values[3],
        "response_magnitude_rpm_per_a": values[4],
        "recommended_cos_current_a": values[5],
        "recommended_sin_current_a": values[6],
        "recommended_magnitude_a": float(np.hypot(values[5], values[6])),
    }

BASE_WINDOW_STYLE = """
    QMainWindow, QDialog {
        background-color: #171b20;
    }
    QWidget {
        color: #dce3ea;
        font-family: "Microsoft YaHei UI";
        font-size: 14px;
    }
    QLabel {
        color: #c8d1da;
    }
    QGroupBox {
        background-color: #1d232a;
        border: 1px solid #39434d;
        margin-top: 12px;
        padding-top: 8px;
        font-weight: bold;
    }
    QGroupBox::title {
        subcontrol-origin: margin;
        subcontrol-position: top center;
        padding: 0 8px;
        color: #e4eaf0;
    }
    QPushButton {
        min-height: 22px;
        padding: 2px 8px;
        color: #f4f7fa;
        background-color: #35414c;
        border: 1px solid #4a5865;
        border-radius: 4px;
        font-weight: 600;
    }
    QPushButton:hover {
        background-color: #425160;
        border-color: #5d7183;
    }
    QPushButton:pressed {
        background-color: #29343e;
    }
    QPushButton:disabled {
        color: #7e8993;
        background-color: #272d33;
        border-color: #343c44;
    }
    QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {
        min-height: 22px;
        padding: 2px 6px;
        color: #edf2f6;
        background-color: #14191e;
        border: 1px solid #45515d;
        border-radius: 3px;
        selection-background-color: #2f7fa9;
    }
    QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus {
        border-color: #4ea3cf;
    }
    QComboBox::drop-down {
        width: 20px;
        border: none;
    }
    QToolTip {
        color: #f4f7fa;
        background-color: #26313a;
        border: 1px solid #536371;
        padding: 4px;
    }
    QScrollBar:vertical {
        width: 12px;
        margin: 0;
        background-color: #171c21;
    }
    QScrollBar::handle:vertical {
        min-height: 24px;
        background-color: #4a5661;
        border-radius: 4px;
    }
    QScrollBar::handle:vertical:hover {
        background-color: #60707e;
    }
    QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical,
    QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical {
        height: 0;
        background: none;
        border: none;
    }
"""

MAIN_WINDOW_STYLE = """
    QComboBox QAbstractItemView {
        color: #111111;
        background-color: #ffffff;
        border: 1px solid #45515d;
        selection-color: #ffffff;
        selection-background-color: #2f7fa9;
        outline: none;
    }
    QComboBox QAbstractItemView::item {
        color: #111111;
        min-height: 24px;
        padding: 2px 6px;
    }
    QComboBox QAbstractItemView::item:selected {
        color: #ffffff;
        background-color: #2f7fa9;
    }
    QMenu {
        color: #dce3ea;
        background-color: #1d232a;
        border: 1px solid #4a5865;
        padding: 4px;
    }
    QMenu::item {
        color: #dce3ea;
        background-color: transparent;
        padding: 7px 28px 7px 12px;
    }
    QMenu::item:selected {
        color: #ffffff;
        background-color: #2e759d;
    }
    QMenu::separator {
        height: 1px;
        background-color: #3c4853;
        margin: 4px 8px;
    }
    QTextEdit#log_text {
        color: #79e6a5;
        background-color: #101419;
        border: 1px solid #36414b;
        font-family: Consolas, "Microsoft YaHei UI";
        font-size: 14px;
    }
    QLCDNumber {
        color: #43d9e6;
        background-color: #090c0f;
        border: 1px solid #43515d;
    }
    QLabel#video_frame {
        color: #65d99a;
        background-color: #050708;
        border: 1px solid #3c4853;
        font-size: 18px;
    }
"""


def load_ui_file(filename, widget):
    """从当前源码目录加载Qt Designer界面文件。"""
    ui_path = BASE_DIR / filename
    if not ui_path.is_file():
        raise FileNotFoundError(f"UI file not found: {ui_path}")
    return uic.loadUi(str(ui_path), widget)


class ExperimentControlDialog(QDialog):
    """通过现有0x15/0x16协议控制和监视下位机实验。"""

    def __init__(self, main_window):
        super().__init__(main_window)
        self.main_window = main_window
        self.setWindowTitle("位置域实验控制")
        self.setMinimumSize(1180, 900)
        self.setWindowFlag(Qt.WindowContextHelpButtonHint, False)
        self.setStyleSheet(BASE_WINDOW_STYLE)

        root_layout = QVBoxLayout(self)
        root_layout.setContentsMargins(14, 14, 14, 14)
        root_layout.setSpacing(10)

        config_group = QGroupBox("实验配置", self)
        config_layout = QGridLayout(config_group)
        config_layout.setHorizontalSpacing(10)
        config_layout.setVerticalSpacing(8)

        self.mode_combo = QComboBox(config_group)
        for mode, name in EXPERIMENT_MODE_NAMES.items():
            self.mode_combo.addItem(f"{mode} - {name}", mode)
        self.mode_combo.setCurrentIndex(self.mode_combo.findData(0))

        self.learning_mode_combo = QComboBox(config_group)
        self.learning_mode_combo.addItem("0 - 普通学习", 0)
        self.learning_mode_combo.addItem("1 - 选择性学习", 1)
        self.learning_mode_combo.addItem("2 - 全局学习", 2)
        self.learning_mode_combo.setCurrentIndex(self.learning_mode_combo.findData(1))

        self.start_order_spin = QSpinBox(config_group)
        self.start_order_spin.setRange(1, 40)
        self.start_order_spin.setValue(1)
        self.end_order_spin = QSpinBox(config_group)
        self.end_order_spin.setRange(1, 40)
        self.end_order_spin.setValue(1)
        self.injection_spin = QDoubleSpinBox(config_group)
        self.injection_spin.setRange(0.0, 0.10)
        self.injection_spin.setDecimals(3)
        self.injection_spin.setSingleStep(0.01)
        self.injection_spin.setValue(0.03)
        self.injection_spin.setSuffix(" A")
        self.noise_enable_check = QCheckBox("训练随机扰动", config_group)
        self.noise_amplitude_spin = QDoubleSpinBox(config_group)
        self.noise_amplitude_spin.setRange(0.0, 0.20)
        self.noise_amplitude_spin.setDecimals(3)
        self.noise_amplitude_spin.setSingleStep(0.01)
        self.noise_amplitude_spin.setValue(0.05)
        self.noise_amplitude_spin.setSuffix(" A")
        self.noise_seed_spin = QSpinBox(config_group)
        self.noise_seed_spin.setRange(1, 0x7FFFFFFF)
        self.noise_seed_spin.setValue(0x13579BDF)

        config_layout.addWidget(QLabel("实验模式：", config_group), 0, 0)
        config_layout.addWidget(self.mode_combo, 0, 1)
        config_layout.addWidget(QLabel("学习模式：", config_group), 0, 2)
        config_layout.addWidget(self.learning_mode_combo, 0, 3)
        config_layout.addWidget(QLabel("起始阶次：", config_group), 1, 0)
        config_layout.addWidget(self.start_order_spin, 1, 1)
        config_layout.addWidget(QLabel("结束阶次：", config_group), 1, 2)
        config_layout.addWidget(self.end_order_spin, 1, 3)
        config_layout.addWidget(QLabel("扫频注入：", config_group), 2, 0)
        config_layout.addWidget(self.injection_spin, 2, 1)
        config_layout.addWidget(self.noise_enable_check, 2, 2)
        config_layout.addWidget(self.noise_amplitude_spin, 2, 3)
        config_layout.addWidget(QLabel("随机种子：", config_group), 2, 4)
        config_layout.addWidget(self.noise_seed_spin, 2, 5)

        button_row = QHBoxLayout()
        self.apply_button = QPushButton("应用配置", config_group)
        self.reset_button = QPushButton("清空扫频结果", config_group)
        self.start_button = QPushButton("启动扫频", config_group)
        self.stop_button = QPushButton("停止扫频", config_group)
        self.baseline_button = QPushButton("返回基线", config_group)
        self.query_button = QPushButton("立即查询", config_group)
        self.start_button.setStyleSheet(
            "background-color:#23875f;border:1px solid #48b987;color:white;"
        )
        self.stop_button.setStyleSheet(
            "background-color:#a64040;border:1px solid #d66a6a;color:white;"
        )
        for button in (
            self.apply_button, self.reset_button, self.start_button,
            self.stop_button, self.baseline_button, self.query_button,
        ):
            button_row.addWidget(button)
        config_layout.addLayout(button_row, 3, 0, 1, 6)
        root_layout.addWidget(config_group)

        status_group = QGroupBox("下位机实验状态", self)
        status_layout = QGridLayout(status_group)
        self.status_labels = {}
        status_items = (
            ("connection", "串口连接"),
            ("runtime", "运行时模式"),
            ("requested_mode", "请求模式"),
            ("active_mode", "实际模式"),
            ("sweep_state", "扫频阶段"),
            ("active_order", "当前阶次"),
            ("completed", "完成情况"),
            ("power", "方位功率级"),
            ("speed", "实际速度"),
            ("speed_quality", "近2秒速度质量"),
            ("iq", "实际Q轴电流"),
            ("id", "实际D轴电流"),
        )
        for index, (key, title) in enumerate(status_items):
            row = index // 2
            column = (index % 2) * 2
            status_layout.addWidget(QLabel(f"{title}：", status_group), row, column)
            value_label = QLabel("--", status_group)
            value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            self.status_labels[key] = value_label
            status_layout.addWidget(value_label, row, column + 1)
        root_layout.addWidget(status_group)

        current_group = QGroupBox("实验电流分量", self)
        current_layout = QGridLayout(current_group)
        self.current_labels = {}
        for index, (key, title) in enumerate((
            ("iq_feedback_a", "速度PI"),
            ("iq_fixed_ff_a", "固定前馈"),
            ("iq_learning_ff_a", "学习前馈"),
            ("iq_eso_a", "ESO补偿"),
        )):
            current_layout.addWidget(QLabel(f"{title}：", current_group), 0, index * 2)
            value_label = QLabel("-- A", current_group)
            value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            self.current_labels[key] = value_label
            current_layout.addWidget(value_label, 0, index * 2 + 1)
        root_layout.addWidget(current_group)

        learning_group = QGroupBox("学习前馈控制与状态", self)
        learning_layout = QGridLayout(learning_group)
        learning_layout.setHorizontalSpacing(10)
        learning_layout.setVerticalSpacing(7)

        self.learning_clear_button = QPushButton("清空学习表", learning_group)
        self.learning_start_button = QPushButton("开始/继续学习", learning_group)
        self.learning_pause_button = QPushButton("暂停学习", learning_group)
        self.learning_query_button = QPushButton("查询学习状态", learning_group)
        self.learning_order_query_button = QPushButton("查询逐阶诊断", learning_group)
        self.learning_order_export_button = QPushButton("导出逐阶CSV", learning_group)
        self.learning_table_query_button = QPushButton("读取学习表", learning_group)
        self.learning_table_export_button = QPushButton("导出学习表CSV", learning_group)
        self.learning_start_button.setStyleSheet(
            "background-color:#23875f;border:1px solid #48b987;color:white;"
        )
        self.learning_pause_button.setStyleSheet(
            "background-color:#a26a28;border:1px solid #d59a50;color:white;"
        )
        for column, button in enumerate((
            self.learning_clear_button, self.learning_start_button,
            self.learning_pause_button, self.learning_query_button,
        )):
            learning_layout.addWidget(button, 0, column * 2, 1, 2)
        for column, button in enumerate((
            self.learning_order_query_button,
            self.learning_order_export_button,
            self.learning_table_query_button,
            self.learning_table_export_button,
        )):
            learning_layout.addWidget(button, 1, column * 2, 1, 2)

        self.learning_status_labels = {}
        learning_status_items = (
            ("state", "学习状态"),
            ("mode", "学习策略"),
            ("revolutions", "圈数（总/覆盖）"),
            ("updates", "学习表更新"),
            ("dropped", "丢弃圈数"),
            ("coverage", "最近覆盖率"),
            ("selection", "谐波筛选"),
            ("table", "学习表幅值"),
            ("current_bin", "当前位置槽"),
            ("dc", "0阶平均负载"),
            ("ac", "位置交流输出"),
            ("noise", "训练随机扰动"),
            ("frozen", "冻结状态"),
        )
        for index, (key, title) in enumerate(learning_status_items):
            row = 2 + index // 3
            column = (index % 3) * 3
            learning_layout.addWidget(
                QLabel(f"{title}：", learning_group), row, column
            )
            value_label = QLabel("--", learning_group)
            value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            self.learning_status_labels[key] = value_label
            learning_layout.addWidget(value_label, row, column + 1, 1, 2)
        root_layout.addWidget(learning_group)

        eso_group = QGroupBox("ESO配置与运行状态", self)
        eso_layout = QGridLayout(eso_group)
        eso_layout.setHorizontalSpacing(10)
        eso_layout.setVerticalSpacing(7)

        self.eso_bandwidth_spin = QDoubleSpinBox(eso_group)
        self.eso_bandwidth_spin.setRange(5.0, 60.0)
        self.eso_bandwidth_spin.setDecimals(1)
        self.eso_bandwidth_spin.setSingleStep(5.0)
        self.eso_bandwidth_spin.setValue(30.0)
        self.eso_bandwidth_spin.setSuffix(" rad/s")
        self.eso_gain_spin = QDoubleSpinBox(eso_group)
        self.eso_gain_spin.setRange(0.0, 1.0)
        self.eso_gain_spin.setDecimals(2)
        self.eso_gain_spin.setSingleStep(0.1)
        self.eso_gain_spin.setValue(0.2)
        self.eso_limit_spin = QDoubleSpinBox(eso_group)
        self.eso_limit_spin.setRange(0.0, 2.0)
        self.eso_limit_spin.setDecimals(2)
        self.eso_limit_spin.setSingleStep(0.1)
        self.eso_limit_spin.setValue(0.3)
        self.eso_limit_spin.setSuffix(" A")

        eso_layout.addWidget(QLabel("观测器带宽：", eso_group), 0, 0)
        eso_layout.addWidget(self.eso_bandwidth_spin, 0, 1)
        eso_layout.addWidget(QLabel("补偿增益：", eso_group), 0, 2)
        eso_layout.addWidget(self.eso_gain_spin, 0, 3)
        eso_layout.addWidget(QLabel("独立限幅：", eso_group), 0, 4)
        eso_layout.addWidget(self.eso_limit_spin, 0, 5)

        self.eso_apply_button = QPushButton("应用ESO参数", eso_group)
        self.eso_reset_button = QPushButton("复位ESO状态", eso_group)
        self.eso_query_button = QPushButton("查询ESO", eso_group)
        eso_layout.addWidget(self.eso_apply_button, 0, 6)
        eso_layout.addWidget(self.eso_reset_button, 0, 7)
        eso_layout.addWidget(self.eso_query_button, 0, 8)

        self.eso_status_labels = {}
        self._eso_controls_initialized = False
        eso_status_items = (
            ("state", "ESO状态"),
            ("config", "下位机实际参数"),
            ("iq_eso_raw_a", "原始补偿"),
            ("iq_eso_a", "实际补偿"),
            ("iq_composite_a", "合成Iq"),
            ("z1_rpm", "z1速度估计"),
            ("speed_error_rpm", "观测误差"),
            ("residual_torque_nm", "剩余扰动"),
            ("saturation", "限幅统计"),
        )
        for index, (key, title) in enumerate(eso_status_items):
            row = 1 + index // 4
            column = (index % 4) * 2
            eso_layout.addWidget(QLabel(f"{title}：", eso_group), row, column)
            value_label = QLabel("--", eso_group)
            value_label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            self.eso_status_labels[key] = value_label
            eso_layout.addWidget(value_label, row, column + 1)
        root_layout.addWidget(eso_group)

        result_group = QGroupBox("固定前馈扫频结果", self)
        result_layout = QVBoxLayout(result_group)
        result_button_row = QHBoxLayout()
        self.result_query_button = QPushButton("查询全部结果", result_group)
        self.result_export_button = QPushButton("导出结果CSV", result_group)
        self.result_clear_button = QPushButton("清空本地显示", result_group)
        result_button_row.addWidget(self.result_query_button)
        result_button_row.addWidget(self.result_export_button)
        result_button_row.addWidget(self.result_clear_button)
        result_button_row.addStretch(1)
        result_layout.addLayout(result_button_row)

        self.result_table = QTableWidget(0, 10, result_group)
        self.result_table.setHorizontalHeaderLabels((
            "阶次", "有效", "基线Cos\n(RPM)", "基线Sin\n(RPM)",
            "响应Cos\n(RPM/A)", "响应Sin\n(RPM/A)", "响应幅值\n(RPM/A)",
            "建议Cos\n(A)", "建议Sin\n(A)", "建议幅值\n(A)",
        ))
        self.result_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.result_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.result_table.setAlternatingRowColors(True)
        self.result_table.setStyleSheet("""
            QTableWidget {
                background-color: #14191f;
                alternate-background-color: #1b2229;
                color: #edf3f8;
                gridline-color: #465463;
                border: 1px solid #465463;
                selection-background-color: #16769a;
                selection-color: #ffffff;
                font-size: 13px;
            }
            QTableWidget::item {
                padding: 5px;
                border: none;
            }
            QTableWidget::item:selected {
                background-color: #16769a;
                color: #ffffff;
            }
            QHeaderView::section {
                background-color: #29343e;
                color: #f7fafc;
                border: 0;
                border-right: 1px solid #526171;
                border-bottom: 1px solid #526171;
                padding: 6px 4px;
                font-weight: bold;
                font-size: 13px;
            }
            QTableCornerButton::section {
                background-color: #29343e;
                border: 1px solid #526171;
            }
        """)
        self.result_table.verticalHeader().setVisible(False)
        result_header = self.result_table.horizontalHeader()
        result_header.setStyleSheet("""
            QHeaderView {
                background-color: #26313b;
                color: #ffffff;
            }
            QHeaderView::section:horizontal {
                background-color: #26313b;
                color: #ffffff;
                border: none;
                border-right: 1px solid #657585;
                border-bottom: 1px solid #657585;
                padding: 6px 4px;
                font-family: "Microsoft YaHei UI";
                font-size: 13px;
                font-weight: 600;
            }
        """)
        result_header.setDefaultAlignment(Qt.AlignCenter)
        result_header.setMinimumHeight(48)
        result_header.setSectionResizeMode(QHeaderView.Interactive)
        result_header.setStretchLastSection(True)
        header_font = QFont("Microsoft YaHei UI", 10)
        header_font.setBold(True)
        for column in range(self.result_table.columnCount()):
            header_item = self.result_table.horizontalHeaderItem(column)
            if header_item is not None:
                header_item.setForeground(QBrush(QColor("#FFFFFF")))
                header_item.setBackground(QBrush(QColor("#26313B")))
                header_item.setFont(header_font)
        result_column_widths = (58, 65, 92, 92, 106, 106, 108, 92, 92, 102)
        for column, width in enumerate(result_column_widths):
            self.result_table.setColumnWidth(column, width)
        self.result_table.setMinimumHeight(190)
        result_layout.addWidget(self.result_table)
        root_layout.addWidget(result_group)

        notice = QLabel(
            "启动扫频前必须先用主界面使能方位轴并稳定在5 RPM。"
            "扫频按完整机械圈检查平均速度和角度覆盖率，瞬时越过4.5~5.5 RPM不会重新清零；"
            "模式1/3/4/5的ESO通过“应用配置”启用，不要点击“启动扫频”。"
            "学习前馈请选择模式4或5，先应用配置并稳定在5 RPM，再清空学习表并开始学习；"
            "选择性学习通常到第5个有效完整圈才会首次更新。"
            "做抗随机扰动对照时勾选训练随机扰动并固定种子；点击暂停学习后，"
            "下位机会冻结学习结果并自动撤销随机扰动，此时再记录无扰动验证数据。",
            self,
        )
        notice.setWordWrap(True)
        notice.setStyleSheet("color:#f0b65b;padding:4px;")
        root_layout.addWidget(notice)

        self.start_order_spin.valueChanged.connect(self._keep_order_range_valid)
        self.apply_button.clicked.connect(self.main_window.apply_experiment_config)
        self.reset_button.clicked.connect(self.main_window.reset_experiment_sweep)
        self.start_button.clicked.connect(self.main_window.start_experiment_sweep)
        self.stop_button.clicked.connect(self.main_window.stop_experiment_sweep)
        self.baseline_button.clicked.connect(self.main_window.return_experiment_baseline)
        self.query_button.clicked.connect(
            lambda: self.main_window.request_experiment_status(manual=True)
        )
        self.eso_apply_button.clicked.connect(self.main_window.apply_eso_config)
        self.eso_reset_button.clicked.connect(self.main_window.reset_eso_state)
        self.eso_query_button.clicked.connect(
            lambda: self.main_window.request_eso_status(manual=True)
        )
        self.learning_clear_button.clicked.connect(
            self.main_window.clear_learning_table
        )
        self.learning_start_button.clicked.connect(
            self.main_window.start_learning_feedforward
        )
        self.learning_pause_button.clicked.connect(
            self.main_window.pause_learning_feedforward
        )
        self.learning_query_button.clicked.connect(
            lambda: self.main_window.request_lff_status(manual=True)
        )
        self.learning_order_query_button.clicked.connect(
            lambda: self.main_window.query_lff_order_diagnostics(manual=True)
        )
        self.learning_order_export_button.clicked.connect(
            self.main_window.export_lff_order_diagnostics
        )
        self.learning_table_query_button.clicked.connect(
            lambda: self.main_window.query_lff_table(manual=True)
        )
        self.learning_table_export_button.clicked.connect(
            self.main_window.export_lff_table
        )
        self.result_query_button.clicked.connect(
            self.main_window.query_experiment_results
        )
        self.result_export_button.clicked.connect(
            self.main_window.export_experiment_results
        )
        self.result_clear_button.clicked.connect(
            self.main_window.clear_local_experiment_results
        )
        self.set_connected(self.main_window.is_connected)

    def _keep_order_range_valid(self, start_order):
        self.end_order_spin.setMinimum(start_order)
        if self.end_order_spin.value() < start_order:
            self.end_order_spin.setValue(start_order)

    def experiment_config(self):
        return {
            "mode": int(self.mode_combo.currentData()),
            "learning_mode": int(self.learning_mode_combo.currentData()),
            "start_order": self.start_order_spin.value(),
            "end_order": self.end_order_spin.value(),
            "injection_a": self.injection_spin.value(),
            "noise_enabled": self.noise_enable_check.isChecked(),
            "noise_amplitude_a": self.noise_amplitude_spin.value(),
            "noise_seed": self.noise_seed_spin.value(),
        }

    def eso_config(self):
        return {
            "bandwidth_rad_s": self.eso_bandwidth_spin.value(),
            "compensation_gain": self.eso_gain_spin.value(),
            "current_limit_a": self.eso_limit_spin.value(),
        }

    def set_connected(self, connected):
        self.status_labels["connection"].setText("已连接" if connected else "未连接")
        for button in (
            self.apply_button, self.reset_button, self.start_button,
            self.stop_button, self.baseline_button, self.query_button,
            self.result_query_button, self.result_export_button,
            self.result_clear_button, self.eso_apply_button,
            self.eso_reset_button, self.eso_query_button,
            self.learning_clear_button, self.learning_start_button,
            self.learning_pause_button, self.learning_query_button,
            self.learning_order_query_button,
            self.learning_order_export_button,
            self.learning_table_query_button,
            self.learning_table_export_button,
        ):
            button.setEnabled(bool(connected))

    def clear_result_table(self):
        """只清空界面表格，不清除下位机RAM中的实验结果。"""
        self.result_table.setRowCount(0)

    def update_sweep_result(self, result):
        """按阶次插入或更新一行扫频结果。"""
        order = int(result["order"])
        target_row = None
        for row in range(self.result_table.rowCount()):
            item = self.result_table.item(row, 0)
            if item is not None and int(item.text()) == order:
                target_row = row
                break
        if target_row is None:
            target_row = self.result_table.rowCount()
            for row in range(self.result_table.rowCount()):
                item = self.result_table.item(row, 0)
                if item is not None and int(item.text()) > order:
                    target_row = row
                    break
            self.result_table.insertRow(target_row)

        values = (
            str(order),
            "可用" if result["valid"] else "无效",
            f"{result['baseline_cos_rpm']:.6f}",
            f"{result['baseline_sin_rpm']:.6f}",
            f"{result['response_cos_rpm_per_a']:.6f}",
            f"{result['response_sin_rpm_per_a']:.6f}",
            f"{result['response_magnitude_rpm_per_a']:.6f}",
            f"{result['recommended_cos_current_a']:.6f}",
            f"{result['recommended_sin_current_a']:.6f}",
            f"{result['recommended_magnitude_a']:.6f}",
        )
        for column, value in enumerate(values):
            item = QTableWidgetItem(value)
            item.setTextAlignment(Qt.AlignCenter)
            self.result_table.setItem(target_row, column, item)

    def update_status(self, status):
        active_mode = status["active_mode"]
        requested_mode = status["requested_mode"]
        sweep_state = status["sweep_state"]
        self.status_labels["runtime"].setText(
            "已启用" if status["runtime_enabled"] else "固件已锁定基线"
        )
        self.status_labels["requested_mode"].setText(
            f"{requested_mode} - {EXPERIMENT_MODE_NAMES.get(requested_mode, '未知')}"
        )
        self.status_labels["active_mode"].setText(
            f"{active_mode} - {EXPERIMENT_MODE_NAMES.get(active_mode, '未知')}"
        )
        self.status_labels["sweep_state"].setText(
            f"{sweep_state} - {EXPERIMENT_SWEEP_STATE_NAMES.get(sweep_state, '未知')}"
        )
        self.status_labels["active_order"].setText(str(status["active_order"]))
        complete_text = "已完成" if status["sweep_complete"] else "未完成"
        self.status_labels["completed"].setText(
            f"{complete_text}，已完成{status['completed_order_count']}阶"
        )
        for key, label in self.current_labels.items():
            label.setText(f"{status[key]:.4f} A")

    def update_live_telemetry(self, speed_rpm, iq_a, id_a, power_state,
                              speed_statistics=None):
        power_text = {0: "停机", 1: "等待编码器", 2: "已使能"}.get(
            power_state, f"未知({power_state})"
        )
        self.status_labels["power"].setText(power_text)
        self.status_labels["speed"].setText(f"{speed_rpm:.3f} RPM")
        if speed_statistics is None:
            self.status_labels["speed_quality"].setText("正在收集连续数据")
        else:
            self.status_labels["speed_quality"].setText(
                f"均值{speed_statistics['mean']:.3f}，"
                f"范围{speed_statistics['minimum']:.3f}~"
                f"{speed_statistics['maximum']:.3f} RPM"
            )
        self.status_labels["iq"].setText(f"{iq_a:.4f} A")
        self.status_labels["id"].setText(f"{id_a:.4f} A")

    def update_eso_status(self, status):
        """刷新ESO运行参数、观测状态和限幅统计。"""
        if not self._eso_controls_initialized:
            controls = (
                (self.eso_bandwidth_spin, status["bandwidth_rad_s"]),
                (self.eso_gain_spin, status["compensation_gain"]),
                (self.eso_limit_spin, status["current_limit_a"]),
            )
            for control, value in controls:
                control.blockSignals(True)
                control.setValue(value)
                control.blockSignals(False)
            self._eso_controls_initialized = True

        state_text = "运行中" if status["eso_active"] else "未启用"
        if not status["config_accepted"]:
            state_text += "，上次参数被拒绝"
        self.eso_status_labels["state"].setText(state_text)
        self.eso_status_labels["config"].setText(
            f"带宽{status['bandwidth_rad_s']:.1f} rad/s，"
            f"增益{status['compensation_gain']:.2f}，"
            f"限幅{status['current_limit_a']:.2f} A"
        )
        self.eso_status_labels["iq_eso_raw_a"].setText(
            f"{status['iq_eso_raw_a']:.4f} A"
        )
        self.eso_status_labels["iq_eso_a"].setText(
            f"{status['iq_eso_a']:.4f} A"
        )
        self.eso_status_labels["iq_composite_a"].setText(
            f"{status['iq_composite_a']:.4f} A"
        )
        rad_s_to_rpm = 60.0 / (2.0 * np.pi)
        self.eso_status_labels["z1_rpm"].setText(
            f"{status['z1_rad_s'] * rad_s_to_rpm:.4f} RPM"
        )
        self.eso_status_labels["speed_error_rpm"].setText(
            f"{status['speed_error_rad_s'] * rad_s_to_rpm:.4f} RPM"
        )
        self.eso_status_labels["residual_torque_nm"].setText(
            f"{status['residual_torque_nm']:.6f} N·m"
        )
        update_count = status["update_count"]
        saturation_ratio = (
            100.0 * status["saturation_count"] / update_count
            if update_count else 0.0
        )
        saturation_label = self.eso_status_labels["saturation"]
        saturation_label.setText(
            f"{saturation_ratio:.2f}% ({status['saturation_count']}/{update_count})"
        )
        saturation_label.setStyleSheet(
            "color:#ff6b6b;font-weight:bold;" if status["saturated"] else ""
        )

    def update_lff_status(self, status):
        """刷新学习前馈采集、筛选和学习表状态。"""
        mode_names = {0: "普通学习", 1: "选择性学习", 2: "全局学习"}
        if status["learning_active"]:
            state_text = "学习中"
        elif status["learning_requested"]:
            state_text = "已请求，等待模式4/5生效"
        elif status["learning_frozen"]:
            state_text = "已冻结，保留学习结果"
        else:
            state_text = "未开始"
        self.learning_status_labels["state"].setText(state_text)
        self.learning_status_labels["mode"].setText(
            f"{status['learning_mode']} - "
            f"{mode_names.get(status['learning_mode'], '未知')}"
        )
        self.learning_status_labels["revolutions"].setText(
            f"{status['revolution_count']} / "
            f"{status['covered_revolution_count']}"
        )
        self.learning_status_labels["updates"].setText(
            str(status["update_count"])
        )
        dropped_label = self.learning_status_labels["dropped"]
        dropped_label.setText(str(status["dropped_revolution_count"]))
        dropped_label.setStyleSheet(
            "color:#ff6b6b;font-weight:bold;"
            if status["dropped_revolution_count"] else ""
        )
        coverage_label = self.learning_status_labels["coverage"]
        coverage_label.setText(f"{100.0 * status['last_coverage']:.2f}%")
        coverage_label.setStyleSheet(
            "color:#ff6b6b;font-weight:bold;"
            if (status["revolution_count"] and
                status["last_coverage"] < 0.95) else ""
        )
        self.learning_status_labels["selection"].setText(
            f"{status['selected_order_count']}/41，"
            f"可信能量={status['rho_mean']:.3f}，"
            f"全局ρ={status['global_rho']:.3f}"
        )
        self.learning_status_labels["table"].setText(
            f"RMS={status['table_rms_current_a']:.4f} A，"
            f"峰值={status['table_peak_current_a']:.4f} A，"
            f"均值={status['table_mean_current_a']:.5f} A"
        )
        self.learning_status_labels["current_bin"].setText(
            f"{status['current_bin']}/719"
        )
        self.learning_status_labels["dc"].setText(
            f"{status['iq_learning_dc_a']:.4f} A"
        )
        self.learning_status_labels["ac"].setText(
            f"{status['iq_learning_ac_a']:.4f} A"
        )
        noise_state = "开启" if status["training_noise_enabled"] else "关闭"
        self.learning_status_labels["noise"].setText(
            f"{noise_state}，配置±{status['training_noise_amplitude_a']:.3f} A，"
            f"实际{status['iq_training_noise_a']:.4f} A，"
            f"种子{status['training_noise_seed']}"
        )
        self.learning_status_labels["frozen"].setText(
            "已冻结，可做无扰动验证" if status["learning_frozen"]
            else "未冻结"
        )

    def showEvent(self, event):
        super().showEvent(event)
        self.set_connected(self.main_window.is_connected)
        self.main_window.request_experiment_status(manual=False)
        self.main_window.request_eso_status(manual=False)
        self.main_window.request_lff_status(manual=False)


class ElectricalCalibrationDialog(QDialog):
    """双轴电角度偏置标定窗口。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.main_window = parent
        self.status = {}
        self.adc_phase_status = {}
        self.setWindowTitle("双轴电角度标定")
        self.setMinimumWidth(620)
        self.setStyleSheet(BASE_WINDOW_STYLE)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(16, 16, 16, 16)
        layout.setSpacing(10)

        warning = QLabel(
            "使用方法：选择轴和Ud后点击开始。下位机固定输出电角度为0°，直接给"
            "Ud、Uq=0，不运行电流PI；实际Id/Iq仍按实时电角度计算。转子稳定后点击"
            "“读取机械角并应用”，该角度就是运行偏置。",
            self,
        )
        warning.setWordWrap(True)
        warning.setStyleSheet(
            "color:#ffd166;background:#3b3424;border:1px solid #8f7430;"
            "padding:8px;border-radius:4px;"
        )
        layout.addWidget(warning)

        control_group = QGroupBox("标定控制", self)
        control_grid = QGridLayout(control_group)
        control_grid.addWidget(QLabel("标定轴：", control_group), 0, 0)
        self.axis_combo = QComboBox(control_group)
        self.axis_combo.addItem("方位轴 SP", 0x00)
        self.axis_combo.addItem("俯仰轴 FY", 0x01)
        control_grid.addWidget(self.axis_combo, 0, 1)

        control_grid.addWidget(QLabel("Ud给定：", control_group), 0, 2)
        self.ud_spin = QDoubleSpinBox(control_group)
        self.ud_spin.setRange(0.01, 10.0)
        self.ud_spin.setDecimals(3)
        self.ud_spin.setSingleStep(0.05)
        self.ud_spin.setValue(0.1)
        self.ud_spin.setSuffix(" V")
        self.ud_spin.setToolTip("标定时直接输出D轴电压，Uq固定为0，不运行电流PI")
        control_grid.addWidget(self.ud_spin, 0, 3)

        button_row = QHBoxLayout()
        self.start_button = QPushButton("开始：电角度0°，给Ud，Uq=0", control_group)
        self.capture_button = QPushButton("读取机械角并应用", control_group)
        self.stop_button = QPushButton("停止", control_group)
        button_row.addWidget(self.start_button)
        button_row.addWidget(self.capture_button)
        button_row.addWidget(self.stop_button)
        control_grid.addLayout(button_row, 1, 0, 1, 4)

        self.current_offset_button = QPushButton(
            "重新校准所选轴电流零点（自动停机）", control_group
        )
        self.current_offset_button.setToolTip(
            "先给电流采样电路上电；点击后下位机停止所选轴并重新采集ADC零点"
        )
        control_grid.addWidget(self.current_offset_button, 2, 0, 1, 4)
        layout.addWidget(control_group)

        status_group = QGroupBox("实时状态", self)
        status_grid = QGridLayout(status_group)
        self.state_labels = {}
        rows = (
            ("axis_state", "所选轴状态"),
            ("current_angle", "当前机械角度"),
            ("ud_target", "Ud给定"),
            ("id_measured", "Id实测"),
            ("iq_measured", "Iq实测"),
            ("adc_phase_current", "g_adc_current U / V / W"),
            ("offset_sp", "SP运行时偏置"),
            ("offset_fy", "FY运行时偏置"),
            ("last_result", "最后操作"),
        )
        for row, (key, title) in enumerate(rows):
            status_grid.addWidget(QLabel(title + "：", status_group), row, 0)
            label = QLabel("--", status_group)
            label.setTextInteractionFlags(Qt.TextSelectableByMouse)
            status_grid.addWidget(label, row, 1)
            self.state_labels[key] = label
        layout.addWidget(status_group)

        manual_group = QGroupBox("手动应用已知偏置", self)
        manual_layout = QHBoxLayout(manual_group)
        manual_layout.addWidget(QLabel("偏置角度：", manual_group))
        self.offset_spin = QDoubleSpinBox(manual_group)
        self.offset_spin.setRange(0.0, 359.9999)
        self.offset_spin.setDecimals(4)
        self.offset_spin.setSingleStep(0.1)
        self.offset_spin.setSuffix(" °")
        manual_layout.addWidget(self.offset_spin, 1)
        self.apply_offset_button = QPushButton("应用到所选轴", manual_group)
        self.apply_offset_button.setToolTip("直接修改所选轴本次上电使用的偏置")
        manual_layout.addWidget(self.apply_offset_button)
        layout.addWidget(manual_group)

        note = QLabel(
            "当前偏置存放在RAM中，只在本次上电有效。确认结果后，请把SP/FY数值"
            "分别写入FOC_Control.h中的两个OFFSET DEFAULT宏后重新编译。",
            self,
        )
        note.setWordWrap(True)
        note.setStyleSheet("color:#a9bac7;")
        layout.addWidget(note)

        self.axis_combo.currentIndexChanged.connect(self.refresh_view)
        self.start_button.clicked.connect(self.start_calibration)
        self.capture_button.clicked.connect(self.capture_offset)
        self.stop_button.clicked.connect(self.stop_calibration)
        self.current_offset_button.clicked.connect(self.calibrate_current_offset)
        self.apply_offset_button.clicked.connect(self.apply_manual_offset)

        self.query_timer = QTimer(self)
        self.query_timer.setInterval(250)
        self.query_timer.timeout.connect(self.poll_status)
        self.set_connected(False)

    def selected_axis(self):
        return int(self.axis_combo.currentData())

    def set_connected(self, connected):
        self.control_enabled = bool(connected)
        self.refresh_view()

    def selected_power_state(self):
        axis = self.selected_axis()
        key = "power_state_sp" if axis == 0x00 else "power_state_fy"
        fallback = self.main_window.az_power_state if axis == 0x00 else self.main_window.el_power_state
        return int(self.status.get(key, fallback))

    def selected_active(self):
        mask = int(self.status.get("active_mask", 0))
        bit = 0x01 if self.selected_axis() == 0x00 else 0x02
        return bool(mask & bit)

    def refresh_view(self, *args):
        axis = self.selected_axis()
        is_sp = axis == 0x00
        power_state = self.selected_power_state()
        active = self.selected_active()
        power_text = {0: "停机", 1: "等待编码器", 2: "已使能"}.get(
            power_state, f"未知({power_state})"
        )
        state_text = "固定Ud标定中" if active else power_text
        self.state_labels["axis_state"].setText(state_text)

        angle_key = "current_angle_sp" if is_sp else "current_angle_fy"
        ud_key = "ud_target_sp" if is_sp else "ud_target_fy"
        angle = self.status.get(
            angle_key,
            self.main_window.current_az_actual if is_sp else self.main_window.current_el_actual,
        )
        ud_target = self.status.get(ud_key, 0.0)
        id_measured = self.main_window.last_d_current_a if is_sp else self.main_window.last_el_d_current_a
        iq_measured = self.main_window.last_q_current_a if is_sp else self.main_window.last_el_q_current_a
        self.state_labels["current_angle"].setText(f"{float(angle):.4f} °")
        self.state_labels["ud_target"].setText(f"{float(ud_target):.4f} V")
        self.state_labels["id_measured"].setText(
            "--" if id_measured is None else f"{id_measured:.4f} A"
        )
        self.state_labels["iq_measured"].setText(
            "--" if iq_measured is None else f"{iq_measured:.4f} A"
        )
        phase_status = self.adc_phase_status.get(axis)
        if phase_status:
            calibration_text = "已校准" if phase_status["calibrated"] else "未校准"
            self.state_labels["adc_phase_current"].setText(
                f"{phase_status['current_u']:+.4f} / "
                f"{phase_status['current_v']:+.4f} / "
                f"{phase_status['current_w']:+.4f} A（{calibration_text}）"
            )
        else:
            self.state_labels["adc_phase_current"].setText("-- / -- / --")
        self.state_labels["offset_sp"].setText(
            f"{float(self.status.get('offset_sp', 0.0)):.4f} °"
        )
        self.state_labels["offset_fy"].setText(
            f"{float(self.status.get('offset_fy', 0.0)):.4f} °"
        )
        connected = bool(getattr(self, "control_enabled", False))
        self.axis_combo.setEnabled(connected and not bool(self.status.get("active_mask", 0)))
        self.start_button.setEnabled(connected)
        self.capture_button.setEnabled(connected)
        self.stop_button.setEnabled(connected)
        self.current_offset_button.setEnabled(connected)
        self.apply_offset_button.setEnabled(connected)

    def update_status(self, status):
        self.status = dict(status)
        action = status.get("last_action", 0)
        axis = status.get("last_axis", 0xFF)
        action_name = ELECTRICAL_CALIBRATION_ACTION_NAMES.get(action, "状态查询")
        axis_name = {0x00: "SP", 0x01: "FY"}.get(axis, "--")
        if action:
            result = "已接受" if status.get("accepted") else "被拒绝"
            self.state_labels["last_result"].setText(
                f"{axis_name} {action_name}：{result}"
            )
            if not status.get("accepted"):
                self.state_labels["last_result"].setStyleSheet(
                    "color:#ff6b6b;font-weight:bold;"
                )
            else:
                self.state_labels["last_result"].setStyleSheet("")
        self.refresh_view()

    def update_adc_phase_current(self, status):
        self.adc_phase_status[int(status["axis"])] = dict(status)
        self.refresh_view()

    def poll_status(self):
        self.main_window.request_electrical_calibration_status(False)
        self.main_window.request_adc_phase_current(self.selected_axis(), False)

    def start_calibration(self):
        self.main_window.send_electrical_calibration_command(
            ELECTRICAL_CALIBRATION_ACTION_START,
            self.selected_axis(),
            self.ud_spin.value(),
        )

    def capture_offset(self):
        self.main_window.send_electrical_calibration_command(
            ELECTRICAL_CALIBRATION_ACTION_CAPTURE,
            self.selected_axis(),
            0.0,
        )

    def stop_calibration(self):
        self.main_window.send_electrical_calibration_command(
            ELECTRICAL_CALIBRATION_ACTION_STOP,
            self.selected_axis(),
            0.0,
        )

    def calibrate_current_offset(self):
        self.main_window.send_adc_current_offset_calibration(self.selected_axis())

    def apply_manual_offset(self):
        self.main_window.send_electrical_calibration_command(
            ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET,
            self.selected_axis(),
            self.offset_spin.value(),
        )

    def showEvent(self, event):
        super().showEvent(event)
        self.set_connected(self.main_window.is_connected)
        self.main_window.request_electrical_calibration_status(False)
        self.main_window.request_adc_phase_current(self.selected_axis(), False)
        self.query_timer.start()

    def closeEvent(self, event):
        self.query_timer.stop()
        if self.main_window.is_connected:
            active_mask = int(self.status.get("active_mask", 0))
            for axis, bit in ((0x00, 0x01), (0x01, 0x02)):
                if active_mask & bit:
                    self.main_window.send_electrical_calibration_command(
                        ELECTRICAL_CALIBRATION_ACTION_STOP, axis, 0.0
                    )
            if active_mask:
                self.main_window.log_message("标定窗口关闭，已请求停止所有标定轴")
        super().closeEvent(event)


class SecondWindow(QDialog):
    """第二个窗口类伺服控制界面"""

    SERVO_PID_FIELDS = {
        0x02: ("lineEdit_7", "lineEdit_8", "lineEdit_9"),
        0x01: ("lineEdit_4", "lineEdit_5", "lineEdit_6"),
        0x00: ("lineEdit_1", "lineEdit_2", "lineEdit_3"),
        0x03: ("lineEdit_19", "lineEdit_20", "lineEdit_21"),
    }
    TRACKING_PID_FIELDS = {
        0x02: ("lineEdit_16", "lineEdit_17", "lineEdit_18"),
        0x01: ("lineEdit_13", "lineEdit_14", "lineEdit_15"),
        0x00: ("lineEdit_10", "lineEdit_11", "lineEdit_12"),
        0x03: ("lineEdit_22", "lineEdit_23", "lineEdit_24"),
    }

    def __init__(self, parent=None):
        super().__init__(parent)
        # 加载手动控制界面文件。
        load_ui_file('manual_control.ui', self)
        self.setWindowTitle("手动控制面板")

        # 获取父窗口引用，用于访问串口连接和日志功能
        self.main_window = parent

        # 手动方向键的步进角度由主界面的“手动速度”控件统一设置。
        self.step_size = self.main_window.manual_step_size if self.main_window else 5.0

        self.current_az = self.main_window.current_az_actual
        self.current_el = self.main_window.current_el_actual

        # 连接按键信号
        self.connect_manual_buttons()

        self.setStyleSheet(BASE_WINDOW_STYLE)

        # 设置特殊按键样式
        self.setup_button_styles()

        # ✅ 根据当前模式设置控件状态
        self.update_controls_by_mode()
        self.setup_pid_panel()

        # 初始化日志
        self.log_message("手动控制面板初始化完成")

    def _axis_code_from_combo(self, combo):
        """协议轴号：0 为水平/方位轴，1 为俯仰轴。"""
        return 0x01 if "俯仰" in combo.currentText() else 0x00

    def _pid_fields_for_offset(self, parameter_offset):
        if parameter_offset == 1:
            return self.SERVO_PID_FIELDS
        return self.TRACKING_PID_FIELDS

    def _install_dual_current_fields(self):
        self._install_current_pair(
            self.groupBox_2, self.label_3,
            ("lineEdit_1", "lineEdit_2", "lineEdit_3"),
            ("lineEdit_19", "lineEdit_20", "lineEdit_21"),
            "servo"
        )
        if hasattr(self, "groupBox_3") and hasattr(self, "label_6"):
            self._install_current_pair(
                self.groupBox_3, self.label_6,
                ("lineEdit_10", "lineEdit_11", "lineEdit_12"),
                ("lineEdit_22", "lineEdit_23", "lineEdit_24"),
                "tracking"
            )

    def _install_current_pair(self, group_box, q_label, q_field_names,
                              d_field_names, name_prefix):
        q_label.setText("Q轴电流环")
        q_label.setGeometry(355, 40, 85, 18)

        for field_name in q_field_names:
            line_edit = getattr(self, field_name, None)
            if line_edit is not None:
                geometry = line_edit.geometry()
                line_edit.setGeometry(355, geometry.y(), 80, geometry.height())

        d_label_name = f"label_{name_prefix}_id_current"
        d_label = getattr(self, d_label_name, None)
        if d_label is None:
            d_label = QLabel("D轴电流环", group_box)
            d_label.setObjectName(d_label_name)
            setattr(self, d_label_name, d_label)
        d_label.setGeometry(445, 40, 85, 18)
        d_label.show()

        for index, field_name in enumerate(d_field_names):
            line_edit = getattr(self, field_name, None)
            if line_edit is None:
                line_edit = QLineEdit(group_box)
                line_edit.setObjectName(field_name)
                setattr(self, field_name, line_edit)
            line_edit.setGeometry(445, 70 + index * 60, 80, 31)
            line_edit.show()

    def _set_pid_fields(self, parameter_offset, loop_code, params):
        field_names = self._pid_fields_for_offset(parameter_offset).get(loop_code)
        if not field_names:
            return
        for field_name, value in zip(field_names, params):
            line_edit = getattr(self, field_name, None)
            if line_edit is not None:
                line_edit.setText(f"{value:.6g}")

    def _fill_pid_group_from_cache(self, mode_code, axis_code, parameter_offset):
        if not self.main_window:
            return
        for loop_code in self._pid_fields_for_offset(parameter_offset):
            params = self.main_window.get_pid_cache(mode_code, axis_code, loop_code)
            if params is not None:
                self._set_pid_fields(parameter_offset, loop_code, params)

    def setup_pid_panel(self):
        if not self.main_window:
            return

        self._install_dual_current_fields()
        self.comboBox2.currentIndexChanged.connect(self.refresh_servo_pid_fields)
        if hasattr(self, 'comboBox2_2'):
            self.comboBox2_2.currentIndexChanged.connect(self.refresh_tracking_pid_fields)

        self.refresh_servo_pid_fields()
        self.refresh_tracking_pid_fields()

    def refresh_servo_pid_fields(self, *args):
        axis_code = self._axis_code_from_combo(self.comboBox2)
        self._fill_pid_group_from_cache(0x02, axis_code, 1)
        if self.main_window:
            self.main_window.request_pid_params(0x02, axis_code, 0xFF)

    def refresh_tracking_pid_fields(self, *args):
        if not hasattr(self, 'comboBox2_2'):
            return
        axis_code = self._axis_code_from_combo(self.comboBox2_2)
        self._fill_pid_group_from_cache(0x03, axis_code, 10)
        if self.main_window:
            self.main_window.request_pid_params(0x03, axis_code, 0xFF)

    def apply_pid_report(self, mode_code, axis_code, loop_code, params):
        if mode_code == 0x02 and axis_code == self._axis_code_from_combo(self.comboBox2):
            self._set_pid_fields(1, loop_code, params)
        elif (mode_code == 0x03 and hasattr(self, 'comboBox2_2') and
              axis_code == self._axis_code_from_combo(self.comboBox2_2)):
            self._set_pid_fields(10, loop_code, params)

    def update_controls_by_mode(self):
        """根据主窗口的当前模式更新控件的启用/禁用状态"""
        if not self.main_window:
            return

        current_mode = self.main_window.current_mode

        if current_mode == "tracking":  # 视觉跟踪模式
            # 禁用方向按钮和伺服参数发送按钮。
            self.up.setEnabled(False)
            self.down.setEnabled(False)
            self.left.setEnabled(False)
            self.right.setEnabled(False)
            self.zero.setEnabled(False)
            self.sendpid.setEnabled(False)

            # 启用跟踪参数发送按钮（如果存在）。
            if hasattr(self, 'sendpid_2'):
                self.sendpid_2.setEnabled(True)

            self.log_message("视觉跟踪模式：上下左右和sendpid已禁用")

        elif current_mode == "servo":  # 伺服模式
            # 伺服模式下双轴方向按钮和参数发送均可用。
            self.up.setEnabled(True)
            self.down.setEnabled(True)
            self.left.setEnabled(True)
            self.right.setEnabled(True)
            self.sendpid.setEnabled(True)

            # 禁用跟踪参数发送按钮（如果存在）。
            if hasattr(self, 'sendpid_2'):
                self.sendpid_2.setEnabled(False)

            self.log_message("伺服模式：sendpid_2已禁用")

    def setup_button_styles(self):
        """设置按键的特殊样式"""
        # 方向键样式
        direction_style = """
            QPushButton {
                background-color: #2e759d;
                color: white;
                border: 1px solid #4a9ac3;
                border-radius: 4px;
                font-weight: bold;
                font-size: 14px;
            }
            QPushButton:hover {
                background-color: #3888b3;
                border-color: #67b4d8;
            }
            QPushButton:pressed {
                background-color: #245e80;
            }
            QPushButton:disabled {
                background-color: #272d33;
                color: #7e8993;
                border-color: #343c44;
            }
        """

        # 归零按键样式
        zero_style = """
            QPushButton {
                background-color: #b94747;
                color: white;
                border: 1px solid #d26363;
                border-radius: 4px;
                font-weight: bold;
                font-size: 14px;
            }
            QPushButton:hover {
                background-color: #cc5454;
                border-color: #e47a7a;
            }
            QPushButton:pressed {
                background-color: #993838;
            }
        """

        # 应用样式（根据你的UI文件中的按键名称调整）
        try:
            self.up.setStyleSheet(direction_style)
            self.down.setStyleSheet(direction_style)
            self.left.setStyleSheet(direction_style)
            self.right.setStyleSheet(direction_style)
            self.zero.setStyleSheet(zero_style)
        except AttributeError as e:
            self.log_message(f"按键样式设置失败: {e}")

    def connect_manual_buttons(self):
        """连接手动控制按键的信号"""
        try:
            # 连接方向控制按键
            self.up.clicked.connect(lambda: self.move_elevation(1))  # 仰角增加
            self.down.clicked.connect(lambda: self.move_elevation(-1))  # 仰角减少
            self.left.clicked.connect(lambda: self.move_azimuth(-1))  # 方位角减少
            self.right.clicked.connect(lambda: self.move_azimuth(1))  # 方位角增加
            self.sendpid.clicked.connect(self.send_pid_parameters)
            self.sendpid_2.clicked.connect(self.send_pid2_parameters)
            self.zero.clicked.connect(self.move_to_zero)  # 归零

            self.log_message("手动控制按键绑定成功")

        except AttributeError as e:
            self.log_message(f"按键绑定失败: {e}")
            self.log_message("请检查UI文件中的按键名称是否正确")

    def move_azimuth(self, direction):
        """控制方位角移动"""
        # ✅ 检查按钮是否被禁用
        if not self.left.isEnabled() and not self.right.isEnabled():
            self.log_message("当前模式下方位角控制已禁用")
            return

        try:
            # 用上一次目标角度累加，避免实际角度回传慢时连续点击无变化。
            current_az = self.current_az

            new_az = current_az + (direction * self.step_size)

            # 水平轴按 0~360 度循环。
            if new_az >= 360:
                new_az -= 360
            elif new_az < 0:
                new_az += 360

            self.current_az = new_az

            # 更新主界面的期望角度
            if self.main_window:
                self.main_window.current_az_target = new_az

            # 构造发送数据
            data = bytearray()
            data.append(0xA5)  # 帧头1
            data.append(0x5A)  # 帧头2
            data.append(0x02)  # 模式码，伺服模式
            data.append(0x01)  # 功能码，角度设置功能
            data.append(0x00)  # 方位轴代码

            # 按小端字节序添加单精度期望位置。
            data += struct.pack('<f', new_az)

            # 计算校验和：从模式码开始到期望位置结束
            checksum = sum(data[2:]) & 0xFF
            data.append(checksum)

            # 结束符
            data += b'\x0D\x0A'

            if self.send_command(data):
                self.log_message(
                    f"水平轴向{'右' if direction > 0 else '左'}移动 "
                    f"{self.step_size:g}°，目标: {new_az:.2f}°"
                )
            else:
                self.log_message("水平轴移动指令发送失败")

        except Exception as e:
            self.log_message(f"方位角移动失败: {e}")

    def move_elevation(self, direction):
        """控制仰角移动"""
        if not self.up.isEnabled() and not self.down.isEnabled():
            self.log_message("当前模式下俯仰角控制已禁用")
            return

        try:
            requested_el = self.current_el + direction * self.step_size
            new_el = clamp_fy_target_angle(requested_el)
            if new_el == self.current_el and new_el != requested_el:
                self.log_message(
                    f"俯仰轴已到软件限位 {new_el:.1f}°，禁止继续向外移动"
                )
                return
            self.current_el = new_el
            if self.main_window:
                self.main_window.current_el_target = new_el

            data = bytearray([0xA5, 0x5A, 0x02, 0x01, 0x01])
            data.extend(struct.pack('<f', new_el))
            data.append(sum(data[2:]) & 0xFF)
            data.extend(b'\x0D\x0A')
            if self.send_command(data):
                self.log_message(
                    f"俯仰轴向{'上' if direction > 0 else '下'}移动 "
                    f"{self.step_size:g}°，目标: {new_el:.2f}°"
                )
            else:
                self.log_message("俯仰轴移动指令发送失败")
        except Exception as e:
            self.log_message(f"俯仰角移动失败: {e}")

    def move_to_zero(self):
        """归位操作：水平轴回到245度，俯仰轴回到0度。"""
        try:
            home_az = 245.0
            home_el = 0.0
            self.current_az = home_az
            self.current_el = home_el

            # 更新主窗口水平轴期望角度
            if self.main_window:
                self.main_window.current_az_target = home_az
                self.main_window.current_el_target = home_el

            data = bytearray([0xA5, 0x5A, 0x02, 0x01])
            data.extend(struct.pack('<f', home_az))
            data.extend(struct.pack('<f', home_el))
            data.append(sum(data[2:]) & 0xFF)
            data.extend(b'\x0D\x0A')

            if self.send_command(data):
                self.log_message("双轴归位指令已发送: AZ=245°, EL=0°")
            else:
                self.log_message("水平轴归位指令发送失败")

        except Exception as e:
            self.log_message(f"归位操作失败: {e}")

    def send_command(self, command):
        """发送控制指令"""
        if self.main_window and self.main_window.is_connected:
            return self.main_window.send_serial_data(command)
        else:
            self.log_message("错误: 串口未连接")
            return False

    def log_message(self, msg):
        """记录日志消息"""
        if self.main_window:
            self.main_window.log_message(f"[手动面板] {msg}")
        else:
            print(f"[手动面板] {msg}")

    def closeEvent(self, event):
        """窗口关闭事件"""
        self.log_message("手动控制面板已关闭")
        event.accept()

    def send_pid_parameters(self):
        """发送伺服模式 PID 参数。"""
        self._send_pid_parameters(
            self.sendpid, self.comboBox1, self.comboBox2, 1, 0x00
        )

    def send_pid2_parameters(self):
        """发送跟踪模式 PID 参数。"""
        self._send_pid_parameters(
            self.sendpid_2, self.comboBox1_2, self.comboBox2_2, 10, 0x03
        )

    def _send_pid_parameters(self, button, loop_combo, axis_combo,
                             parameter_offset, feature_code):
        if not button.isEnabled():
            self.log_message("当前模式下 PID 功能已禁用")
            return

        loop_type = loop_combo.currentText()
        axis_type = axis_combo.currentText()
        loop_map = {
            "速度环": 0x01,
            "位置环": 0x02,
            "图像环": 0x02,
        }
        field_map = self._pid_fields_for_offset(parameter_offset)
        axis_code = self._axis_code_from_combo(axis_combo)

        if loop_type == "电流环":
            loop_requests = ((0x00, "Q轴电流环"), (0x03, "D轴电流环"))
        else:
            loop_code = loop_map.get(loop_type)
            if loop_code is None:
                self.log_message(f"无效的 PID 类型: {axis_type} {loop_type}")
                return
            loop_requests = ((loop_code, loop_type),)

        mode_code = {
            "servo": 0x02,
            "tracking": 0x03,
        }.get(self.main_window.current_mode if self.main_window else None, 0x02)

        for loop_code, loop_label in loop_requests:
            field_names = field_map.get(loop_code)
            if not field_names:
                self.log_message(f"未配置 PID 参数输入框: loop=0x{loop_code:02X}")
                return

            params = self._read_pid_params(field_names)
            if params is None:
                return

            try:
                if self._send_pid_packet(mode_code, feature_code, axis_code,
                                         loop_code, params):
                    self.log_message(f"发送 {axis_type} {loop_label} PID参数成功: {params}")
                else:
                    self.log_message(f"发送 {axis_type} {loop_label} PID参数失败")
            except Exception as exc:
                self.log_message(f"发送PID参数异常: {exc}")

    def _read_pid_params(self, field_names):
        params = []
        for field_name in field_names:
            line_edit = getattr(self, field_name, None)
            if line_edit is None:
                self.log_message(f"未找到 PID 参数输入框: {field_name}")
                return None
            try:
                params.append(float(line_edit.text().strip() or 0.0))
            except ValueError:
                self.log_message(f"PID 参数必须是数字: {field_name}")
                return None
        return params

    def _send_pid_packet(self, mode_code, feature_code, axis_code,
                         loop_code, params):
        data = bytearray([0xA5, 0x5A, mode_code, feature_code,
                          axis_code, loop_code])
        if any(not np.isfinite(x) or not 0 <= x <= bound
               for x, bound in zip(params, (100, 1000, 1))):
            self.log_message("PID 参数超出固件允许范围")
            return False
        for value in params:
            data.extend(struct.pack('<f', value))
        data.append(sum(data[2:]) & 0xFF)
        data.extend(b'\x0D\x0A')

        if self.send_command(data):
            if self.main_window:
                self.main_window.update_pid_cache(mode_code, axis_code, loop_code, params)
            return True
        return False

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        # 加载主界面文件。
        load_ui_file('main_window.ui', self)
        self.configure_dual_axis_ui()
        self.video_worker = None
        self.latest_video_image = None
        self.setup_video_stream()
        self.setup_plot_controls()
        self.configure_communication_panel()
        # 初始化第二个窗口变量
        self.second_window = None
        self.experiment_dialog = None
        self.electrical_calibration_dialog = None

        # 初始化设备状态
        self.device_power_status = False  # 俯仰轴开关机状态
        self.device_power2_status = False  # 方位轴开关机状态
        self.az_power_state = 0  # 0=停机，1=等待编码器，2=已使能；负数表示等待回传
        self.el_power_state = 0
        # 功能状态初始全部关闭。
        self.visible_light_on = False
        self.infrared_on = False
        self.laser_on = False
        self.current_mode = "servo"  # 默认伺服模式，可切换到图像跟踪模式

        # 初始化串口相关变量
        self.serial_connection = None  # 串口连接对象
        self.is_connected = False  # 连接状态
        self.current_az_target = 0.0
        self.current_el_target = 0.0
        self.target_sync_valid = False
        self.current_az_speed_target = 0.0
        self.current_el_speed_target = 0.0
        self.last_confirmed_speed_target = None
        self.last_confirmed_control_mode = None
        self.last_confirmed_vbus = None
        self.last_confirmed_iq_target = None
        self.last_foc_fault_code = None
        self.last_foc_fault_code_fy = None
        self.last_ssi_frame_age_ms = None
        self.last_ssi_frame_age_ms_fy = None
        self.last_ssi_start_error_count = 0
        self.last_ssi_start_error_count_fy = 0
        self.last_ssi_rejected_count = 0
        self.last_ssi_rejected_count_fy = 0
        self.last_ssi_spi_error_count = 0
        self.last_ssi_spi_error_count_fy = 0
        self.last_rx_valid_frame_count = None
        self.last_rx_invalid_frame_count = None
        self.last_rx_dropped_frame_count = None
        self.last_rx_uart_error_count = None
        self._pending_by_axis = {}
        self._stop_pending = {}
        self._telemetry_power = [None, None]
        self._offline_axes = set()
        self._position_pending = False
        self._speed_command_sequence = 0
        self._last_speed_ack_sequence = 0
        self._pending_speed_target = None
        self._pending_speed_axis = None
        self._speed_command_comm_baseline = None
        self.experiment_status = {}
        self.electrical_calibration_status = {}
        self.adc_phase_current_status = {}
        self._last_calibration_result_key = None
        self.eso_status = {}
        self.lff_status = {}
        self.lff_order_results = {}
        self.lff_update_metadata = {}
        self.lff_table_values = {}
        self.lff_table_dc_current_a = np.nan
        self._pending_lff_order_keys = set()
        self._pending_lff_table_bins = set()
        self._last_auto_lff_order_update = 0
        self.experiment_results = {}
        self._pending_experiment_result_orders = set()
        self._last_sweep_start_order = 1
        self._last_sweep_end_order = 1
        self._last_experiment_status_key = None
        self._last_eso_status_key = None
        self._last_lff_status_key = None
        self._experiment_poll_counter = 0
        self.current_az_actual = 0.0
        self.current_el_actual = 0.0
        self.last_az_speed_deg_s = None
        self.last_el_speed_deg_s = None
        self._recent_speed_samples = []
        self.last_q_current_a = None
        self.last_d_current_a = None
        self.last_el_q_current_a = None
        self.last_el_d_current_a = None
        self.manual_step_size = self.input_manual_speed.value()
        self.pid_cache = {}
        self.init_pid_cache_defaults()

        # 初始化绘图组件。
        self.setup_pyqtgraph_plot()

        # 连接所有按钮的信号
        self.connect_all_buttons()
        self.btn_sync_target.setEnabled(False)
        # 添加定时器读取串口数据
        self.serial_timer = QTimer()
        self.serial_timer.timeout.connect(self.read_serial_data)
        self._capture = None
        self._last_health_time = None
        self._link_stale = False
        self.heartbeat_timer = QTimer(self)
        self.heartbeat_timer.timeout.connect(self.send_heartbeat)
        self.heartbeat_timer.setInterval(250)
        self.serial_timer.start(20)  # 每20ms调用一次串口读取函数
        self.experiment_query_timer = QTimer(self)
        self.experiment_query_timer.setInterval(100)
        self.experiment_query_timer.timeout.connect(self.poll_experiment_status)
        self.experiment_query_timer.start()
        self.setup_main_window_styles()

        # 配置日志文本框
        self.setup_log_text()

        # 初始化开关机按钮样式
        self.update_power_button_styles()

        # 初始化串口列表
        self.refresh_ports()

        # 初始化日志
        self.log_message("系统初始化完成...")
        self.update_all_mode_buttons_status()
        # 初始化功能按钮状态样式
        self.update_feature_buttons()

    def init_pid_cache_defaults(self):
        defaults = {
            0x00: (1.0, 35.0, 0.0),
            0x03: (1.0, 35.0, 0.0),
            0x01: (0.6, 0.35, 0.0),
            0x02: (0.25, 0.0, 0.0),
        }
        for mode_code in (0x02, 0x03):
            for axis_code in (0x00, 0x01):
                for loop_code, params in defaults.items():
                    if loop_code == 0x01:
                        params = (1.0, 0.7, 0.0) if axis_code == 0 else (0.3, 0.5, 0.0)
                    if mode_code == 0x03 and loop_code == 0x02:
                        params = (0.10, 0.0, 0.0)
                    self.pid_cache[(mode_code, axis_code, loop_code)] = params

    def get_pid_cache(self, mode_code, axis_code, loop_code):
        return self.pid_cache.get((mode_code, axis_code, loop_code))

    def update_pid_cache(self, mode_code, axis_code, loop_code, params):
        if axis_code not in (0x00, 0x01):
            return
        self.pid_cache[(mode_code, axis_code, loop_code)] = tuple(params)

    def request_pid_params(self, mode_code, axis_code, loop_code=0xFF):
        if not self.is_connected or axis_code not in (0x00, 0x01):
            return False

        data = bytearray([0xA5, 0x5A, 0x05, 0x10, mode_code, axis_code, loop_code])
        data.append(sum(data[2:]) & 0xFF)
        data.extend(b'\x0D\x0A')
        return self.send_serial_data(data)

    def request_target_angles(self):
        """读取控制器当前保存的双轴目标。"""
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False

        data = bytearray([0xA5, 0x5A, 0x05, 0x13])
        data.append(sum(data[2:]) & 0xFF)
        data.extend(b'\x0D\x0A')
        if self.send_serial_data(data):
            self.log_message("已请求下位机期望角度")
            return True
        return False

    def request_electrical_calibration_status(self, manual=False):
        """查询双轴电角度标定状态。"""
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(
            build_electrical_calibration_query_frame(),
            log_success=manual,
        )
        if sent and manual:
            self.log_message("已请求双轴电角度标定状态")
        return sent

    def request_adc_phase_current(self, axis, manual=False):
        """查询指定轴的g_adc_current三相处理值。"""
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        try:
            frame = build_adc_phase_current_query_frame(axis)
        except ValueError as exc:
            self.log_message(str(exc))
            return False
        sent = self.send_serial_data(frame, log_success=manual)
        if sent and manual:
            axis_name = "SP" if int(axis) == 0x00 else "FY"
            self.log_message(f"已请求{axis_name}三相ADC电流")
        return sent

    def send_adc_current_offset_calibration(self, axis):
        """停止所选轴并让下位机重新采集电流零点。"""
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        try:
            frame = build_adc_current_offset_calibration_frame(axis)
        except ValueError as exc:
            self.log_message(str(exc))
            return False
        if not self.send_serial_data(frame, log_success=False):
            return False
        axis_name = "SP" if int(axis) == 0x00 else "FY"
        self.log_message(
            f"已请求{axis_name}停止并重新校准电流零点，请等待三相电流状态刷新"
        )
        return True

    def send_electrical_calibration_command(self, action, axis, value=0.0):
        """发送标定动作并等待0x21状态回报。"""
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        try:
            frame = build_electrical_calibration_command(action, axis, value)
        except ValueError as exc:
            self.log_message(f"电角度标定参数错误: {exc}")
            return False
        if not self.send_serial_data(frame, log_success=False):
            return False
        axis_name = "SP" if int(axis) == 0x00 else "FY"
        action_name = ELECTRICAL_CALIBRATION_ACTION_NAMES.get(int(action), "未知动作")
        if int(action) == ELECTRICAL_CALIBRATION_ACTION_START:
            detail = f"，Id={float(value):.3f} A，Iq固定为0"
        elif int(action) == ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET:
            detail = f"，偏置={float(value):.4f}°"
        else:
            detail = ""
        self.log_message(f"已发送{axis_name} {action_name}{detail}")
        return True

    def request_experiment_status(self, manual=False):
        """查询下位机当前实验模式和扫频状态。"""
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(
            build_experiment_query_frame(), log_success=manual
        )
        if sent and manual:
            self.log_message("已请求下位机实验状态")
        return sent

    def request_eso_status(self, manual=False):
        """查询下位机ESO运行参数和内部状态。"""
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(
            build_eso_query_frame(), log_success=manual
        )
        if sent and manual:
            self.log_message("已请求下位机ESO状态")
        return sent

    def request_lff_status(self, manual=False):
        """查询下位机学习前馈采集、筛选和学习表状态。"""
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(
            build_lff_query_frame(), log_success=manual
        )
        if sent and manual:
            self.log_message("已请求下位机学习前馈状态")
        return sent

    def request_lff_order_diagnostic(self, order):
        """读取一个机械阶次的相关度、残余系数和已学习系数。"""
        if not self.is_connected:
            return False
        try:
            frame = build_lff_order_query_frame(order)
        except (TypeError, ValueError) as exc:
            self.log_message(f"学习逐阶查询参数无效: {exc}")
            return False
        return self.send_serial_data(frame, log_success=False)

    def query_lff_order_diagnostics(self, manual=False):
        """批量读取0~40阶学习诊断，结果按学习更新次数分组保存。"""
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        self._pending_lff_order_keys = set(range(41))
        for index, order in enumerate(range(41)):
            QTimer.singleShot(
                index * 45,
                lambda order_value=order: self.request_lff_order_diagnostic(
                    order_value
                ),
            )
        QTimer.singleShot(41 * 45 + 800, self.finish_lff_order_query)
        if manual:
            self.log_message("正在读取0~40阶学习诊断")
        return True

    def finish_lff_order_query(self):
        if self._pending_lff_order_keys:
            missing = ",".join(
                str(order) for order in sorted(self._pending_lff_order_keys)
            )
            self.log_message(f"学习逐阶诊断缺少阶次: {missing}")

    def request_lff_table_chunk(self, start_bin):
        """读取16个连续位置槽的零均值交流学习表。"""
        if not self.is_connected:
            return False
        try:
            frame = build_lff_table_query_frame(start_bin)
        except (TypeError, ValueError) as exc:
            self.log_message(f"学习表查询参数无效: {exc}")
            return False
        return self.send_serial_data(frame, log_success=False)

    def query_lff_table(self, manual=False):
        """读取完整720槽学习交流表，不改变下位机学习状态。"""
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        starts = list(range(0, 720, 16))
        self.lff_table_values.clear()
        self._pending_lff_table_bins = set(starts)
        for index, start_bin in enumerate(starts):
            QTimer.singleShot(
                index * 45,
                lambda start_value=start_bin: self.request_lff_table_chunk(
                    start_value
                ),
            )
        QTimer.singleShot(len(starts) * 45 + 800, self.finish_lff_table_query)
        if manual:
            self.log_message("正在读取720槽零均值学习表")
        return True

    def finish_lff_table_query(self):
        if self._pending_lff_table_bins:
            self.log_message(
                f"学习表读取不完整，缺少{len(self._pending_lff_table_bins)}个分块"
            )

    def export_lff_order_diagnostics(self):
        """导出每次学习更新对应的0~40阶诊断长表。"""
        if not self.lff_order_results:
            self.log_message("没有逐阶诊断数据，请先点击“查询逐阶诊断”")
            return
        from PyQt5.QtWidgets import QFileDialog
        import csv

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename, _ = QFileDialog.getSaveFileName(
            self,
            "导出学习逐阶诊断",
            f"学习前馈逐阶诊断_{timestamp}.csv",
            "CSV 表格 (*.csv);;所有文件 (*)",
        )
        if not filename:
            return
        if not filename.lower().endswith(".csv"):
            filename += ".csv"

        headers = (
            "学习更新次数", "学习策略", "训练扰动使能", "训练扰动幅值(A)",
            "随机种子", "阶次", "被选择", "rho",
            "残余Cos电流(A)", "残余Sin电流(A)", "残余幅值(A)",
            "已学习Cos电流(A)", "已学习Sin电流(A)", "已学习幅值(A)",
        )
        with open(filename, "w", newline="", encoding="utf-8-sig") as file:
            writer = csv.writer(file)
            writer.writerow(headers)
            for update_count in sorted(self.lff_order_results):
                metadata = self.lff_update_metadata.get(update_count, {})
                for order in sorted(self.lff_order_results[update_count]):
                    result = self.lff_order_results[update_count][order]
                    residual_magnitude = np.hypot(
                        result["residual_cos_current_a"],
                        result["residual_sin_current_a"],
                    )
                    learned_magnitude = np.hypot(
                        result["learned_cos_current_a"],
                        result["learned_sin_current_a"],
                    )
                    writer.writerow((
                        update_count,
                        result["learning_mode"],
                        int(metadata.get("training_noise_enabled", False)),
                        metadata.get("training_noise_amplitude_a", ""),
                        metadata.get("training_noise_seed", ""),
                        order,
                        int(result["selected"]),
                        result["rho"],
                        result["residual_cos_current_a"],
                        result["residual_sin_current_a"],
                        residual_magnitude,
                        result["learned_cos_current_a"],
                        result["learned_sin_current_a"],
                        learned_magnitude,
                    ))
        self.log_message(f"学习逐阶诊断已导出: {filename}")

    def export_lff_table(self):
        """导出冻结后的0阶标量、零均值交流表和合成学习前馈。"""
        if len(self.lff_table_values) != 720:
            self.log_message("学习表尚未完整读取，请先点击“读取学习表”")
            return
        from PyQt5.QtWidgets import QFileDialog
        import csv

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename, _ = QFileDialog.getSaveFileName(
            self,
            "导出学习前馈位置表",
            f"学习前馈位置表_{timestamp}.csv",
            "CSV 表格 (*.csv);;所有文件 (*)",
        )
        if not filename:
            return
        if not filename.lower().endswith(".csv"):
            filename += ".csv"

        dc_current_a = float(self.lff_table_dc_current_a)
        with open(filename, "w", newline="", encoding="utf-8-sig") as file:
            writer = csv.writer(file)
            writer.writerow((
                "位置槽", "机械角中心(°)", "0阶平均负载电流(A)",
                "零均值位置交流电流(A)", "合成学习前馈电流(A)",
            ))
            for bin_index in range(720):
                ac_current_a = self.lff_table_values[bin_index]
                writer.writerow((
                    bin_index,
                    (bin_index + 0.5) * 360.0 / 720.0,
                    dc_current_a,
                    ac_current_a,
                    dc_current_a + ac_current_a,
                ))
        self.log_message(f"学习前馈位置表已导出: {filename}")

    def poll_experiment_status(self):
        """面板打开时以10 Hz读取ESO，实验和学习状态保持2 Hz刷新。"""
        if (self.is_connected and self.experiment_dialog and
                self.experiment_dialog.isVisible()):
            self._experiment_poll_counter += 1
            self.request_eso_status(manual=False)
            if self._experiment_poll_counter % 5 == 0:
                self.request_experiment_status(manual=False)
                self.request_lff_status(manual=False)

    def request_experiment_result(self, order):
        """向下位机查询指定机械阶次的扫频结果。"""
        if not self.is_connected:
            return False
        try:
            frame = build_sweep_result_query_frame(order)
        except (TypeError, ValueError) as exc:
            self.log_message(f"扫频结果查询参数无效: {exc}")
            return False
        return self.send_serial_data(frame, log_success=False)

    def query_experiment_results(self):
        """按配置阶次依次读取结果，避免连续帧挤占串口。"""
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False

        if self.experiment_dialog:
            config = self.experiment_dialog.experiment_config()
            start_order = config["start_order"]
            end_order = config["end_order"]
        else:
            start_order = self._last_sweep_start_order
            end_order = self._last_sweep_end_order

        completed_count = int(
            self.experiment_status.get("completed_order_count", 0)
        )
        if completed_count > 0:
            end_order = min(end_order, start_order + completed_count - 1)

        orders = list(range(start_order, end_order + 1))
        if not orders:
            self.log_message("没有可查询的扫频阶次")
            return False

        self.experiment_results.clear()
        self._pending_experiment_result_orders = set(orders)
        if self.experiment_dialog:
            self.experiment_dialog.clear_result_table()

        for index, order in enumerate(orders):
            QTimer.singleShot(
                index * 80,
                lambda order_value=order: self.request_experiment_result(
                    order_value
                ),
            )
        QTimer.singleShot(
            len(orders) * 80 + 1000,
            self.finish_experiment_result_query,
        )
        self.log_message(
            f"正在查询扫频结果: 阶次{start_order}~{end_order}，共{len(orders)}阶"
        )
        return True

    def finish_experiment_result_query(self):
        """报告批量查询是否有缺失回复。"""
        if self._pending_experiment_result_orders:
            missing_text = ",".join(
                str(order)
                for order in sorted(self._pending_experiment_result_orders)
            )
            self.log_message(
                f"扫频结果查询未完成，缺少阶次: {missing_text}；请确认已烧录新固件"
            )

    def clear_local_experiment_results(self):
        """清空上位机缓存，不向下位机发送结果清除命令。"""
        self.experiment_results.clear()
        self._pending_experiment_result_orders.clear()
        if self.experiment_dialog:
            self.experiment_dialog.clear_result_table()
        self.log_message("已清空上位机扫频结果显示，下位机结果仍保留")

    def export_experiment_results(self):
        """将已经查询到的逐阶系数导出为CSV。"""
        if not self.experiment_results:
            self.log_message("没有可导出的扫频结果，请先点击查询全部结果")
            return
        from PyQt5.QtWidgets import QFileDialog
        import csv

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename, _ = QFileDialog.getSaveFileName(
            self,
            "导出固定前馈扫频结果",
            f"固定前馈扫频结果_{timestamp}.csv",
            "CSV 表格 (*.csv);;所有文件 (*)",
        )
        if not filename:
            return
        if not filename.lower().endswith(".csv"):
            filename += ".csv"

        headers = (
            "阶次", "结果有效", "基线余弦系数(RPM)", "基线正弦系数(RPM)",
            "响应余弦系数(RPM/A)", "响应正弦系数(RPM/A)",
            "响应幅值(RPM/A)", "建议余弦前馈电流(A)",
            "建议正弦前馈电流(A)", "建议单阶前馈幅值(A)",
        )
        with open(filename, "w", newline="", encoding="utf-8-sig") as file:
            writer = csv.writer(file)
            writer.writerow(headers)
            for order in sorted(self.experiment_results):
                result = self.experiment_results[order]
                writer.writerow((
                    order,
                    1 if result["valid"] else 0,
                    result["baseline_cos_rpm"],
                    result["baseline_sin_rpm"],
                    result["response_cos_rpm_per_a"],
                    result["response_sin_rpm_per_a"],
                    result["response_magnitude_rpm_per_a"],
                    result["recommended_cos_current_a"],
                    result["recommended_sin_current_a"],
                    result["recommended_magnitude_a"],
                ))
        self.log_message(f"扫频结果已导出: {filename}")

    def _experiment_config_from_dialog(self):
        if not self.experiment_dialog:
            raise ValueError("实验控制面板尚未打开")
        return self.experiment_dialog.experiment_config()

    def _send_experiment_config(self, flags=0, mode_override=None,
                                action_text="应用实验配置"):
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        try:
            config = self._experiment_config_from_dialog()
            if mode_override is not None:
                config["mode"] = int(mode_override)
            send_flags = int(flags)
            if (config["noise_enabled"] and config["mode"] in (4, 5)):
                send_flags |= 0x10
            configured_injection_a = (
                config["injection_a"] if config["mode"] == 6
                else config["noise_amplitude_a"]
            )
            frame = build_experiment_config_frame(
                config["mode"], send_flags, config["learning_mode"],
                config["start_order"], config["end_order"],
                configured_injection_a, config["noise_seed"],
            )
        except (TypeError, ValueError) as exc:
            self.log_message(f"实验配置无效: {exc}")
            return False

        if not self.send_serial_data(frame, log_success=False):
            return False
        self._last_sweep_start_order = config["start_order"]
        self._last_sweep_end_order = config["end_order"]
        self.log_message(
            f"{action_text}: 模式={config['mode']}({EXPERIMENT_MODE_NAMES.get(config['mode'], '未知')}), "
            f"学习策略={config['learning_mode']}, "
            f"阶次={config['start_order']}~{config['end_order']}, "
            f"扫频注入={config['injection_a']:.3f} A, "
            f"训练扰动={'开' if config['noise_enabled'] else '关'}"
            f"±{config['noise_amplitude_a']:.3f} A, "
            f"种子={config['noise_seed']}, flags=0x{send_flags:02X}"
        )
        QTimer.singleShot(120, lambda: self.request_experiment_status(manual=False))
        return True

    def apply_experiment_config(self):
        """应用模式和参数，但不启动扫频注入。"""
        try:
            mode = self._experiment_config_from_dialog()["mode"]
        except ValueError as exc:
            self.log_message(str(exc))
            return
        if mode in (1, 3, 4, 5):
            if not self.apply_eso_config():
                return
            QTimer.singleShot(
                120,
                lambda: self._send_experiment_config(
                    flags=0x00, action_text="已应用实验配置"
                ),
            )
            return
        self._send_experiment_config(flags=0x00, action_text="已应用实验配置")

    def _eso_config_from_dialog(self):
        if not self.experiment_dialog:
            raise ValueError("实验控制面板尚未打开")
        return self.experiment_dialog.eso_config()

    def _send_eso_config(self, action_text):
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        try:
            config = self._eso_config_from_dialog()
            frame = build_eso_config_frame(
                config["bandwidth_rad_s"],
                config["compensation_gain"],
                config["current_limit_a"],
            )
        except (TypeError, ValueError) as exc:
            self.log_message(f"ESO配置无效: {exc}")
            return False
        if not self.send_serial_data(frame, log_success=False):
            return False
        self.log_message(
            f"{action_text}: 带宽={config['bandwidth_rad_s']:.1f} rad/s, "
            f"增益={config['compensation_gain']:.2f}, "
            f"独立限幅={config['current_limit_a']:.2f} A"
        )
        QTimer.singleShot(100, lambda: self.request_eso_status(manual=False))
        return True

    def apply_eso_config(self):
        """应用保守ESO参数；下位机会同时复位观测器状态。"""
        return self._send_eso_config("已应用ESO参数并复位状态")

    def reset_eso_state(self):
        """保持界面参数不变，重新发送并复位下位机ESO状态。"""
        return self._send_eso_config("已请求复位ESO状态")

    def reset_experiment_sweep(self):
        """停止扫频并请求下位机清空全部扫频结果。"""
        self.clear_local_experiment_results()
        self._send_experiment_config(flags=0x08, action_text="已请求清空扫频结果")

    def clear_learning_table(self):
        """暂停学习并清空下位机RAM中的学习表和全部学习统计。"""
        active_mode = self.experiment_status.get("active_mode")
        if active_mode not in EXPERIMENT_MODE_NAMES:
            try:
                active_mode = self._experiment_config_from_dialog()["mode"]
            except ValueError as exc:
                self.log_message(str(exc))
                return
        if self._send_experiment_config(
                flags=0x02, mode_override=active_mode,
                action_text="已请求清空学习表"):
            self.lff_status = {}
            QTimer.singleShot(150, lambda: self.request_lff_status(False))

    def start_learning_feedforward(self):
        """检查模式、功率级和连续速度窗口后开始或继续逐圈学习。"""
        try:
            config = self._experiment_config_from_dialog()
        except ValueError as exc:
            self.log_message(str(exc))
            return
        if config["mode"] not in (4, 5):
            self.log_message("错误: 学习前馈只能在实验模式4或5中启动")
            return
        active_mode = self.experiment_status.get("active_mode")
        if active_mode != config["mode"]:
            self.log_message(
                "错误: 当前下位机模式与界面选择不一致，请先点击“应用配置”"
            )
            return
        if self.az_power_state != 2:
            self.log_message("错误: 方位轴尚未使能，禁止启动学习")
            return
        speed_statistics = self.recent_speed_statistics()
        if speed_statistics is None:
            self.log_message("错误: 需要先连续接收至少1秒速度遥测，再启动学习")
            return
        # if (abs(speed_statistics["mean"] - 6.0) > 0.25 or
        #         speed_statistics["minimum"] < 4.5 or
        #         speed_statistics["maximum"] > 7.5):
        #     self.log_message(
        #         "错误: 近2秒速度不满足学习条件："
        #         f"均值={speed_statistics['mean']:.3f} RPM，"
        #         f"范围={speed_statistics['minimum']:.3f}~"
        #         f"{speed_statistics['maximum']:.3f} RPM；"
        #         "要求均值4.75~5.25 RPM且所有样本位于3.5~6.5 RPM"
        #     )
        #     return
        if self.last_foc_fault_code not in (None, 0):
            self.log_message(
                f"错误: 控制器故障码为{self.last_foc_fault_code}，禁止启动学习"
            )
            return
        self.log_message(
            "学习启动检查通过："
            f"近2秒均值={speed_statistics['mean']:.3f} RPM，"
            f"标准差={speed_statistics['standard_deviation']:.3f} RPM"
        )
        if self._send_experiment_config(
                flags=0x01, mode_override=active_mode,
                action_text="已开始/继续学习前馈"):
            QTimer.singleShot(150, lambda: self.request_lff_status(False))

    def pause_learning_feedforward(self):
        """停止采集新圈，保留已经发布的学习表并继续输出。"""
        active_mode = self.experiment_status.get("active_mode")
        if active_mode not in EXPERIMENT_MODE_NAMES:
            try:
                active_mode = self._experiment_config_from_dialog()["mode"]
            except ValueError as exc:
                self.log_message(str(exc))
                return
        if self._send_experiment_config(
                flags=0x00, mode_override=active_mode,
                action_text="已暂停学习并保留学习表"):
            QTimer.singleShot(150, lambda: self.request_lff_status(False))

    def learning_is_running(self):
        """返回下位机是否正在采集学习前馈数据。"""
        return bool(
            self.lff_status.get(
                "learning_active",
                self.experiment_status.get("learning_active", False),
            )
        )

    def start_experiment_sweep(self):
        """用连续速度窗口检查基线，再启动固定前馈扫频。"""
        try:
            config = self._experiment_config_from_dialog()
        except ValueError as exc:
            self.log_message(str(exc))
            return
        if config["mode"] != 6:
            self.log_message("错误: 启动扫频前请把实验模式选择为6")
            return
        if self.az_power_state != 2:
            self.log_message("错误: 方位轴尚未使能，禁止启动扫频")
            return
        speed_statistics = self.recent_speed_statistics()
        if speed_statistics is None:
            self.log_message("错误: 需要先连续接收至少1秒速度遥测，再启动扫频")
            return
        if (abs(speed_statistics["mean"] - 5.0) > 0.25 or
                speed_statistics["minimum"] < 3.5 or
                speed_statistics["maximum"] > 6.5):
            self.log_message(
                "错误: 近2秒速度不满足扫频条件："
                f"均值={speed_statistics['mean']:.3f} RPM，"
                f"范围={speed_statistics['minimum']:.3f}~"
                f"{speed_statistics['maximum']:.3f} RPM；"
                "要求均值4.75~5.25 RPM且所有样本位于3.5~6.5 RPM"
            )
            return
        if self.last_foc_fault_code not in (None, 0):
            self.log_message(
                f"错误: 控制器故障码为{self.last_foc_fault_code}，禁止启动扫频"
            )
            return

        self.log_message(
            "扫频启动检查通过："
            f"近2秒均值={speed_statistics['mean']:.3f} RPM，"
            f"标准差={speed_statistics['standard_deviation']:.3f} RPM"
        )
        if self._send_experiment_config(
                flags=0x04, action_text="已启动固定前馈扫频"):
            self.experiment_results.clear()
            self._pending_experiment_result_orders.clear()
            if self.experiment_dialog:
                self.experiment_dialog.clear_result_table()

    def recent_speed_statistics(self, window_seconds=2.0):
        """返回最近连续速度窗口；样本太少或时间跨度不足时返回空。"""
        if not self._recent_speed_samples:
            return None
        latest_time = self._recent_speed_samples[-1][0]
        cutoff_time = latest_time - float(window_seconds)
        samples = [
            (timestamp_value, speed_rpm)
            for timestamp_value, speed_rpm in self._recent_speed_samples
            if timestamp_value >= cutoff_time and np.isfinite(speed_rpm)
        ]
        if len(samples) < 8 or (samples[-1][0] - samples[0][0]) < 1.0:
            return None
        values = np.asarray([sample[1] for sample in samples], dtype=float)
        return {
            "mean": float(np.mean(values)),
            "minimum": float(np.min(values)),
            "maximum": float(np.max(values)),
            "standard_deviation": float(np.std(values)),
            "sample_count": int(values.size),
        }

    def record_recent_speed_sample(self, speed_deg_s):
        """保存独立于绘图抽样的速度窗口，供实验启动安全检查使用。"""
        speed_rpm = float(speed_deg_s) / 6.0
        timestamp_value = time.monotonic()
        self._recent_speed_samples.append((timestamp_value, speed_rpm))
        cutoff_time = timestamp_value - 3.0
        self._recent_speed_samples = [
            sample for sample in self._recent_speed_samples
            if sample[0] >= cutoff_time
        ]

    def stop_experiment_sweep(self):
        """立即撤销扫频使能，保留当前实验模式和已有结果。"""
        active_mode = self.experiment_status.get("active_mode", 6)
        self._send_experiment_config(
            flags=0x00, mode_override=active_mode, action_text="已停止扫频注入"
        )

    def experiment_sweep_is_running(self):
        return (
            self.experiment_status.get("active_mode") == 6 and
            self.experiment_status.get("sweep_state") in (1, 2, 3, 4) and
            not self.experiment_status.get("sweep_complete", False)
        )

    def return_experiment_baseline(self):
        """停止扫频并切回不叠加实验补偿的基线模式。"""
        if self._send_experiment_config(
                flags=0x00, mode_override=0, action_text="已请求返回基线模式"):
            if self.experiment_dialog:
                index = self.experiment_dialog.mode_combo.findData(0)
                self.experiment_dialog.mode_combo.setCurrentIndex(index)

    def handle_experiment_report_frame(self, frame):
        """解析0x05/0x16实验状态，并只在状态变化时写日志。"""
        try:
            status = parse_experiment_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        self.experiment_status = status
        if self.experiment_dialog:
            self.experiment_dialog.update_status(status)

        status_key = (
            status["active_mode"], status["requested_mode"],
            status["sweep_state"], status["active_order"],
            status["sweep_complete"], status["completed_order_count"],
        )
        if status_key != self._last_experiment_status_key:
            self._last_experiment_status_key = status_key
            mode = status["active_mode"]
            state = status["sweep_state"]
            self.log_message(
                f"实验状态: 模式={mode}({EXPERIMENT_MODE_NAMES.get(mode, '未知')}), "
                f"扫频={state}({EXPERIMENT_SWEEP_STATE_NAMES.get(state, '未知')}), "
                f"阶次={status['active_order']}, "
                f"完成={int(status['sweep_complete'])}, "
                f"已完成阶数={status['completed_order_count']}"
            )
            if not status["runtime_enabled"]:
                self.log_message("警告: 当前固件已锁定基线，运行时实验模式不可用")
            if (status["sweep_complete"] and
                    status["completed_order_count"] > 0):
                QTimer.singleShot(150, self.query_experiment_results)
        return True

    def handle_eso_report_frame(self, frame):
        """解析0x05/0x1C ESO状态并更新实验面板和记录快照。"""
        try:
            status = parse_eso_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        self.eso_status = status
        if self.experiment_dialog:
            self.experiment_dialog.update_eso_status(status)

        status_key = (
            status["active_mode"], status["eso_active"],
            status["saturated"], status["config_accepted"],
        )
        if status_key != self._last_eso_status_key:
            self._last_eso_status_key = status_key
            if not status["config_accepted"]:
                self.log_message("警告: 下位机拒绝了ESO参数，请恢复安全范围")
            if status["saturated"]:
                self.log_message(
                    f"警告: ESO补偿已触及±{status['current_limit_a']:.2f} A独立限幅"
                )
            elif status["eso_active"]:
                self.log_message(
                    f"ESO运行中: 带宽={status['bandwidth_rad_s']:.1f} rad/s, "
                    f"增益={status['compensation_gain']:.2f}, "
                    f"限幅={status['current_limit_a']:.2f} A"
                )
        return True

    def handle_lff_report_frame(self, frame):
        """解析0x05/0x1D学习前馈状态并更新面板和CSV快照来源。"""
        try:
            status = parse_lff_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        previous = self.lff_status or {}
        self.lff_status = status
        if status["update_count"] > 0:
            self.lff_update_metadata[status["update_count"]] = dict(status)
        if self.experiment_dialog:
            self.experiment_dialog.update_lff_status(status)

        status_key = (
            status["active_mode"], status["learning_active"],
            status["learning_requested"], status["learning_mode"],
            status["update_count"], status["dropped_revolution_count"],
        )
        if status_key != self._last_lff_status_key:
            self._last_lff_status_key = status_key
            if (status["dropped_revolution_count"] >
                    previous.get("dropped_revolution_count", 0)):
                self.log_message(
                    "警告: 学习前馈后台处理未及时完成，"
                    f"累计丢弃{status['dropped_revolution_count']}圈"
                )
            if status["update_count"] > previous.get("update_count", 0):
                self.log_message(
                    f"学习表已更新#{status['update_count']}: "
                    f"总圈={status['revolution_count']}, "
                    f"有效圈={status['covered_revolution_count']}, "
                    f"选中阶次={status['selected_order_count']}/41, "
                    f"表峰值={status['table_peak_current_a']:.4f} A"
                )
                if status["update_count"] > self._last_auto_lff_order_update:
                    self._last_auto_lff_order_update = status["update_count"]
                    QTimer.singleShot(
                        120,
                        lambda: self.query_lff_order_diagnostics(manual=False),
                    )
            elif status["learning_active"] and not previous.get(
                    "learning_active", False):
                self.log_message(
                    f"学习前馈正在采集: 策略={status['learning_mode']}，"
                    "等待完整机械圈"
                )
        return True

    def handle_lff_order_report_frame(self, frame):
        """保存单阶学习诊断，并按学习表更新次数归档。"""
        try:
            result = parse_lff_order_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        update_count = result["update_count"]
        self.lff_order_results.setdefault(update_count, {})[
            result["order"]
        ] = result
        self._pending_lff_order_keys.discard(result["order"])
        if not self._pending_lff_order_keys:
            received = len(self.lff_order_results.get(update_count, {}))
            self.log_message(
                f"学习更新#{update_count}逐阶诊断读取完成: {received}/41阶"
            )
        return True

    def handle_lff_table_report_frame(self, frame):
        """合并一个学习交流表分块。"""
        try:
            result = parse_lff_table_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        start_bin = result["start_bin"]
        self.lff_table_dc_current_a = result["dc_current_a"]
        for offset, value in enumerate(result["ac_current_a"]):
            bin_index = start_bin + offset
            if bin_index < 720:
                self.lff_table_values[bin_index] = value
        start_bin = int(result["start_bin"])
        self._pending_lff_table_bins.discard(start_bin)
        if (not self._pending_lff_table_bins and
                len(self.lff_table_values) == 720):
            values = np.asarray(
                [self.lff_table_values[index] for index in range(720)],
                dtype=float,
            )
            self.log_message(
                "学习表读取完成: "
                f"DC={self.lff_table_dc_current_a:.4f} A，"
                f"AC均值={np.mean(values):.6f} A，"
                f"AC峰值={np.max(np.abs(values)):.4f} A"
            )
        return True

    def handle_sweep_result_report_frame(self, frame):
        """解析0x05/0x1A单阶结果并更新结果表格。"""
        try:
            result = parse_sweep_result_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        order = result["order"]
        self.experiment_results[order] = result
        self._pending_experiment_result_orders.discard(order)
        if self.experiment_dialog:
            self.experiment_dialog.update_sweep_result(result)

        if not self._pending_experiment_result_orders:
            valid_count = sum(
                1 for item in self.experiment_results.values()
                if item["valid"]
            )
            self.log_message(
                f"扫频结果查询完成: 收到{len(self.experiment_results)}阶，"
                f"其中{valid_count}阶有效"
            )
        return True

    def handle_pid_report_frame(self, frame):
        if len(frame) != 22:
            return False
        if frame[-2:] != b'\x0D\x0A':
            return False
        if (sum(frame[2:19]) & 0xFF) != frame[19]:
            return False

        mode_code = frame[4]
        axis_code = frame[5]
        if axis_code not in (0x00, 0x01):
            return False
        loop_code = frame[6]
        params = (
            struct.unpack('<f', frame[7:11])[0],
            struct.unpack('<f', frame[11:15])[0],
            struct.unpack('<f', frame[15:19])[0],
        )
        self.update_pid_cache(mode_code, axis_code, loop_code, params)

        if self.second_window and self.second_window.isVisible():
            self.second_window.apply_pid_report(mode_code, axis_code, loop_code, params)

        self.log_message(
            f"收到PID参数: mode=0x{mode_code:02X}, axis={axis_code}, "
            f"loop={loop_code}, P/I/D={params[0]:.6g}/{params[1]:.6g}/{params[2]:.6g}"
        )
        return True

    def handle_target_report_frame(self, frame):
        """把控制器回报的双轴目标更新到界面。"""
        if len(frame) != 16 or frame[-2:] != b'\x0D\x0A':
            return False
        if (sum(frame[2:13]) & 0xFF) != frame[13]:
            self.log_message("期望角度同步帧校验失败")
            return False

        valid_flags = frame[4]
        az_valid = bool(valid_flags & 0x01)
        el_valid = bool(valid_flags & 0x02)
        try:
            az_target = struct.unpack('<f', frame[5:9])[0]
            el_target = struct.unpack('<f', frame[9:13])[0]
        except struct.error:
            return False

        if not (np.isfinite(az_target) and np.isfinite(el_target)):
            self.log_message("期望角度同步帧包含无效数值")
            return False

        self.target_sync_valid = az_valid and el_valid
        if az_valid:
            self.current_az_target = az_target
            self.input_az_target.setPlaceholderText("")
            self.input_az_target.setText(f"{az_target:.3f}")
        else:
            self.input_az_target.clear()
            self.input_az_target.setPlaceholderText("等待方位有效目标")

        if el_valid:
            self.current_el_target = el_target
            self.input_el_target.setPlaceholderText("")
            self.input_el_target.setText(f"{el_target:.3f}")
        else:
            self.input_el_target.clear()
            self.input_el_target.setPlaceholderText("等待俯仰有效目标")

        valid_names = []
        if az_valid:
            valid_names.append(f"AZ={az_target:.3f}°")
        if el_valid:
            valid_names.append(f"EL={el_target:.3f}°")
        if valid_names:
            self.log_message("期望角度已同步: " + ", ".join(valid_names))
        else:
            self.log_message("下位机双轴期望角度均尚未有效，请先执行开机")
        return True

    def configure_dual_axis_ui(self):
        """启用双轴入口，并为速度指令增加轴选择。"""
        self.input_el_target.setEnabled(True)
        self.input_el_target.setToolTip(
            f"俯仰轴期望角度，沿增大方向软件限位 "
            f"{FY_SOFT_LIMIT_MIN_DEG:g}°→0°→{FY_SOFT_LIMIT_MAX_DEG:g}°"
        )
        self.start.setEnabled(True)
        self.off.setEnabled(True)
        self.start.setText("开机俯仰")
        self.off.setText("停机俯仰")

        self.speed_axis_combo = QComboBox(self.groupBox_setpoint)
        self.speed_axis_combo.setObjectName("speed_axis_combo")
        self.speed_axis_combo.addItem("方位", 0x00)
        self.speed_axis_combo.addItem("俯仰", 0x01)
        speed_editor = QWidget(self.groupBox_setpoint)
        speed_layout = QHBoxLayout(speed_editor)
        speed_layout.setContentsMargins(0, 0, 0, 0)
        speed_layout.setSpacing(6)
        self.gridLayout_2.removeWidget(self.input_speed_target)
        speed_layout.addWidget(self.speed_axis_combo)
        speed_layout.addWidget(self.input_speed_target, 1)
        self.gridLayout_2.addWidget(speed_editor, 1, 3)
        self.label_speed_target.setText("速度轴 / 目标(RPM)")

        self.sweep.setEnabled(True)
        self.sweep.setText("实验控制")
        self.sweep.setToolTip("打开位置域实验配置、扫频控制和状态监视面板")

        self.btn_electrical_calibration = QPushButton("电角度标定", self.groupBox_comm)
        self.btn_electrical_calibration.setObjectName("btn_electrical_calibration")
        self.btn_electrical_calibration.setToolTip(
            "打开SP/FY独立固定Ud标定、电角度偏置采集与运行时应用窗口"
        )

    def setup_video_stream(self):
        """配置RK3588视频地址、ROI框选和UDP控制。"""
        controls = QWidget(self.groupBox_video)
        layout = QHBoxLayout(controls)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)
        layout.addWidget(QLabel("RK3588 IP：", controls))

        self.video_url_input = QLineEdit(controls)
        self.video_url_input.setPlaceholderText(
            "例如 192.168.110.39"
        )
        self.video_url_input.setText("192.168.110.68")
        self.video_url_input.setToolTip(
            "输入运行yolov8_stream.py的RK3588 IP地址"
        )
        layout.addWidget(self.video_url_input, 1)

        self.video_stream_port = QSpinBox(controls)
        self.video_stream_port.setRange(1, 65535)
        self.video_stream_port.setValue(8080)
        self.video_stream_port.setToolTip("MJPEG视频端口")
        layout.addWidget(QLabel("视频端口", controls))
        layout.addWidget(self.video_stream_port)

        self.video_control_port = QSpinBox(controls)
        self.video_control_port.setRange(1, 65535)
        self.video_control_port.setValue(12345)
        self.video_control_port.setToolTip("ROI UDP控制端口")
        layout.addWidget(QLabel("控制端口", controls))
        layout.addWidget(self.video_control_port)

        self.btn_video_stream = QPushButton("连接视频", controls)
        self.btn_video_stream.clicked.connect(self.toggle_video_stream)
        layout.addWidget(self.btn_video_stream)

        self.btn_video_clear_roi = QPushButton("清除目标", controls)
        self.btn_video_clear_roi.clicked.connect(self.clear_video_roi)
        layout.addWidget(self.btn_video_clear_roi)

        old_video_frame = self.video_frame
        self.gridLayout_5.removeWidget(old_video_frame)
        self.video_frame = RoiVideoLabel(self.groupBox_video)
        self.video_frame.setObjectName("video_frame")
        self.video_frame.setMinimumSize(old_video_frame.minimumSize())
        self.video_frame.setAlignment(Qt.AlignCenter)
        self.video_frame.setText("未连接WiFi视频流")
        self.video_frame.setStyleSheet(old_video_frame.styleSheet())
        self.video_frame.roi_selected.connect(self.send_video_roi)
        self.gridLayout_5.addWidget(controls, 0, 0)
        self.gridLayout_5.addWidget(self.video_frame, 1, 0)
        old_video_frame.deleteLater()
        self.video_control_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.video_board_ip = None

    def toggle_video_stream(self):
        if self.video_worker and self.video_worker.isRunning():
            self.stop_video_stream()
        else:
            self.start_video_stream()

    def start_video_stream(self):
        board_ip = self.video_url_input.text().strip()
        if not board_ip:
            self.log_message("错误: 请先输入RK3588 IP地址")
            return False
        if "://" in board_ip:
            url = board_ip
            board_ip = board_ip.split("://", 1)[1].split("/", 1)[0].split(":", 1)[0]
        else:
            url = f"http://{board_ip}:{self.video_stream_port.value()}/stream.mjpg"
        try:
            socket.inet_aton(board_ip)
        except OSError:
            self.log_message("错误: RK3588 IP地址格式无效")
            return False
        if not self.stop_video_stream(update_label=False):
            return False
        self.latest_video_image = None
        self.video_board_ip = board_ip
        self.video_worker = VideoStreamWorker(url, self)
        self.video_worker.frame_ready.connect(self.show_video_frame)
        self.video_worker.status_changed.connect(self.update_video_status)
        worker = self.video_worker
        worker.finished.connect(lambda: self.video_worker_finished(worker))
        self.btn_video_stream.setText("断开视频")
        self.video_url_input.setEnabled(False)
        self.video_stream_port.setEnabled(False)
        self.video_control_port.setEnabled(False)
        self.video_worker.start()
        self.log_message(f"开始接收WiFi视频: {url}")
        return True

    def stop_video_stream(self, update_label=True):
        worker = self.video_worker
        if worker is not None:
            worker.stop()
            worker.wait(2500)
            if worker.isRunning():
                self.log_message("视频线程仍在等待网络读取超时")
                return False
            worker.deleteLater()
            self.video_worker = None
        self.btn_video_stream.setText("连接视频")
        self.video_url_input.setEnabled(True)
        self.video_stream_port.setEnabled(True)
        self.video_control_port.setEnabled(True)
        if update_label:
            self.latest_video_image = None
            self.video_frame.clear_image()
            self.video_frame.setText("WiFi视频已断开")
        return True

    def video_worker_finished(self, worker):
        if self.video_worker is worker:
            self.video_worker = None
            self.btn_video_stream.setText("连接视频")
            self.video_url_input.setEnabled(True)
            self.video_stream_port.setEnabled(True)
            self.video_control_port.setEnabled(True)

    def update_video_status(self, status):
        if self.latest_video_image is None:
            self.video_frame.clear_image()
            self.video_frame.setText(status)
        if "失败" in status or "中断" in status or "缺少" in status:
            self.log_message(status)

    def show_video_frame(self, image):
        self.latest_video_image = image
        self.video_frame.set_image(image)
        self.video_frame.setText("")

    def send_video_roi(self, roi):
        if not self.video_board_ip:
            self.log_message("错误: 请先连接RK3588视频")
            return
        message = "ROI,%d,%d,%d,%d" % tuple(int(value) for value in roi)
        try:
            target = (self.video_board_ip, self.video_control_port.value())
            self.video_control_socket.sendto(message.encode("ascii"), target)
            self.video_control_socket.sendto(message.encode("ascii"), target)
            self.log_message(f"已发送目标框: {roi}")
        except OSError as exc:
            self.log_message(f"目标框发送失败: {exc}")

    def clear_video_roi(self):
        self.video_frame.clear_selection()
        if not self.video_board_ip:
            return
        try:
            target = (self.video_board_ip, self.video_control_port.value())
            self.video_control_socket.sendto(b"CLEAR", target)
            self.video_control_socket.sendto(b"CLEAR", target)
            self.log_message("已清除RK3588跟踪目标")
        except OSError as exc:
            self.log_message(f"清除目标失败: {exc}")

    def setup_main_window_styles(self):
        """应用主窗口的统一视觉样式。"""
        self.setStyleSheet(BASE_WINDOW_STYLE + MAIN_WINDOW_STYLE)
        self.setMinimumSize(1240, 790)
        self.groupBox_telemetry.setMinimumSize(676, 620)

        primary_style = """
            background-color: #2e759d;
            border: 1px solid #4a9ac3;
            color: #f5f8fa;
        """
        for button in (self.btn_send_target, self.btn_sync_target, self.mianban2):
            button.setStyleSheet(primary_style)

        self.btn_connect.setStyleSheet("""
            background-color: #35414c;
            border: 1px solid #52616e;
            color: #f1f5f8;
        """)

    def configure_communication_panel(self):
        """让通信面板中的控制区和日志区保持均衡布局。"""
        panel = self.groupBox_comm

        # 串口控件和轴开关按钮放在左列，按钮成对等宽排列，避免文字互相遮挡。
        controls = QWidget(panel)
        controls.setObjectName("communication_controls")
        controls_layout = QVBoxLayout(controls)
        controls_layout.setContentsMargins(0, 0, 0, 0)
        controls_layout.setSpacing(6)

        port_row = QHBoxLayout()
        port_row.setContentsMargins(0, 0, 0, 0)
        port_row.setSpacing(8)
        port_row.addWidget(self.label_port)
        port_row.addWidget(self.combo_port, 1)
        port_row.addWidget(self.upget)
        controls_layout.addLayout(port_row)
        controls_layout.addWidget(self.btn_connect)

        power_grid = QGridLayout()
        power_grid.setContentsMargins(0, 0, 0, 0)
        power_grid.setHorizontalSpacing(8)
        power_grid.setVerticalSpacing(6)
        power_grid.addWidget(self.off_2, 0, 0)
        power_grid.addWidget(self.start_2, 0, 1)
        power_grid.addWidget(self.off, 1, 0)
        power_grid.addWidget(self.start, 1, 1)
        power_grid.setColumnStretch(0, 1)
        power_grid.setColumnStretch(1, 1)
        controls_layout.addLayout(power_grid)
        controls_layout.addWidget(self.btn_electrical_calibration)

        layout = QGridLayout(panel)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setHorizontalSpacing(8)
        layout.addWidget(controls, 0, 0)
        layout.addWidget(self.log_text, 0, 1)
        layout.setColumnMinimumWidth(0, 340)
        layout.setColumnMinimumWidth(1, 260)
        layout.setColumnStretch(1, 1)

        self.label_port.setMinimumWidth(44)
        self.combo_port.setMinimumWidth(160)
        self.combo_port.setMinimumContentsLength(12)
        self.upget.setMinimumWidth(84)
        self.log_text.setMinimumSize(260, 140)
        panel.setMinimumHeight(210)
        self._resize_communication_panel()

    def _resize_communication_panel(self):
        """保持通信面板与遥测面板对齐。"""
        panel_width = max(654, self.groupBox_telemetry.contentsRect().width())
        self.groupBox_comm.setGeometry(0, 395, panel_width, 210)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if hasattr(self, "groupBox_comm"):
            self._resize_communication_panel()
        if getattr(self, "latest_video_image", None) is not None:
            self.show_video_frame(self.latest_video_image)

    def set_manual_speed(self, value):
        """设置手动方向控制每次使用的角度步长。"""
        self.manual_step_size = float(value)
        if self.second_window:
            self.second_window.step_size = self.manual_step_size
        self.log_message(f"手动速度已设置为 {self.manual_step_size:g}°/次")

    def setup_log_text(self):
        """配置日志文本框的滚动和限制"""
        # 设置最大行数限制，防止日志过多占用内存
        self.log_text.document().setMaximumBlockCount(1000)  # 最多保留1000行日志

        # 设置垂直滚动条策略
        self.log_text.setVerticalScrollBarPolicy(Qt.ScrollBarAsNeeded)
        self.log_text.setHorizontalScrollBarPolicy(Qt.ScrollBarAsNeeded)

        # 启用自动换行
        self.log_text.setLineWrapMode(self.log_text.WidgetWidth)

    def update_all_mode_buttons_status(self):
        default_style = """
            background-color: #2e759d;
            color: #f5f8fa;
            font-weight: bold;
            border: 1px solid #4a9ac3;
        """
        active_style = """
            background-color: #23875f;
            color: #ffffff;
            font-weight: bold;
            border: 2px solid #48b987;
        """

        self.video.setStyleSheet(default_style)
        self.reset.setStyleSheet(default_style)
        self.sweep.setStyleSheet(default_style)

        if self.current_mode == "tracking":
            self.video.setStyleSheet(active_style)
            self.btn_send_target.setEnabled(False)
            self.btn_send_speed.setEnabled(False)
            # ✅ 修改：视觉模式允许打开手动面板
            self.mianban2.setEnabled(True)  # 改为 True

        elif self.current_mode == "servo":
            self.reset.setStyleSheet(active_style)
            self.btn_send_target.setEnabled(True)
            self.btn_send_speed.setEnabled(True)
            self.mianban2.setEnabled(True)

        mode_names = {"servo": "伺服控制模式", "tracking": "图像跟踪模式"}
        self.log_message(f"当前模式: {mode_names.get(self.current_mode, '未知模式')}")

    def setup_plot_controls(self):
        """添加图表数据选择、自动适配和导出控件。"""
        self.plot_data_type = "position"
        # 原始遥测数据始终按 °/s 保存；切换单位只影响显示和导出。
        self.speed_unit = "deg_s"
        self.plot_x_scale = 1.0
        self.plot_y_scale = 1.0

        toolbar = QWidget(self.groupBox_plot)
        toolbar_layout = QVBoxLayout(toolbar)
        toolbar_layout.setContentsMargins(4, 0, 4, 0)
        toolbar_layout.setSpacing(3)
        options_row = QHBoxLayout()
        options_row.setSpacing(6)
        view_row = QHBoxLayout()
        view_row.setSpacing(6)

        options_row.addWidget(QLabel("图表数据：", toolbar))
        self.plot_data_selector = QComboBox(toolbar)
        self.plot_data_selector.setObjectName("plot_data_selector")
        self.plot_data_selector.addItem("位置值", "position")
        self.plot_data_selector.addItem("速度值", "velocity")
        self.plot_data_selector.addItem("电流值", "current")
        self.plot_data_selector.setMinimumWidth(110)
        options_row.addWidget(self.plot_data_selector)

        options_row.addWidget(QLabel("速度单位：", toolbar))
        self.speed_unit_selector = QComboBox(toolbar)
        self.speed_unit_selector.setObjectName("speed_unit_selector")
        self.speed_unit_selector.addItem("°/s", "deg_s")
        self.speed_unit_selector.addItem("RPM", "rpm")
        self.speed_unit_selector.setMinimumWidth(78)
        self.speed_unit_selector.setEnabled(False)
        self.speed_unit_selector.setToolTip("仅影响速度图表与导出表格；原始遥测数据保持不变")
        options_row.addWidget(self.speed_unit_selector)

        self.plot_auto_fit_button = QPushButton("自动适配显示", toolbar)
        self.plot_auto_fit_button.setObjectName("plot_auto_fit_button")
        self.plot_auto_fit_button.setMinimumWidth(110)
        options_row.addWidget(self.plot_auto_fit_button)

        self.plot_export_button = QPushButton("导出表格", toolbar)
        self.plot_export_button.setObjectName("plot_export_button")
        self.plot_export_button.setMinimumWidth(86)
        options_row.addWidget(self.plot_export_button)
        options_row.addStretch(1)

        view_row.addWidget(QLabel("保留点数：", toolbar))
        self.plot_max_points_spinbox = QSpinBox(toolbar)
        self.plot_max_points_spinbox.setObjectName("plot_max_points_spinbox")
        self.plot_max_points_spinbox.setRange(100, 50000)
        self.plot_max_points_spinbox.setSingleStep(100)
        self.plot_max_points_spinbox.setValue(1000)
        self.plot_max_points_spinbox.setSuffix(" 条")
        self.plot_max_points_spinbox.setMinimumWidth(112)
        self.plot_max_points_spinbox.setToolTip("保留的最近遥测数据条数；数值越大，占用内存和刷新时间越多")
        view_row.addWidget(self.plot_max_points_spinbox)

        view_row.addWidget(QLabel("横轴缩放：", toolbar))
        self.plot_x_scale_spinbox = QDoubleSpinBox(toolbar)
        self.plot_x_scale_spinbox.setObjectName("plot_x_scale_spinbox")
        self.plot_x_scale_spinbox.setRange(0.1, 20.0)
        self.plot_x_scale_spinbox.setSingleStep(0.1)
        self.plot_x_scale_spinbox.setDecimals(1)
        self.plot_x_scale_spinbox.setValue(1.0)
        self.plot_x_scale_spinbox.setSuffix(" ×")
        self.plot_x_scale_spinbox.setMinimumWidth(78)
        self.plot_x_scale_spinbox.setToolTip("仅缩放横轴（时间轴）；数值越大，显示的时间范围越小")
        view_row.addWidget(self.plot_x_scale_spinbox)

        view_row.addWidget(QLabel("纵轴缩放：", toolbar))
        self.plot_y_scale_spinbox = QDoubleSpinBox(toolbar)
        self.plot_y_scale_spinbox.setObjectName("plot_y_scale_spinbox")
        self.plot_y_scale_spinbox.setRange(0.1, 20.0)
        self.plot_y_scale_spinbox.setSingleStep(0.1)
        self.plot_y_scale_spinbox.setDecimals(1)
        self.plot_y_scale_spinbox.setValue(1.0)
        self.plot_y_scale_spinbox.setSuffix(" ×")
        self.plot_y_scale_spinbox.setMinimumWidth(78)
        self.plot_y_scale_spinbox.setToolTip("仅缩放纵轴；数值越大，显示的数值范围越小")
        view_row.addWidget(self.plot_y_scale_spinbox)
        view_row.addStretch(1)

        toolbar_layout.addLayout(options_row)
        toolbar_layout.addLayout(view_row)

        self.plotLayout.insertWidget(0, toolbar)
        self.plot_data_selector.currentIndexChanged.connect(self.change_plot_data_type)
        self.speed_unit_selector.currentIndexChanged.connect(self.change_speed_unit)
        self.plot_max_points_spinbox.valueChanged.connect(self.set_max_points)
        self.plot_x_scale_spinbox.valueChanged.connect(self.change_x_axis_scale)
        self.plot_y_scale_spinbox.valueChanged.connect(self.change_y_axis_scale)
        self.plot_auto_fit_button.clicked.connect(self.auto_fit_plot)
        self.plot_export_button.clicked.connect(self.export_data)

    def change_plot_data_type(self, index):
        """按选中的遥测量重绘伺服曲线。"""
        data_type = self.plot_data_selector.itemData(index)
        if data_type not in {"position", "velocity", "current"}:
            return

        self.plot_data_type = data_type
        self.plot_follow_latest = False
        self.speed_unit_selector.setEnabled(data_type == "velocity")
        if not hasattr(self, "plot_widget"):
            return

        self.create_servo_curves()
        self.update_plot()
        self.auto_fit_plot()
        labels = {"position": "位置值", "velocity": "速度值", "current": "电流值"}
        self.log_message(f"图表数据切换为：{labels[data_type]}")

    def speed_unit_label(self):
        """返回当前用于显示和导出的速度单位。"""
        return "RPM" if getattr(self, "speed_unit", "deg_s") == "rpm" else "°/s"

    def speed_display_values(self, values):
        """将保存的 °/s 速度值转换为当前显示单位。"""
        speed_values = np.asarray(values, dtype=float)
        if getattr(self, "speed_unit", "deg_s") == "rpm":
            return speed_values / 6.0
        return speed_values

    def change_speed_unit(self, index):
        """切换 °/s 与 RPM，并重绘已有速度曲线。"""
        speed_unit = self.speed_unit_selector.itemData(index)
        if speed_unit not in {"deg_s", "rpm"}:
            return

        self.speed_unit = speed_unit
        if getattr(self, "plot_data_type", "position") != "velocity":
            return

        self.plot_follow_latest = False
        if hasattr(self, "plot_widget"):
            self.create_servo_curves()
            self.update_plot()
            self.auto_fit_plot()
        self.log_message(f"速度单位已切换为：{self.speed_unit_label()}")

    def set_max_points(self, value):
        """应用数据保留上限并删除更早的采样点。"""
        self.max_points = int(value)
        if hasattr(self, 'time_data'):
            self.trim_plot_data()
            self.update_plot()
        self.log_message(f"图表保留条数已设置为 {self.max_points} 条")

    def trim_plot_data(self):
        """删除超限数据时保持所有序列长度一致。"""
        series = (
            self.time_data, self.az_actual_data, self.el_actual_data,
            self.az_target_data, self.el_target_data,
            self.az_error_data, self.el_error_data,
            self.az_speed_data, self.el_speed_data,
            self.iq_current_data_sp, self.id_current_data_sp,
            self.iq_current_data_fy, self.id_current_data_fy,
            self.experiment_mode_data,
            self.iq_feedback_data, self.iq_fixed_ff_data,
            self.iq_learning_ff_data, self.iq_eso_raw_data,
            self.iq_eso_data, self.iq_composite_data,
            self.eso_bandwidth_data, self.eso_gain_data,
            self.eso_current_limit_data, self.eso_z1_data,
            self.eso_z2_data, self.eso_speed_error_data,
            self.eso_residual_torque_data, self.eso_saturated_data,
            self.eso_saturation_ratio_data,
            self.lff_learning_requested_data,
            self.lff_learning_active_data, self.lff_learning_mode_data,
            self.lff_revolution_count_data,
            self.lff_covered_revolution_count_data,
            self.lff_update_count_data,
            self.lff_dropped_revolution_count_data,
            self.lff_last_coverage_data, self.lff_rho_mean_data,
            self.lff_selected_order_count_data,
            self.lff_table_rms_current_data,
            self.lff_table_peak_current_data, self.lff_current_bin_data,
            self.lff_learning_frozen_data, self.lff_global_rho_data,
            self.lff_learning_dc_current_data,
            self.lff_learning_ac_current_data,
            self.lff_table_mean_current_data,
            self.lff_training_noise_current_data,
            self.lff_training_noise_amplitude_data,
            self.lff_training_noise_seed_data,
            self.lff_training_noise_enabled_data,
        )

        while len(self.time_data) > self.max_points:
            for values in series:
                if values:
                    values.pop(0)

    def _reset_axis_scale_controls(self):
        """把横轴和纵轴的独立缩放恢复为1倍。"""
        self.plot_x_scale = 1.0
        self.plot_y_scale = 1.0
        for control_name in ('plot_x_scale_spinbox', 'plot_y_scale_spinbox'):
            control = getattr(self, control_name, None)
            if control is not None:
                control.blockSignals(True)
                control.setValue(1.0)
                control.blockSignals(False)

    def _change_axis_scale(self, axis, new_scale):
        """只缩放指定坐标轴，并保持另一坐标轴范围不变。"""
        if not hasattr(self, 'plot_widget'):
            return

        attribute = 'plot_x_scale' if axis == 'x' else 'plot_y_scale'
        previous_scale = getattr(self, attribute, 1.0)
        new_scale = float(new_scale)
        if previous_scale <= 0 or new_scale <= 0 or np.isclose(previous_scale, new_scale):
            return

        view_box = self.plot_widget.getViewBox()
        x_range, y_range = view_box.viewRange()
        active_range = x_range if axis == 'x' else y_range
        current_span = max(active_range[1] - active_range[0], 1e-9)
        new_span = current_span * previous_scale / new_scale
        center = (active_range[0] + active_range[1]) / 2.0
        new_range = (center - new_span / 2.0, center + new_span / 2.0)

        if axis == 'x':
            self.plot_widget.setXRange(*new_range, padding=0)
            if getattr(self, 'plot_follow_latest', False):
                self.plot_fixed_x_span = new_span
        else:
            self.plot_widget.setYRange(*new_range, padding=0)
            if getattr(self, 'plot_follow_latest', False):
                self.plot_fixed_y_range = new_range

        view_box.enableAutoRange(x=False, y=False)
        setattr(self, attribute, new_scale)
        axis_name = '横轴' if axis == 'x' else '纵轴'
        self.log_message(f"{axis_name}缩放已设为 {new_scale:g}×")

    def change_x_axis_scale(self, value):
        """只调整横向时间轴。"""
        self._change_axis_scale('x', value)

    def change_y_axis_scale(self, value):
        """只调整纵轴。"""
        self._change_axis_scale('y', value)

    def apply_default_position_range(self):
        """新建位置图时使用固定的0到360度纵轴范围。"""
        if getattr(self, 'plot_data_type', 'position') != 'position':
            return
        view_box = self.plot_widget.getViewBox()
        view_box.enableAutoRange(y=False)
        self.plot_widget.setYRange(0, 360, padding=0)

    def auto_fit_plot(self):
        """自动适配一次，随后保持比例并跟随最新数据。"""
        try:
            if not self.time_data:
                self.log_message("暂无数据，无法自动适配图表")
                return

            view_box = self.plot_widget.getViewBox()
            view_box.autoRange(padding=0.08)
            x_range, y_range = view_box.viewRange()

            self.plot_fixed_x_span = max(x_range[1] - x_range[0], 1e-3)
            self.plot_fixed_y_range = tuple(y_range)
            self.plot_follow_latest = True
            self._reset_axis_scale_controls()

            # 自动适配后关闭 PyQtGraph 的持续缩放，后续仅平移横轴。
            view_box.enableAutoRange(x=False, y=False)
            self.log_message("图表比例已锁定，将持续跟随最新数据")
        except Exception as e:
            self.log_message(f"图表自动适配失败: {str(e)}")

    def follow_latest_plot_view(self):
        """保持已适配比例，同时向前移动时间窗口。"""
        if (not getattr(self, 'plot_follow_latest', False) or
                not self.time_data or
                self.plot_fixed_x_span is None or
                self.plot_fixed_y_range is None):
            return

        latest_time = self.time_data[-1]
        self.plot_widget.setXRange(
            latest_time - self.plot_fixed_x_span,
            latest_time,
            padding=0,
        )
        self.plot_widget.setYRange(
            self.plot_fixed_y_range[0],
            self.plot_fixed_y_range[1],
            padding=0,
        )

    def setup_pyqtgraph_plot(self):
        """设置并嵌入PyQtGraph绘图"""
        try:
            # 设置PyQtGraph的全局配置
            pg.setConfigOptions(antialias=True)
            pg.setConfigOption('background', '#14191e')
            pg.setConfigOption('foreground', '#c8d1da')

            # 创建绘图窗口
            self.plot_widget = pg.PlotWidget()
            self.plot_widget.setBackground('#14191e')
            self.plot_widget.showGrid(x=True, y=True, alpha=0.18)

            # 初始设置为伺服/跟踪模式的标签
            label_style = {'color': '#d4dce4', 'font-size': '11pt'}
            self.plot_widget.setLabel('left', '角度', units='°', **label_style)
            self.plot_widget.setLabel('bottom', '时间', units='s', **label_style)
            axis_font = QFont("Microsoft YaHei UI", 9)
            for axis_name in ('left', 'bottom'):
                axis = self.plot_widget.getAxis(axis_name)
                axis.setTickFont(axis_font)
                axis.setPen(pg.mkPen('#657481'))
                axis.setTextPen(pg.mkPen('#b8c3cd'))

            self.plot_widget.enableAutoRange()

            # 初始化曲线变量为 None
            self.line_az_target = None
            self.line_az_actual = None
            self.line_el_target = None
            self.line_el_actual = None
            self.line_az_error = None
            self.line_el_error = None
            self.line_az_speed = None
            self.line_el_speed = None
            self.line_iq_current_sp = None
            self.line_id_current_sp = None
            self.line_iq_current_fy = None
            self.line_id_current_fy = None

            # 添加右键菜单
            self.setup_context_menu()

            # 找到绘图容器并添加
            plot_container = getattr(self, 'widget', None)

            if plot_container:
                layout = QVBoxLayout()
                layout.setContentsMargins(5, 5, 5, 5)
                layout.addWidget(self.plot_widget)
                plot_container.setLayout(layout)
            else:
                self.log_message("警告: 未找到绘图容器控件")
                return

            # 初始化数据存储
            self.time_data = []
            self.az_target_data = []
            self.az_actual_data = []
            self.el_target_data = []
            self.el_actual_data = []
            self.az_error_data = []
            self.el_error_data = []
            self.az_speed_data = []
            self.el_speed_data = []
            self.iq_current_data_sp = []
            self.id_current_data_sp = []
            self.iq_current_data_fy = []
            self.id_current_data_fy = []
            self.experiment_mode_data = []
            self.iq_feedback_data = []
            self.iq_fixed_ff_data = []
            self.iq_learning_ff_data = []
            self.iq_eso_raw_data = []
            self.iq_eso_data = []
            self.iq_composite_data = []
            self.eso_bandwidth_data = []
            self.eso_gain_data = []
            self.eso_current_limit_data = []
            self.eso_z1_data = []
            self.eso_z2_data = []
            self.eso_speed_error_data = []
            self.eso_residual_torque_data = []
            self.eso_saturated_data = []
            self.eso_saturation_ratio_data = []
            self.lff_learning_requested_data = []
            self.lff_learning_active_data = []
            self.lff_learning_mode_data = []
            self.lff_revolution_count_data = []
            self.lff_covered_revolution_count_data = []
            self.lff_update_count_data = []
            self.lff_dropped_revolution_count_data = []
            self.lff_last_coverage_data = []
            self.lff_rho_mean_data = []
            self.lff_selected_order_count_data = []
            self.lff_table_rms_current_data = []
            self.lff_table_peak_current_data = []
            self.lff_current_bin_data = []
            self.lff_learning_frozen_data = []
            self.lff_global_rho_data = []
            self.lff_learning_dc_current_data = []
            self.lff_learning_ac_current_data = []
            self.lff_table_mean_current_data = []
            self.lff_training_noise_current_data = []
            self.lff_training_noise_amplitude_data = []
            self.lff_training_noise_seed_data = []
            self.lff_training_noise_enabled_data = []
            self._telemetry_start_time = None
            self._last_telemetry_time = None
            self.plot_follow_latest = False
            self.plot_fixed_x_span = None
            self.plot_fixed_y_range = None

            self.max_points = self.plot_max_points_spinbox.value()

            # 默认创建伺服模式的曲线
            self.create_servo_curves()
            self.apply_default_position_range()

            # 创建定时器用于更新图表
            self.plot_timer = QTimer()
            self.plot_timer.timeout.connect(self.update_plot)
            self.plot_timer.start(100)

        except Exception as e:
            self.log_message(f"设置PyQtGraph绘图组件失败: {str(e)}")

    def create_servo_curves(self):
        """创建伺服/跟踪模式的曲线"""
        try:
            data_type = getattr(self, "plot_data_type", "position")

            if data_type == "velocity":
                self.plot_widget.clear()
                self._create_plot_legend()
                self.plot_widget.setTitle("")
                speed_unit_label = self.speed_unit_label()
                self.plot_widget.setLabel('left', '角速度', units=speed_unit_label,
                                          color='#d4dce4', **{'font-size': '11pt'})
                self.line_az_speed = self.plot_widget.plot(
                    [], [], pen=pg.mkPen(color='#00e5ff', width=2),
                    name=f'方位实际速度 ({speed_unit_label})'
                )
                self.line_el_speed = self.plot_widget.plot(
                    [], [], pen=pg.mkPen(color='#2ecc71', width=2),
                    name=f'俯仰实际速度 ({speed_unit_label})'
                )
                self.line_az_target = self.line_az_actual = None
                self.line_el_target = self.line_el_actual = None
                self.line_az_error = self.line_el_error = None
                self.line_iq_current_sp = self.line_id_current_sp = None
                self.line_iq_current_fy = self.line_id_current_fy = None
                self._configure_clickable_legend()
                return

            if data_type == "current":
                self.plot_widget.clear()
                self._create_plot_legend()
                self.plot_widget.setLabel('left', '电流', units='A',
                                          color='#d4dce4', **{'font-size': '11pt'})
                current_series = (
                    self.iq_current_data_sp, self.id_current_data_sp,
                    self.iq_current_data_fy, self.id_current_data_fy,
                )
                has_current_data = any(
                    np.isfinite(values).any() for values in current_series
                )
                self.plot_widget.setTitle(
                    '' if has_current_data else '等待设备上报电流遥测数据',
                    color='#f0b65b', size='10pt'
                )
                self.line_iq_current_sp = self.plot_widget.plot(
                    [], [], pen=pg.mkPen(color='#f39c12', width=2),
                    name='方位轴 Iq'
                )
                self.line_id_current_sp = self.plot_widget.plot(
                    [], [], pen=pg.mkPen(color='#ffd166', width=2,
                                         style=Qt.DashLine),
                    name='方位轴 Id'
                )
                self.line_iq_current_fy = self.plot_widget.plot(
                    [], [], pen=pg.mkPen(color='#e74c3c', width=2),
                    name='俯仰轴 Iq'
                )
                self.line_id_current_fy = self.plot_widget.plot(
                    [], [], pen=pg.mkPen(color='#ff8a80', width=2,
                                         style=Qt.DashLine),
                    name='俯仰轴 Id'
                )
                self.line_az_target = self.line_az_actual = None
                self.line_el_target = self.line_el_actual = None
                self.line_az_error = self.line_el_error = None
                self.line_az_speed = self.line_el_speed = None
                self._configure_clickable_legend()
                return

            # 清除所有现有曲线
            self.plot_widget.clear()
            self._create_plot_legend()
            self.plot_widget.setTitle("")
            self.plot_widget.setLabel('left', '角度', units='°',
                                      color='#d4dce4', **{'font-size': '11pt'})

            # 创建伺服/跟踪模式的曲线
            self.line_az_target = self.plot_widget.plot(
                [], [], pen=pg.mkPen(color='#e67e22', width=2, style=Qt.DashLine),
                name='方位期望位置'
            )
            self.line_az_actual = self.plot_widget.plot(
                [], [], pen=pg.mkPen(color='#00e5ff', width=2),
                name='方位实际位置'
            )
            self.line_el_target = self.plot_widget.plot(
                [], [], pen=pg.mkPen(color='#f39c12', width=2, style=Qt.DashLine),
                name='俯仰期望位置'
            )
            self.line_el_actual = self.plot_widget.plot(
                [], [], pen=pg.mkPen(color='#2ecc71', width=2),
                name='俯仰实际位置'
            )
            self.line_az_error = self.plot_widget.plot(
                [], [], pen=pg.mkPen(color='#e74c3c', width=2),
                name='方位跟踪误差'
            )
            self.line_el_error = self.plot_widget.plot(
                [], [], pen=pg.mkPen(color='#9b59b6', width=2),
                name='俯仰跟踪误差'
            )
            self.line_az_speed = None
            self.line_el_speed = None
            self.line_iq_current_sp = self.line_id_current_sp = None
            self.line_iq_current_fy = self.line_id_current_fy = None

            self._configure_clickable_legend()
            self.log_message("伺服/跟踪模式曲线已创建")

        except Exception as e:
            self.log_message(f"创建伺服曲线失败: {str(e)}")

    def _create_plot_legend(self):
        """创建适合紧凑图表区域的三列图例。"""
        if getattr(self, 'legend', None) is not None:
            try:
                self.plot_widget.removeItem(self.legend)
            except Exception:
                pass
        self.legend = self.plot_widget.addLegend(offset=(-8, 8), colCount=3)
        self.legend.setLabelTextSize('9pt')
        self.legend.setLabelTextColor('#c8d1da')
        self.legend.setBrush(pg.mkBrush(20, 25, 30, 210))
        self.legend.setPen(pg.mkPen('#3c4853'))
        self.legend.layout.setVerticalSpacing(0)
        self.legend.setToolTip("单击图例的色块或文字可显示/隐藏对应曲线")
        if getattr(self, '_legend_click_handler_legend', None) is not self.legend:
            self.legend.sigSampleClicked.connect(self._handle_legend_sample_clicked)
            self._legend_click_handler_legend = self.legend

    def _configure_clickable_legend(self):
        """让每个图例色块和文字都能独立切换对应曲线。"""
        for sample, label in getattr(self.legend, 'items', []):
            sample.setToolTip("单击显示/隐藏此曲线")
            label.setToolTip("单击显示/隐藏此曲线")
            if not getattr(label, '_turntable_click_handler_installed', False):
                def toggle_from_label(event, curve=sample.item,
                                      legend_sample=sample, legend_label=label):
                    if event.button() == Qt.LeftButton:
                        curve.setVisible(not curve.isVisible())
                        legend_sample.update()
                        self._sync_legend_entry(curve, legend_label, log_change=True)
                    event.accept()

                label.setAcceptedMouseButtons(Qt.LeftButton)
                label.mouseClickEvent = toggle_from_label
                label._turntable_click_handler_installed = True
            self._sync_legend_entry(sample.item, label)

    def _handle_legend_sample_clicked(self, curve):
        """通过图例色块切换曲线后刷新文字状态。"""
        for sample, label in getattr(self.legend, 'items', []):
            if sample.item is curve:
                self._sync_legend_entry(curve, label, log_change=True)
                break

    def _sync_legend_entry(self, curve, label, log_change=False):
        """降低隐藏曲线的图例亮度，使显示状态更清楚。"""
        visible = curve.isVisible()
        label.setText(label.text, color='#c8d1da' if visible else '#6f7a84')
        if log_change:
            curve_name = curve.opts.get('name', '曲线')
            self.log_message(f"图例：{curve_name}已{'显示' if visible else '隐藏'}")

    def setup_context_menu(self):
        """设置右键菜单"""
        from PyQt5.QtWidgets import QMenu, QAction

        # 禁用 PyQtGraph 自带的 ViewBox/Export 右键菜单，避免它与下方
        # 的应用菜单同时弹出、相互叠放。
        plot_item = self.plot_widget.getPlotItem()
        plot_item.setMenuEnabled(False, enableViewBoxMenu=False)
        self.plot_widget.getViewBox().setMenuEnabled(False)

        # 创建右键菜单
        self.context_menu = QMenu(self.plot_widget)

        # 添加菜单项
        self.action_reset_zoom = QAction("重置缩放", self)
        self.action_reset_zoom.triggered.connect(self.reset_plot_view)
        self.context_menu.addAction(self.action_reset_zoom)

        self.action_toggle_grid = QAction("切换网格", self)
        self.action_toggle_grid.triggered.connect(self.toggle_grid)
        self.context_menu.addAction(self.action_toggle_grid)

        self.context_menu.addSeparator()

        self.action_save_plot = QAction("保存图片", self)
        self.action_save_plot.triggered.connect(self.save_plot)
        self.context_menu.addAction(self.action_save_plot)

        self.action_export_data = QAction("导出数据", self)
        self.action_export_data.triggered.connect(self.export_data)
        self.context_menu.addAction(self.action_export_data)

        self.context_menu.addSeparator()

        self.action_clear_data = QAction("清除数据", self)
        self.action_clear_data.triggered.connect(self.clear_plot_data)
        self.context_menu.addAction(self.action_clear_data)


        # 连接右键菜单
        self.plot_widget.setContextMenuPolicy(Qt.CustomContextMenu)
        self.plot_widget.customContextMenuRequested.connect(self.show_context_menu)

    def show_context_menu(self, position):
        """显示右键菜单"""
        self.context_menu.exec_(self.plot_widget.mapToGlobal(position))


    def reset_plot_view(self):
        """重置绘图视图 - PyQtGraph版本"""
        try:
            self.plot_follow_latest = False
            self.plot_widget.getViewBox().autoRange(padding=0.08)
            self._reset_axis_scale_controls()
            self.log_message("绘图视图已重置")
        except Exception as e:
            self.log_message(f"重置视图失败: {str(e)}")

    def toggle_grid(self):
        """切换网格显示 - PyQtGraph版本"""
        try:
            # PyQtGraph的网格切换
            current_state = self.plot_widget.ctrl.xGridCheck.isChecked()
            self.plot_widget.showGrid(x=not current_state, y=not current_state, alpha=0.18)

            grid_status = "关闭" if current_state else "开启"
            self.log_message(f"网格显示: {grid_status}")

        except Exception as e:
            self.log_message(f"切换网格失败: {str(e)}")

    def save_plot(self):
        """保存绘图 - PyQtGraph版本"""
        try:
            from PyQt5.QtWidgets import QFileDialog
            from datetime import datetime

            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            default_name = f"转台角度图表_{timestamp}.png"

            filename, _ = QFileDialog.getSaveFileName(
                self,
                "保存图表",
                default_name,
                "PNG文件 (*.png);;所有文件 (*)"
            )

            if filename:
                # PyQtGraph导出
                exporter = pg.exporters.ImageExporter(self.plot_widget.plotItem)
                exporter.export(filename)
                self.log_message(f"图表已保存: {filename}")

        except Exception as e:
            self.log_message(f"保存图表失败: {str(e)}")

    def export_legacy_data(self):
        """导出数据到CSV - 保持不变"""
        try:
            from PyQt5.QtWidgets import QFileDialog
            import csv
            from datetime import datetime

            if not self.time_data:
                self.log_message("没有数据可导出")
                return

            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            default_name = f"转台数据_{timestamp}.csv"

            filename, _ = QFileDialog.getSaveFileName(
                self,
                "导出数据",
                default_name,
                "CSV文件 (*.csv);;所有文件 (*)"
            )

            if filename:
                with open(filename, 'w', newline='', encoding='utf-8') as file:
                    writer = csv.writer(file)

                    writer.writerow([
                        '时间(s)', '方位期望(°)', '方位实际(°)', '俯仰期望(°)',
                        '俯仰实际(°)', '方位误差(°)', '俯仰误差(°)'
                    ])

                    for i in range(len(self.time_data)):
                        writer.writerow([
                            self.time_data[i],
                            self.az_target_data[i],
                            self.az_actual_data[i],
                            self.el_target_data[i],
                            self.el_actual_data[i],
                            self.az_error_data[i],
                            self.el_error_data[i]
                        ])

                self.log_message(f"数据已导出: {filename}")
        except Exception as e:
            self.log_message(f"导出数据失败: {str(e)}")

    def export_data(self):
        """把全部已记录遥测字段导出到用户选择的CSV表格。"""
        try:
            from PyQt5.QtWidgets import QFileDialog
            import csv

            if not self.time_data:
                self.log_message("没有数据可导出")
                return

            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename, _ = QFileDialog.getSaveFileName(
                self,
                "导出遥测表格",
                f"转台遥测数据_{timestamp}.csv",
                "CSV 表格 (*.csv);;所有文件 (*)"
            )
            if not filename:
                return
            if not filename.lower().endswith('.csv'):
                filename += '.csv'

            def value_at(values, index):
                if index >= len(values):
                    return ""
                value = values[index]
                return "" if isinstance(value, (float, np.floating)) and not np.isfinite(value) else value

            def speed_value_at(values, index):
                value = value_at(values, index)
                if value == "":
                    return value
                return value / 6.0 if self.speed_unit == "rpm" else value

            def rad_s_to_rpm_at(values, index):
                value = value_at(values, index)
                if value == "":
                    return value
                return value * 60.0 / (2.0 * np.pi)

            with open(filename, 'w', newline='', encoding='utf-8-sig') as file:
                writer = csv.writer(file)
                writer.writerow([
                    '时间(s)',
                    '方位期望位置(°)', '方位实际位置(°)',
                    '俯仰期望位置(°)', '俯仰实际位置(°)',
                    '方位跟踪误差(°)', '俯仰跟踪误差(°)',
                    f'方位实际速度({self.speed_unit_label()})',
                    f'俯仰实际速度({self.speed_unit_label()})',
                    '方位轴Iq(A)', '方位轴Id(A)',
                    '俯仰轴Iq(A)', '俯仰轴Id(A)',
                    '实验模式',
                    '速度PI电流(A)', '固定前馈电流(A)', '学习前馈电流(A)',
                    'ESO原始补偿电流(A)', 'ESO实际补偿电流(A)',
                    '合成Q轴指令(A)',
                    'ESO带宽(rad/s)', 'ESO补偿增益', 'ESO独立限幅(A)',
                    'ESO_z1(rad/s)', 'ESO_z1(RPM)', 'ESO_z2(rad/s^2)',
                    'ESO速度观测误差(rad/s)', 'ESO速度观测误差(RPM)',
                    'ESO剩余扰动转矩(Nm)', 'ESO当前限幅标志',
                    'ESO累计限幅比例',
                    '学习请求标志', '学习运行标志', '学习策略',
                    '学习总圈数', '学习有效覆盖圈数', '学习表更新次数',
                    '学习丢弃圈数', '学习最近覆盖率', '学习相关度均值',
                    '学习选中阶次数', '学习表RMS电流(A)',
                    '学习表峰值电流(A)', '学习当前位置槽',
                    '学习冻结标志', '学习全局rho',
                    '学习0阶平均负载电流(A)', '学习位置交流电流(A)',
                    '学习交流表均值电流(A)', '训练随机扰动实际电流(A)',
                    '训练随机扰动配置幅值(A)', '训练随机扰动种子',
                    '训练随机扰动使能标志',
                ])
                for i, timestamp_value in enumerate(self.time_data):
                    writer.writerow([
                        timestamp_value,
                        value_at(self.az_target_data, i),
                        value_at(self.az_actual_data, i),
                        value_at(self.el_target_data, i),
                        value_at(self.el_actual_data, i),
                        value_at(self.az_error_data, i),
                        value_at(self.el_error_data, i),
                        speed_value_at(self.az_speed_data, i),
                        speed_value_at(self.el_speed_data, i),
                        value_at(self.iq_current_data_sp, i),
                        value_at(self.id_current_data_sp, i),
                        value_at(self.iq_current_data_fy, i),
                        value_at(self.id_current_data_fy, i),
                        value_at(self.experiment_mode_data, i),
                        value_at(self.iq_feedback_data, i),
                        value_at(self.iq_fixed_ff_data, i),
                        value_at(self.iq_learning_ff_data, i),
                        value_at(self.iq_eso_raw_data, i),
                        value_at(self.iq_eso_data, i),
                        value_at(self.iq_composite_data, i),
                        value_at(self.eso_bandwidth_data, i),
                        value_at(self.eso_gain_data, i),
                        value_at(self.eso_current_limit_data, i),
                        value_at(self.eso_z1_data, i),
                        rad_s_to_rpm_at(self.eso_z1_data, i),
                        value_at(self.eso_z2_data, i),
                        value_at(self.eso_speed_error_data, i),
                        rad_s_to_rpm_at(self.eso_speed_error_data, i),
                        value_at(self.eso_residual_torque_data, i),
                        value_at(self.eso_saturated_data, i),
                        value_at(self.eso_saturation_ratio_data, i),
                        value_at(self.lff_learning_requested_data, i),
                        value_at(self.lff_learning_active_data, i),
                        value_at(self.lff_learning_mode_data, i),
                        value_at(self.lff_revolution_count_data, i),
                        value_at(self.lff_covered_revolution_count_data, i),
                        value_at(self.lff_update_count_data, i),
                        value_at(self.lff_dropped_revolution_count_data, i),
                        value_at(self.lff_last_coverage_data, i),
                        value_at(self.lff_rho_mean_data, i),
                        value_at(self.lff_selected_order_count_data, i),
                        value_at(self.lff_table_rms_current_data, i),
                        value_at(self.lff_table_peak_current_data, i),
                        value_at(self.lff_current_bin_data, i),
                        value_at(self.lff_learning_frozen_data, i),
                        value_at(self.lff_global_rho_data, i),
                        value_at(self.lff_learning_dc_current_data, i),
                        value_at(self.lff_learning_ac_current_data, i),
                        value_at(self.lff_table_mean_current_data, i),
                        value_at(self.lff_training_noise_current_data, i),
                        value_at(self.lff_training_noise_amplitude_data, i),
                        value_at(self.lff_training_noise_seed_data, i),
                        value_at(self.lff_training_noise_enabled_data, i),
                    ])

            self.log_message(f"遥测数据已导出: {filename}")
        except Exception as e:
            self.log_message(f"导出数据失败: {str(e)}")

    def switch_plot_mode(self, mode):
        """在伺服模式和图像跟踪模式之间切换绘图。"""
        try:
            self.plot_follow_latest = False
            if mode not in ['servo', 'tracking']:
                self.log_message(f"忽略不支持的绘图模式: {mode}")
                return

            self.plot_data_selector.setEnabled(True)
            self.speed_unit_selector.setEnabled(self.plot_data_type == 'velocity')
            self.create_servo_curves()
            self.apply_default_position_range()

            # 数据类型切换时由 create_servo_curves 设置纵轴标签。
            label_style = {'color': '#d4dce4', 'font-size': '11pt'}
            self.plot_widget.setLabel('bottom', '时间', units='s', **label_style)
            self.log_message(f"切换到{mode}模式绘图")

        except Exception as e:
            self.log_message(f"切换绘图模式失败: {str(e)}")

    def update_plot(self):
        """更新绘图"""
        try:
            if not self.time_data:
                return

            t = np.array(self.time_data)
            if self.plot_data_type == 'position' and self.line_az_actual is not None:
                self.line_az_actual.setData(t, np.array(self.az_actual_data))
                self.line_el_actual.setData(t, np.array(self.el_actual_data))
                self.line_az_target.setData(t, np.array(self.az_target_data))
                self.line_el_target.setData(t, np.array(self.el_target_data))
                self.line_az_error.setData(t, np.array(self.az_error_data))
                self.line_el_error.setData(t, np.array(self.el_error_data))
            elif self.plot_data_type == 'velocity' and self.line_az_speed is not None:
                self.line_az_speed.setData(t, self.speed_display_values(self.az_speed_data))
                self.line_el_speed.setData(t, self.speed_display_values(self.el_speed_data))
            elif (self.plot_data_type == 'current' and
                  self.line_iq_current_sp is not None):
                self.line_iq_current_sp.setData(
                    t, np.array(self.iq_current_data_sp)
                )
                self.line_id_current_sp.setData(
                    t, np.array(self.id_current_data_sp)
                )
                self.line_iq_current_fy.setData(
                    t, np.array(self.iq_current_data_fy)
                )
                self.line_id_current_fy.setData(
                    t, np.array(self.id_current_data_fy)
                )

            self.follow_latest_plot_view()

        except Exception as e:
            if not hasattr(self, '_last_plot_error') or self._last_plot_error != str(e):
                self.log_message(f"更新绘图失败: {str(e)}")
                self._last_plot_error = str(e)

    def clear_plot_data(self):
        """清除绘图数据 - PyQtGraph版本"""
        try:
            # 清空所有数据列表
            self.time_data.clear()
            self.az_target_data.clear()
            self.az_actual_data.clear()
            self.el_target_data.clear()
            self.el_actual_data.clear()
            self.az_error_data.clear()
            self.el_error_data.clear()
            self.az_speed_data.clear()
            self.el_speed_data.clear()
            self.iq_current_data_sp.clear()
            self.id_current_data_sp.clear()
            self.iq_current_data_fy.clear()
            self.id_current_data_fy.clear()
            self.experiment_mode_data.clear()
            self.iq_feedback_data.clear()
            self.iq_fixed_ff_data.clear()
            self.iq_learning_ff_data.clear()
            self.iq_eso_raw_data.clear()
            self.iq_eso_data.clear()
            self.iq_composite_data.clear()
            self.eso_bandwidth_data.clear()
            self.eso_gain_data.clear()
            self.eso_current_limit_data.clear()
            self.eso_z1_data.clear()
            self.eso_z2_data.clear()
            self.eso_speed_error_data.clear()
            self.eso_residual_torque_data.clear()
            self.eso_saturated_data.clear()
            self.eso_saturation_ratio_data.clear()
            self.lff_learning_requested_data.clear()
            self.lff_learning_active_data.clear()
            self.lff_learning_mode_data.clear()
            self.lff_revolution_count_data.clear()
            self.lff_covered_revolution_count_data.clear()
            self.lff_update_count_data.clear()
            self.lff_dropped_revolution_count_data.clear()
            self.lff_last_coverage_data.clear()
            self.lff_rho_mean_data.clear()
            self.lff_selected_order_count_data.clear()
            self.lff_table_rms_current_data.clear()
            self.lff_table_peak_current_data.clear()
            self.lff_current_bin_data.clear()
            self.lff_learning_frozen_data.clear()
            self.lff_global_rho_data.clear()
            self.lff_learning_dc_current_data.clear()
            self.lff_learning_ac_current_data.clear()
            self.lff_table_mean_current_data.clear()
            self.lff_training_noise_current_data.clear()
            self.lff_training_noise_amplitude_data.clear()
            self.lff_training_noise_seed_data.clear()
            self.lff_training_noise_enabled_data.clear()
            self._telemetry_start_time = None
            self._last_telemetry_time = None
            self.plot_follow_latest = False
            self.plot_fixed_x_span = None
            self.plot_fixed_y_range = None
            for line in (
                self.line_az_target, self.line_az_actual,
                self.line_el_target, self.line_el_actual,
                self.line_az_error, self.line_el_error,
                self.line_az_speed, self.line_el_speed,
                self.line_iq_current_sp, self.line_id_current_sp,
                self.line_iq_current_fy, self.line_id_current_fy,
            ):
                if line is not None:
                    line.setData([], [])

            # 重置绘图视图范围
            self.plot_widget.autoRange()
            self._reset_axis_scale_controls()

            self.log_message("绘图数据已清除")

        except Exception as e:
            self.log_message(f"清除绘图数据失败: {str(e)}")
    def connect_all_buttons(self):
        """连接所有按钮的点击事件"""
        self.mianban2.clicked.connect(self.on_button_click)
        self.btn_send_target.clicked.connect(self.send_target_angle)
        self.btn_send_speed.clicked.connect(self.send_speed_target)
        self.btn_sync_target.clicked.connect(self.request_target_angles)
        self.btn_connect.clicked.connect(self.toggle_connection)
        self.off.clicked.connect(self.emergency1_stop)
        self.start.clicked.connect(self.power1_on)
        self.off_2.clicked.connect(self.emergency2_stop)
        self.start_2.clicked.connect(self.power2_on)
        self.video.clicked.connect(self.open_video)
        self.video1.clicked.connect(self.on_visible_light_clicked)
        self.video2.clicked.connect(self.on_infrared_clicked)
        self.video3.clicked.connect(self.on_laser_ranging_clicked)
        self.reset.clicked.connect(self.reset_turntable)
        self.upget.clicked.connect(self.refresh_ports)
        self.input_manual_speed.valueChanged.connect(self.set_manual_speed)
        self.sweep.clicked.connect(self.open_experiment_control)
        self.btn_electrical_calibration.clicked.connect(
            self.open_electrical_calibration
        )

    def get_available_ports(self):
        """获取系统中所有可用的串口"""
        ports = []
        available_ports = serial.tools.list_ports.comports()

        for port in available_ports:
            # 格式化显示：端口名 - 描述
            port_info = f"{port.device}"
            if port.description and port.description != 'n/a':
                port_info += f" - {port.description}"
            ports.append(port_info)

        return ports

    def refresh_ports(self):
        """刷新串口列表"""
        try:
            # 保存当前选中的项
            current_text = self.combo_port.currentText()

            # 清空下拉框
            self.combo_port.clear()

            # 获取可用串口
            available_ports = self.get_available_ports()

            if available_ports:
                # 下拉框仅显示端口号，完整设备描述保存在提示文字中，
                # 避免长 USB 名称挤压控件而看不清端口。
                for port_info in available_ports:
                    port_name = port_info.split(" - ", 1)[0]
                    self.combo_port.addItem(port_name, port_info)

                # 尝试恢复之前选中的项
                index = self.combo_port.findText(current_text)
                if index >= 0:
                    self.combo_port.setCurrentIndex(index)

                self.combo_port.setToolTip(
                    str(self.combo_port.currentData() or self.combo_port.currentText())
                )

                self.log_message(f"发现 {len(available_ports)} 个串口")

                # 在日志中显示所有找到的串口
                for i, port in enumerate(available_ports):
                    self.log_message(f"  串口{i + 1}: {port}")

            else:
                # 没有找到串口
                self.combo_port.addItem("未检测到串口")
                self.log_message("未检测到可用串口")

        except Exception as e:
            self.log_message(f"刷新串口列表失败: {str(e)}")
            self.combo_port.clear()
            self.combo_port.addItem("串口检测失败")

    def get_selected_port(self):
        """获取当前选中的串口号"""
        current_text = self.combo_port.currentText()
        if current_text and current_text not in ["未检测到串口", "串口检测失败"]:
            # 提取串口号（取 " - " 之前的部分）
            port_name = current_text.split(" - ")[0]
            return port_name
        return None

    def connect_serial(self, port_name):
        """连接串口"""
        try:
            # 创建串口连接
            self.serial_connection = serial.Serial(
                port=port_name,
                baudrate=115200,  # 波特率，与协议文档和下位机USART1配置一致
                bytesize=8,  # 数据位
                parity='N',  # 校验位
                stopbits=1,  # 停止位
                write_timeout=0.15,
                timeout=1  # 超时时间(秒)
            )

            if self.serial_connection.is_open:
                self._last_health_time = time.monotonic()
                self._telemetry_power = [None, None]
                self._link_stale = False
                self._serial_buffer = b""
                try:
                    self._capture = open_capture()
                    if self._capture:
                        self.log_message(f"原始串口日志 {self._capture.name}")
                except OSError as exc:
                    self.log_message(f"无法创建日志 {exc}")
                self.log_message(f"串口连接成功: {port_name}")
                self.log_message(
                    f"串口参数: 波特率={self.serial_connection.baudrate}, 数据位={self.serial_connection.bytesize}, 校验位={self.serial_connection.parity}, 停止位={self.serial_connection.stopbits}")
                return True
            else:
                self.log_message(f"串口连接失败: {port_name}")
                return False

        except serial.SerialException as e:
            self.log_message(f"串口连接异常: {str(e)}")
            self.serial_connection = None
            return False
        except Exception as e:
            self.log_message(f"连接串口时发生未知错误: {str(e)}")
            self.serial_connection = None
            return False

    def _record_bytes(self, direction, data):
        if self._capture is None:
            return
        try:
            record(self._capture, direction, data)
        except OSError as exc:
            self._capture = None
            self.log_message(f"原始日志写入失败，已关闭记录 {exc}")

    def send_heartbeat(self):
        # Paired, read-only calibration status queries opt into F407's host lease.
        if self.is_connected:
            if self._last_health_time is not None and time.monotonic() - self._last_health_time > 0.75:
                if not self._link_stale:
                    self._link_stale = True
                    self.log_message("健康帧中断，暂停心跳并请求停机。请核实实机状态")
                    for display in (self.lcd_az, self.lcd_el):
                        display.display("----")
                        display.setEnabled(False)
                    for axis in (0, 1):
                        self._send_axis_power_command(axis, False)
                return False
            return self.send_serial_data(build_electrical_calibration_query_frame() * 2,
                                         log_success=False)
        return False

    def disconnect_serial(self):
        """断开串口连接"""
        try:
            if self.serial_connection and self.serial_connection.is_open:
                self.heartbeat_timer.stop()
                self._pending_by_axis.clear()
                self._offline_axes.clear()
                self._serial_buffer = b""
                self._position_pending = False
                # The lease remains the fallback if transport disappears during close.
                self._send_axis_power_command(0, False)
                self._send_axis_power_command(1, False)
                port_name = self.serial_connection.port
                self.serial_connection.close()
                self.log_message(f"串口已断开: {port_name}")
                return True
            else:
                self.log_message("没有活动的串口连接")
                return True
        except Exception as e:
            self.log_message(f"断开串口时发生错误: {str(e)}")
            return False
        finally:
            self.serial_connection = None
            self.heartbeat_timer.stop()
            if self._capture:
                try:
                    self._capture.close()
                except OSError as exc:
                    self.log_message(f"日志关闭失败 {exc}")
                self._capture = None

    def send_serial_data(self, data, log_success=True):
        """发送串口数据"""
        try:
            if self.serial_connection and self.serial_connection.is_open:
                if isinstance(data, str):
                    data = data.encode('utf-8')  # 将字符串转换为字节

                if self._link_stale and data[2:3] != b'\x00':
                    self.log_message("健康状态未知，仅允许停机")
                    return False
                written = self.serial_connection.write(data)
                self._record_bytes("tx", data if written is None else data[:written])
                if written is not None and written != len(data):
                    raise IOError("串口写入不完整")
                if log_success:
                    self.log_message(f"数据发送成功: {data}")
                return True
            else:
                self.log_message("错误: 串口未连接")
                return False
        except Exception as e:
            self.log_message(f"发送数据失败: {str(e)}")
            return False

    def update_power_button_styles(self):
        """更新俯仰轴和方位轴开关机按钮的样式。"""
        active_style = """
            background-color: #23875f;
            color: white;
            font-weight: bold;
            border: 1px solid #48b987;
        """
        stopped_style = """
            background-color: #b94747;
            color: white;
            font-weight: bold;
            border: 1px solid #d66a6a;
        """
        inactive_style = """
            background-color: #35414c;
            color: #dce3ea;
            border: 1px solid #52616e;
        """
        waiting_style = """
            background-color: #a66a19;
            color: white;
            font-weight: bold;
            border: 1px solid #d69a42;
        """

        if self.el_power_state in (-2, -1, 1):
            self.start.setStyleSheet(waiting_style)
            self.off.setStyleSheet(stopped_style)
        else:
            self.start.setStyleSheet(
                active_style if self.device_power_status else inactive_style
            )
            self.off.setStyleSheet(
                inactive_style if self.device_power_status else stopped_style
            )

        if self.az_power_state in (-2, -1, 1):
            self.start_2.setStyleSheet(waiting_style)
            self.off_2.setStyleSheet(stopped_style)
        else:
            self.start_2.setStyleSheet(
                active_style if self.device_power2_status else inactive_style
            )
            self.off_2.setStyleSheet(
                inactive_style if self.device_power2_status else stopped_style
            )

    def apply_azimuth_power_state(self, state):
        """使用下位机回传值更新方位轴真实开关机状态。"""
        self.apply_axis_power_state(0x00, state)

    def apply_elevation_power_state(self, state):
        """使用下位机回传值更新俯仰轴真实开关机状态。"""
        self.apply_axis_power_state(0x01, state)

    def apply_axis_power_state(self, axis, state):
        if state not in (0, 1, 2):
            return

        if axis in self._offline_axes or axis in self._stop_pending:
            return
        if axis == 0x00:
            previous_state = self.az_power_state
            self.az_power_state = state
            self.device_power2_status = (state == 2)
            button = self.start_2
            axis_name = "方位"
        else:
            previous_state = self.el_power_state
            self.el_power_state = state
            self.device_power_status = (state == 2)
            button = self.start
            axis_name = "俯仰"

        button.setText("等待编码器" if state == 1 else f"开机{axis_name}")

        self.update_power_button_styles()

        if previous_state != state:
            state_text = {
                0: "已停机",
                1: "等待编码器有效数据",
                2: "已使能",
            }[state]
            self.log_message(f"{axis_name}轴状态更新: {state_text}")

    def log_message(self, msg):
        """添加日志消息（与第二个界面保持一致的格式）"""
        time_str = datetime.now().strftime("%H:%M:%S")
        formatted_msg = f"[{time_str}] {msg}"

        # 添加日志
        self.log_text.append(formatted_msg)

        # 自动滚动到最新的日志条目
        scrollbar = self.log_text.verticalScrollBar()
        scrollbar.setValue(scrollbar.maximum())

        # 确保光标在最后
        cursor = self.log_text.textCursor()
        cursor.movePosition(cursor.End)
        self.log_text.setTextCursor(cursor)

    def on_button_click(self):
        """打开手动面板"""
        if self.second_window and self.second_window.isVisible():
            self.second_window.raise_()
            self.second_window.activateWindow()
            # ✅ 激活时也更新控件状态
            self.second_window.update_controls_by_mode()
            self.log_message("手动控制面板已激活")
            return

        self.second_window = SecondWindow(self)
        self.second_window.show()
        self.log_message("手动控制面板已打开")

    def open_experiment_control(self):
        """打开可直接控制下位机实验扩展协议的非模态窗口。"""
        if self.experiment_dialog and self.experiment_dialog.isVisible():
            self.experiment_dialog.raise_()
            self.experiment_dialog.activateWindow()
            return
        if self.experiment_dialog is None:
            self.experiment_dialog = ExperimentControlDialog(self)
        self.experiment_dialog.set_connected(self.is_connected)
        if self.experiment_status:
            self.experiment_dialog.update_status(self.experiment_status)
        if self.eso_status:
            self.experiment_dialog.update_eso_status(self.eso_status)
        if self.lff_status:
            self.experiment_dialog.update_lff_status(self.lff_status)
        self.experiment_dialog.clear_result_table()
        for order in sorted(self.experiment_results):
            self.experiment_dialog.update_sweep_result(
                self.experiment_results[order]
            )
        if self.last_az_speed_deg_s is not None:
            self.experiment_dialog.update_live_telemetry(
                self.last_az_speed_deg_s / 6.0,
                self.last_q_current_a,
                self.last_d_current_a,
                self.az_power_state,
                self.recent_speed_statistics(),
            )
        self.experiment_dialog.show()
        self.log_message("实验控制面板已打开")

    def open_electrical_calibration(self):
        """打开双轴电角度标定非模态窗口。"""
        if (self.electrical_calibration_dialog and
                self.electrical_calibration_dialog.isVisible()):
            self.electrical_calibration_dialog.raise_()
            self.electrical_calibration_dialog.activateWindow()
            return
        if self.electrical_calibration_dialog is None:
            self.electrical_calibration_dialog = ElectricalCalibrationDialog(self)
        self.electrical_calibration_dialog.set_connected(self.is_connected)
        if self.electrical_calibration_status:
            self.electrical_calibration_dialog.update_status(
                self.electrical_calibration_status
            )
        for status in self.adc_phase_current_status.values():
            self.electrical_calibration_dialog.update_adc_phase_current(status)
        self.electrical_calibration_dialog.show()
        self.log_message("电角度标定面板已打开")

    def send_target_angle(self):
        if self.current_mode != "servo":
            self.log_message("当前处于图像跟踪模式，禁止发送期望角度指令")
            return

        try:
            az_value_str = self.input_az_target.text().strip()
            el_value_str = self.input_el_target.text().strip()
            if not az_value_str and not el_value_str:
                self.log_message("错误: 请至少输入一个轴的角度值")
                return

            az_value = float(az_value_str) if az_value_str else None
            el_value = float(el_value_str) if el_value_str else None
            values = [value for value in (az_value, el_value)
                      if value is not None]
            if not all(np.isfinite(value) for value in values):
                self.log_message("错误: 角度必须是有限数值")
                return

            if el_value is not None:
                limited_el_value = clamp_fy_target_angle(el_value)
            else:
                limited_el_value = None
            if el_value is not None and limited_el_value != el_value:
                self.log_message(
                    f"俯仰目标 {el_value:g}° 超出软件限位，"
                    f"已限制为 {limited_el_value:g}°"
                )
                el_value = limited_el_value
                self.input_el_target.setText(f"{el_value:.3f}")

            if not self.is_connected:
                self.log_message("错误: 请先连接串口")
                return

            data = bytearray([0xA5, 0x5A, 0x02, 0x01])
            if az_value is not None and el_value is not None:
                data.extend(struct.pack('<f', az_value))
                data.extend(struct.pack('<f', el_value))
                description = f"双轴: AZ={az_value:g}°, EL={el_value:g}°"
            elif az_value is not None:
                data.append(0x00)
                data.extend(struct.pack('<f', az_value))
                description = f"方位轴: AZ={az_value:g}°"
            else:
                data.append(0x01)
                data.extend(struct.pack('<f', el_value))
                description = f"俯仰轴: EL={el_value:g}°"

            # 计算校验和（从模式码开始到期望位置结束）
            checksum = sum(data[2:]) & 0xFF
            data.append(checksum)
            # 结束符
            data += b'\x0D\x0A'

            if self.send_serial_data(data):
                if az_value is not None:
                    self.current_az_target = az_value
                if el_value is not None:
                    self.current_el_target = el_value
                self.target_sync_valid = (
                    az_value is not None and el_value is not None
                )
                self.log_message(f"角度指令发送成功，{description}")
                self.log_message(f"发送数据: {data.hex().upper()}")
            else:
                self.log_message("角度指令发送失败")

        except Exception as e:
            self.log_message(f"发送指令失败: {str(e)}")

    def send_speed_target(self):
        """向所选轴发送以转每分为单位的速度目标。"""
        if self.current_mode != "servo":
            self.log_message("当前处于图像跟踪模式，禁止发送速度指令")
            return
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return

        try:
            speed_rpm = float(self.input_speed_target.value())
            if not np.isfinite(speed_rpm):
                self.log_message("错误: 请输入有效的速度值")
                return

            axis = int(self.speed_axis_combo.currentData())
            axis_name = "方位" if axis == 0x00 else "俯仰"
            data = bytearray([0xA5, 0x5A, 0x02, 0x02, axis])
            data.extend(struct.pack('<f', speed_rpm))
            data.append(sum(data[2:]) & 0xFF)
            data.extend(b'\x0D\x0A')

            if self.send_serial_data(data):
                self._speed_command_sequence += 1
                command_sequence = self._speed_command_sequence
                self._pending_by_axis[axis] = (command_sequence, speed_rpm)
                self._pending_speed_target = speed_rpm
                self._pending_speed_axis = axis
                self._speed_command_comm_baseline = (
                    self.last_rx_valid_frame_count,
                    self.last_rx_invalid_frame_count,
                    self.last_rx_dropped_frame_count,
                    self.last_rx_uart_error_count,
                )
                self.log_message(
                    f"速度指令已写入串口，等待下位机确认: "
                    f"{axis_name}={speed_rpm:g} RPM"
                )
                power_state = self.az_power_state if axis == 0x00 else self.el_power_state
                if power_state != 2:
                    state_text = {0: "停机", 1: "等待编码器", -1: "开机请求中"}.get(
                        power_state, f"未知状态{power_state}"
                    )
                    self.log_message(
                        f"提示: 当前{axis_name}轴为{state_text}，"
                        "即使目标被接收，电机也暂时不会转"
                    )
                self.log_message(f"发送数据: {data.hex().upper()}")
                QTimer.singleShot(
                    600,
                    lambda seq=command_sequence, a=axis: self.check_speed_command_ack(seq, a),
                )
            else:
                self.log_message("速度指令发送失败")
        except Exception as e:
            self.log_message(f"发送速度指令失败: {str(e)}")

    def check_speed_command_ack(self, command_sequence, axis):
        if self._pending_by_axis.get(axis, (None,))[0] == command_sequence:
            self._pending_by_axis.pop(axis)
            self.log_message(
                "警告: 600 ms 内未收到速度指令确认，速度目标没有可靠进入控制器"
            )
            current_counts = (
                self.last_rx_valid_frame_count,
                self.last_rx_invalid_frame_count,
                self.last_rx_dropped_frame_count,
                self.last_rx_uart_error_count,
            )
            baseline = self._speed_command_comm_baseline
            if baseline and all(value is not None for value in baseline + current_counts):
                delta = tuple(current - previous for current, previous in zip(current_counts, baseline))
                self.log_message(
                    f"下位机接收变化: 有效帧+{delta[0]}, 无效帧+{delta[1]}, "
                    f"队列丢弃+{delta[2]}, UART错误+{delta[3]}"
                )

    def read_serial_data(self):
        """读取并解析伺服或图像跟踪模式的串口数据。"""
        try:
            if self.is_connected and self.serial_connection and self.serial_connection.in_waiting > 0:
                data = self.serial_connection.read(self.serial_connection.in_waiting)
                self._record_bytes("rx", data)
                raw_count = getattr(self, '_serial_raw_count', 0) + 1
                self._serial_raw_count = raw_count
                if raw_count == 1 or raw_count % 50 == 0:
                    self.log_message(f"串口原始接收#{raw_count}: {data.hex().upper()}")

                buffer = getattr(self, '_serial_buffer', b'') + data
                self._serial_buffer = buffer

                self.parse_servo_tracking_data()

        except Exception as e:
            self.log_message(f"读取串口数据异常: {str(e)}")

    def _append_experiment_snapshot(self):
        """把最近一次实验/ESO回报与当前20 Hz主遥测采样对齐。"""
        eso = self.eso_status or {}
        experiment = self.experiment_status or {}
        lff = self.lff_status or {}

        def finite_value(mapping, key, fallback=np.nan):
            value = mapping.get(key, fallback)
            try:
                value = float(value)
            except (TypeError, ValueError):
                return np.nan
            return value if np.isfinite(value) else np.nan

        active_mode = eso.get("active_mode", experiment.get("active_mode", np.nan))
        self.experiment_mode_data.append(active_mode)
        self.iq_feedback_data.append(
            finite_value(eso, "iq_feedback_a",
                         finite_value(experiment, "iq_feedback_a"))
        )
        self.iq_fixed_ff_data.append(
            finite_value(eso, "iq_fixed_ff_a",
                         finite_value(experiment, "iq_fixed_ff_a"))
        )
        self.iq_learning_ff_data.append(
            finite_value(experiment, "iq_learning_ff_a")
        )
        self.iq_eso_raw_data.append(finite_value(eso, "iq_eso_raw_a"))
        self.iq_eso_data.append(
            finite_value(eso, "iq_eso_a",
                         finite_value(experiment, "iq_eso_a"))
        )
        self.iq_composite_data.append(finite_value(eso, "iq_composite_a"))
        self.eso_bandwidth_data.append(finite_value(eso, "bandwidth_rad_s"))
        self.eso_gain_data.append(finite_value(eso, "compensation_gain"))
        self.eso_current_limit_data.append(finite_value(eso, "current_limit_a"))
        self.eso_z1_data.append(finite_value(eso, "z1_rad_s"))
        self.eso_z2_data.append(finite_value(eso, "z2_rad_s2"))
        self.eso_speed_error_data.append(
            finite_value(eso, "speed_error_rad_s")
        )
        self.eso_residual_torque_data.append(
            finite_value(eso, "residual_torque_nm")
        )
        self.eso_saturated_data.append(
            1 if eso.get("saturated", False) else 0 if eso else np.nan
        )
        update_count = int(eso.get("update_count", 0)) if eso else 0
        saturation_count = int(eso.get("saturation_count", 0)) if eso else 0
        self.eso_saturation_ratio_data.append(
            saturation_count / update_count if update_count else 0.0 if eso else np.nan
        )
        self.lff_learning_requested_data.append(
            1 if lff.get("learning_requested", False) else 0 if lff else np.nan
        )
        self.lff_learning_active_data.append(
            1 if lff.get("learning_active", False) else 0 if lff else np.nan
        )
        self.lff_learning_mode_data.append(
            finite_value(lff, "learning_mode")
        )
        self.lff_revolution_count_data.append(
            finite_value(lff, "revolution_count")
        )
        self.lff_covered_revolution_count_data.append(
            finite_value(lff, "covered_revolution_count")
        )
        self.lff_update_count_data.append(
            finite_value(lff, "update_count")
        )
        self.lff_dropped_revolution_count_data.append(
            finite_value(lff, "dropped_revolution_count")
        )
        self.lff_last_coverage_data.append(
            finite_value(lff, "last_coverage")
        )
        self.lff_rho_mean_data.append(finite_value(lff, "rho_mean"))
        self.lff_selected_order_count_data.append(
            finite_value(lff, "selected_order_count")
        )
        self.lff_table_rms_current_data.append(
            finite_value(lff, "table_rms_current_a")
        )
        self.lff_table_peak_current_data.append(
            finite_value(lff, "table_peak_current_a")
        )
        self.lff_current_bin_data.append(finite_value(lff, "current_bin"))
        self.lff_learning_frozen_data.append(
            1 if lff.get("learning_frozen", False) else 0 if lff else np.nan
        )
        self.lff_global_rho_data.append(finite_value(lff, "global_rho"))
        self.lff_learning_dc_current_data.append(
            finite_value(lff, "iq_learning_dc_a")
        )
        self.lff_learning_ac_current_data.append(
            finite_value(lff, "iq_learning_ac_a")
        )
        self.lff_table_mean_current_data.append(
            finite_value(lff, "table_mean_current_a")
        )
        self.lff_training_noise_current_data.append(
            finite_value(lff, "iq_training_noise_a")
        )
        self.lff_training_noise_amplitude_data.append(
            finite_value(lff, "training_noise_amplitude_a")
        )
        self.lff_training_noise_seed_data.append(
            finite_value(lff, "training_noise_seed")
        )
        self.lff_training_noise_enabled_data.append(
            1 if lff.get("training_noise_enabled", False)
            else 0 if lff else np.nan
        )

    def append_servo_telemetry(self, az_value, el_value,
                               iq_sp=None, id_sp=None,
                               iq_fy=None, id_fy=None):
        """保存一组位置采样及其速度、电流遥测量。"""
        sample_time = time.monotonic()
        if self._telemetry_start_time is None:
            self._telemetry_start_time = sample_time
            elapsed = 0.0
            sample_interval = None
        else:
            elapsed = sample_time - self._telemetry_start_time
            # 防止同一事件循环内的重复帧产生不合理的瞬时尖峰速度。
            sample_interval = max(sample_time - self._last_telemetry_time, 1e-3)

        if self.az_actual_data and sample_interval is not None:
            az_delta = (az_value - self.az_actual_data[-1] + 180.0) % 360.0 - 180.0
            az_speed = az_delta / sample_interval
            el_speed = ((el_value - self.el_actual_data[-1] + 180.0) % 360.0 - 180.0) / sample_interval
        else:
            az_speed = 0.0
            el_speed = 0.0

        self._last_telemetry_time = sample_time
        self.time_data.append(elapsed)
        self.az_actual_data.append(az_value)
        self.el_actual_data.append(el_value)
        self.az_target_data.append(self.current_az_target)
        self.el_target_data.append(self.current_el_target)
        az_error = (self.current_az_target - az_value + 180.0) % 360.0 - 180.0
        # 俯仰轴沿300°→0°→150°行程计算误差，避免跨零点时曲线突跳。
        el_error = fy_limited_angle_error(self.current_el_target, el_value)
        self.az_error_data.append(az_error)
        self.el_error_data.append(el_error)
        self.az_speed_data.append(az_speed)
        self.el_speed_data.append(el_speed)
        self.iq_current_data_sp.append(np.nan if iq_sp is None else float(iq_sp))
        self.id_current_data_sp.append(np.nan if id_sp is None else float(id_sp))
        self.iq_current_data_fy.append(np.nan if iq_fy is None else float(iq_fy))
        self.id_current_data_fy.append(np.nan if id_fy is None else float(id_fy))
        self._append_experiment_snapshot()

        self.trim_plot_data()

    def parse_servo_tracking_data(self):
        """解析伺服/跟踪模式的数据"""
        handlers = {
            0x11: self.handle_pid_report_frame, 0x12: self.handle_telemetry_report_frame,
            0x14: self.handle_target_report_frame, 0x16: self.handle_experiment_report_frame,
            0x17: self.handle_speed_report_frame, 0x18: self.handle_health_report_frame,
            0x19: self.handle_adc_phase_current_report_frame, 0x1A: self.handle_sweep_result_report_frame,
            0x1C: self.handle_eso_report_frame, 0x1D: self.handle_lff_report_frame,
            0x1E: self.handle_lff_order_report_frame, 0x1F: self.handle_lff_table_report_frame,
            0x21: self.handle_electrical_calibration_report_frame,
        }
        while self._serial_buffer:
            code, frame, self._serial_buffer, skipped = extract(self._serial_buffer)
            if skipped:
                self._discarded_bytes = getattr(self, '_discarded_bytes', 0) + skipped
                self._position_pending = False
            if frame is None:
                break
            if code:
                handlers[code](frame)
                self._position_pending = False
                continue
            self._position_pending = True
            az_value = struct.unpack('<f', frame[2:6])[0]
            el_value = struct.unpack('<f', frame[6:10])[0]
            self.current_az_actual = az_value
            self.current_el_actual = el_value
            if self.lcd_az.isEnabled():
                self.lcd_az.display(az_value)
            if self.lcd_el.isEnabled():
                self.lcd_el.display(el_value)
            rx_count = getattr(self, '_servo_rx_count', 0) + 1
            self._servo_rx_count = rx_count
            if rx_count == 1 or rx_count % 50 == 0:
                self.log_message(
                    f"收到转台状态帧#{rx_count}: {frame.hex().upper()} "
                    f"AZ={az_value:.3f}, EL={el_value:.3f}"
                )

            # 兼容原 12 字节位置帧；紧随其后的扩展帧会覆盖本样本的
            # 速度、Q 轴电流和 D 轴电流。
            self.append_servo_telemetry(az_value, el_value)

    def handle_electrical_calibration_report_frame(self, frame):
        """解析并分发0x05/0x21双轴电角度标定状态。"""
        try:
            status = parse_electrical_calibration_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        self.electrical_calibration_status = status
        self.apply_axis_power_state(0x00, status["power_state_sp"])
        self.apply_axis_power_state(0x01, status["power_state_fy"])
        if (self.electrical_calibration_dialog and
                self.electrical_calibration_dialog.isVisible()):
            self.electrical_calibration_dialog.update_status(status)

        action = status["last_action"]
        result_key = (
            action,
            status["last_axis"],
            status["accepted"],
            round(status["offset_sp"], 5),
            round(status["offset_fy"], 5),
            status["active_mask"],
        )
        if action and result_key != self._last_calibration_result_key:
            axis_name = {0x00: "SP", 0x01: "FY"}.get(status["last_axis"], "未知轴")
            action_name = ELECTRICAL_CALIBRATION_ACTION_NAMES.get(
                action, f"未知动作0x{action:02X}"
            )
            if status["accepted"]:
                self.log_message(
                    f"下位机已接受{axis_name} {action_name}："
                    f"偏置SP={status['offset_sp']:.4f}°，"
                    f"FY={status['offset_fy']:.4f}°"
                )
            else:
                self.log_message(
                    f"下位机拒绝{axis_name} {action_name}"
                )
        self._last_calibration_result_key = result_key
        return True

    def handle_adc_phase_current_report_frame(self, frame):
        """解析并分发0x05/0x19指定轴三相处理电流。"""
        try:
            status = parse_adc_phase_current_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        axis = int(status["axis"])
        self.adc_phase_current_status[axis] = status
        if (self.electrical_calibration_dialog and
                self.electrical_calibration_dialog.isVisible()):
            self.electrical_calibration_dialog.update_adc_phase_current(status)
        return True

    def handle_speed_report_frame(self, frame):
        """解析下位机 0x05/0x17 速度指令确认帧。"""
        if len(frame) != 23 or frame[-2:] != b'\x0D\x0A':
            return False
        if (sum(frame[2:20]) & 0xFF) != frame[20]:
            self.log_message("速度指令确认帧校验失败")
            return False

        accepted = frame[4] != 0
        axis = frame[5]
        control_mode = frame[6]
        power_state = frame[7]
        try:
            speed_target = struct.unpack('<f', frame[8:12])[0]
            vbus = struct.unpack('<f', frame[12:16])[0]
            iq_target = struct.unpack('<f', frame[16:20])[0]
        except struct.error:
            return False

        if axis not in (0x00, 0x01):
            self.log_message(f"收到未知轴的速度确认帧: axis={axis}")
            return False
        if not all(np.isfinite(value) for value in (speed_target, vbus, iq_target)):
            self.log_message("速度指令确认帧包含无效数值")
            return False

        pending = vars(self).get("_pending_by_axis", {}).get(axis)
        if pending and (not accepted or abs(pending[1] - speed_target) < 0.001):
            self._last_speed_ack_sequence = pending[0]
            self._pending_by_axis.pop(axis)
        self._pending_speed_target = None
        self._pending_speed_axis = None
        self.last_confirmed_speed_target = speed_target
        self.last_confirmed_control_mode = control_mode
        self.last_confirmed_vbus = vbus
        self.last_confirmed_iq_target = iq_target
        self.apply_axis_power_state(axis, power_state)
        axis_name = "方位" if axis == 0x00 else "俯仰"

        mode_text = {0: "位置", 1: "速度"}.get(control_mode, f"未知({control_mode})")
        power_text = {0: "停机", 1: "等待编码器", 2: "已使能"}.get(
            power_state, f"未知({power_state})"
        )

        if not accepted:
            self.log_message(
                f"下位机拒绝速度指令: 模式={mode_text}, 功率={power_text}, "
                f"轴={axis_name}, Vbus={vbus:.2f}V"
            )
            return True

        if axis == 0x00:
            self.current_az_speed_target = speed_target
        else:
            self.current_el_speed_target = speed_target
        self.log_message(
            f"下位机已确认{axis_name}速度指令: 目标={speed_target:g} RPM, 模式={mode_text}, "
            f"功率={power_text}, Vbus={vbus:.2f}V, Iq给定={iq_target:.3f}A"
        )

        if control_mode != 1:
            self.log_message("警告: 速度目标已回传，但控制器未处于速度模式")
        if power_state == 0:
            self.log_message(f"提示: 目标已保存，但{axis_name}功率级处于停机状态，电机不会转")
        elif power_state == 1:
            self.log_message(f"提示: 目标已保存，但{axis_name}轴仍在等待有效编码器数据，电机不会转")
        elif power_state not in (0, 1, 2):
            self.log_message(f"警告: 下位机返回了未知功率状态 {power_state}")
        return True

    def handle_telemetry_report_frame(self, frame):
        """解析下位机 0x05/0x12 双轴速度与 FOC 遥测帧。"""
        if len(frame) != 33 or frame[-2:] != b'\x0D\x0A':
            return False
        if (sum(frame[2:30]) & 0xFF) != frame[30]:
            self.log_message("速度/电流遥测帧校验失败")
            return False

        try:
            az_speed = struct.unpack('<f', frame[4:8])[0]
            el_speed = struct.unpack('<f', frame[8:12])[0]
            az_q_current = struct.unpack('<f', frame[12:16])[0]
            az_d_current = struct.unpack('<f', frame[16:20])[0]
            el_q_current = struct.unpack('<f', frame[20:24])[0]
            el_d_current = struct.unpack('<f', frame[24:28])[0]
            az_power_state = frame[28]
            el_power_state = frame[29]
        except struct.error:
            return False

        values = (az_speed, el_speed, az_q_current, az_d_current,
                  el_q_current, el_d_current)
        if not all(np.isfinite(value) for value in values):
            self.log_message("双轴遥测帧包含无效数值")
            return False

        self._telemetry_power = [az_power_state, el_power_state]
        self.apply_azimuth_power_state(az_power_state)
        self.apply_elevation_power_state(el_power_state)
        self.last_az_speed_deg_s = float(az_speed)
        self.last_el_speed_deg_s = float(el_speed)
        self.last_q_current_a = float(az_q_current)
        self.last_d_current_a = float(az_d_current)
        self.last_el_q_current_a = float(el_q_current)
        self.last_el_d_current_a = float(el_d_current)
        self.record_recent_speed_sample(az_speed)

        # 该扩展帧由下位机紧跟在位置帧之后发送；直接写回最新采样点，
        # 使位置、速度和电流在导出的同一行数据中一一对应。
        if self.time_data and vars(self).get('_position_pending', True):
            self.az_speed_data[-1] = az_speed
            self.el_speed_data[-1] = el_speed
            self.iq_current_data_sp[-1] = az_q_current
            self.id_current_data_sp[-1] = az_d_current
            self.iq_current_data_fy[-1] = el_q_current
            self.id_current_data_fy[-1] = el_d_current

        if self.experiment_dialog and self.experiment_dialog.isVisible():
            self.experiment_dialog.update_live_telemetry(
                az_speed / 6.0, az_q_current, az_d_current, az_power_state,
                self.recent_speed_statistics(),
            )
        if (self.electrical_calibration_dialog and
                self.electrical_calibration_dialog.isVisible()):
            self.electrical_calibration_dialog.refresh_view()

        rx_count = getattr(self, '_telemetry_rx_count', 0) + 1
        self._telemetry_rx_count = rx_count
        if rx_count == 1 or rx_count % 50 == 0:
            self.log_message(
                f"收到双轴遥测帧#{rx_count}: "
                f"AZ={az_speed:.3f}°/s, EL={el_speed:.3f}°/s, "
                f"SP Iq/Id={az_q_current:.3f}/{az_d_current:.3f}A, "
                f"FY Iq/Id={el_q_current:.3f}/{el_d_current:.3f}A"
            )
        return True

    def handle_health_report_frame(self, frame):
        """解析双轴控制器故障码和SSI通信健康状态。"""
        if len(frame) not in (24, 40, 57) or frame[-2:] != b'\x0D\x0A':
            return False
        checksum_index = len(frame) - 3
        calculated_checksum = sum(frame[2:checksum_index]) & 0xFF
        if calculated_checksum != frame[checksum_index]:
            self.log_message(
                "控制健康状态帧校验失败: "
                f"长度={len(frame)}, 计算=0x{calculated_checksum:02X}, "
                f"接收=0x{frame[checksum_index]:02X}, 原始={frame.hex().upper()}"
            )
            return False

        if len(frame) == 57:
            fault_codes = (frame[4], frame[5])
            frame_ages = (
                struct.unpack('<I', frame[6:10])[0],
                struct.unpack('<I', frame[10:14])[0],
            )
            start_error_counts = (
                struct.unpack('<I', frame[14:18])[0],
                struct.unpack('<I', frame[18:22])[0],
            )
            rejected_counts = (
                struct.unpack('<I', frame[22:26])[0],
                struct.unpack('<I', frame[26:30])[0],
            )
            spi_error_counts = (
                struct.unpack('<I', frame[30:34])[0],
                struct.unpack('<I', frame[34:38])[0],
            )
            self.last_rx_valid_frame_count = struct.unpack('<I', frame[38:42])[0]
            self.last_rx_invalid_frame_count = struct.unpack('<I', frame[42:46])[0]
            self.last_rx_dropped_frame_count = struct.unpack('<I', frame[46:50])[0]
            self.last_rx_uart_error_count = struct.unpack('<I', frame[50:54])[0]
        else:
            fault_codes = (frame[4], 0)
            frame_ages = (struct.unpack('<I', frame[5:9])[0], 0xFFFFFFFF)
            start_error_counts = (struct.unpack('<I', frame[9:13])[0], 0)
            rejected_counts = (struct.unpack('<I', frame[13:17])[0], 0)
            spi_error_counts = (struct.unpack('<I', frame[17:21])[0], 0)

        if "heartbeat_timer" in vars(self) and len(frame) == 57:
            for index, display in enumerate((self.lcd_az, self.lcd_el)):
                offline = fault_codes[index] == 4
                if offline:
                    self._offline_axes.add(index)
                else:
                    self._offline_axes.discard(index)
                    if (index in self._stop_pending and self._telemetry_power[index] == 0
                            and time.monotonic() - self._stop_pending[index] >= 0.05):
                        self._stop_pending.pop(index)
                        self.log_message(("方位", "俯仰")[index] + "轴收到停机状态回读")
                    if self._telemetry_power[index] is not None:
                        self.apply_axis_power_state(index, self._telemetry_power[index])
                self._telemetry_power[index] = None
                if offline or index in self._stop_pending:
                    if index == 0:
                        self.az_power_state = -2
                        self.device_power2_status = False
                    else:
                        self.el_power_state = -2
                        self.device_power_status = False
                    (self.start_2, self.start)[index].setText("状态未知" if offline else "停机待确认")
                    self.update_power_button_styles()
                stale = offline or frame_ages[index] > 5
                display.setEnabled(not stale)
                display.setToolTip("角度已过期，功率状态需现场确认" if stale else "")
                if stale:
                    display.display("----")
        self._last_health_time = time.monotonic()
        if vars(self).get("_link_stale", False):
            self.log_message("健康帧恢复，请核实状态后手动使能")
            self._link_stale = False
        previous_faults = (self.last_foc_fault_code, self.last_foc_fault_code_fy)
        self.last_foc_fault_code, self.last_foc_fault_code_fy = fault_codes
        self.last_ssi_frame_age_ms, self.last_ssi_frame_age_ms_fy = frame_ages
        self.last_ssi_start_error_count, self.last_ssi_start_error_count_fy = start_error_counts
        self.last_ssi_rejected_count, self.last_ssi_rejected_count_fy = rejected_counts
        self.last_ssi_spi_error_count, self.last_ssi_spi_error_count_fy = spi_error_counts
        if len(frame) == 40:
            self.last_rx_valid_frame_count = struct.unpack('<I', frame[21:25])[0]
            self.last_rx_invalid_frame_count = struct.unpack('<I', frame[25:29])[0]
            self.last_rx_dropped_frame_count = struct.unpack('<I', frame[29:33])[0]
            self.last_rx_uart_error_count = struct.unpack('<I', frame[33:37])[0]

        for axis_name, fault_code, previous_fault, frame_age_ms, start_errors, rejected_samples, spi_errors in zip(
                ("方位", "俯仰"), fault_codes, previous_faults, frame_ages,
                start_error_counts, rejected_counts, spi_error_counts):
            if fault_code == previous_fault or (previous_fault is None and fault_code == 0):
                continue
            fault_text = {
                0: "无故障",
                1: "开机等待SSI超时",
                2: "运行中SSI数据超时",
                3: "PWM启动失败",
                4: "RS485失联，实际功率状态未知",
                5: "相电流异常", 6: "母线电压异常",
                7: "控制中断停滞", 8: "标定超时", 9: "控制计算异常",
            }.get(fault_code, f"未知故障{fault_code}")
            if fault_code == 0:
                self.log_message(f"{axis_name}轴控制器故障状态已清除")
            else:
                age_text = "无有效帧" if frame_age_ms == 0xFFFFFFFF else f"帧龄={frame_age_ms} ms"
                self.log_message(
                    f"{axis_name}轴控制器告警: {fault_text}, {age_text}, "
                    f"启动错误={start_errors}, 拒绝样本={rejected_samples}, "
                    f"SPI错误={spi_errors}"
                )
        return True

    def stop_active_electrical_calibration(self):
        """在断开串口或退出前主动停掉已确认处于标定模式的轴。"""
        active_mask = int(self.electrical_calibration_status.get("active_mask", 0))
        stopped = False
        for axis, bit in ((0x00, 0x01), (0x01, 0x02)):
            if active_mask & bit:
                stopped = (
                    self.send_electrical_calibration_command(
                        ELECTRICAL_CALIBRATION_ACTION_STOP, axis, 0.0
                    ) or stopped
                )
        return stopped

    def toggle_connection(self):
        """切换连接状态"""
        selected_port = self.get_selected_port()

        if not selected_port:
            self.log_message("错误: 请先选择有效的串口")
            return

        if self.is_connected:
            # 断开连接
            if self.experiment_sweep_is_running():
                self.stop_experiment_sweep()
            if self.learning_is_running():
                self.pause_learning_feedforward()
            self.stop_active_electrical_calibration()
            if self.disconnect_serial():
                self.is_connected = False
                self.az_power_state = 0
                self.el_power_state = 0
                self.device_power2_status = False
                self.device_power_status = False
                self.start_2.setText("开机方位")
                self.start.setText("开机俯仰")
                self.update_power_button_styles()
                self.btn_sync_target.setEnabled(False)
                self.btn_connect.setText("连接设备")
                self.btn_connect.setStyleSheet("""
                    background-color: #35414c;
                    border: 1px solid #52616e;
                    color: #f1f5f8;
                """)
                self.update_feature_buttons()
                if self.experiment_dialog:
                    self.experiment_dialog.set_connected(False)
                if self.electrical_calibration_dialog:
                    self.electrical_calibration_dialog.set_connected(False)
                self.log_message("设备连接已断开")
            else:
                self.log_message("断开连接失败")
        else:
            # 建立连接
            if self.connect_serial(selected_port):
                self.is_connected = True
                self.send_heartbeat()
                self.heartbeat_timer.start()
                self.btn_sync_target.setEnabled(True)
                self.btn_connect.setText("断开连接")
                self.btn_connect.setStyleSheet("""
                    background-color: #23875f;
                    border: 1px solid #48b987;
                    color: white;
                    font-weight: bold;
                """)
                self.update_feature_buttons()
                if self.experiment_dialog:
                    self.experiment_dialog.set_connected(True)
                if self.electrical_calibration_dialog:
                    self.electrical_calibration_dialog.set_connected(True)
                self.log_message("设备连接成功")
                QTimer.singleShot(100, self.request_target_angles)
                QTimer.singleShot(
                    180, lambda: self.request_experiment_status(manual=False)
                )
                QTimer.singleShot(
                    240, lambda: self.request_lff_status(manual=False)
                )
                QTimer.singleShot(
                    320,
                    lambda: self.request_electrical_calibration_status(False),
                )
            else:
                self.log_message("设备连接失败")

    def calculate_checksum(self, data):
        """计算8位校验和"""
        return sum(data) & 0xFF

    def emergency1_stop(self):
        """俯仰停机"""
        self._send_axis_power_command(0x01, False)

    def power1_on(self):
        self._send_axis_power_command(0x01, True)

    def power2_on(self):
        self._send_axis_power_command(0x00, True)

    def emergency2_stop(self):
        if self.experiment_sweep_is_running():
            self.stop_experiment_sweep()
        if self.learning_is_running():
            self.pause_learning_feedforward()
        self._send_axis_power_command(0x00, False)

    def _send_axis_power_command(self, axis, enable):
        try:
            axis_name = "方位" if axis == 0x00 else "俯仰"
            action = "开机" if enable else "停机"
            if not self.is_connected:
                self.log_message(f"串口未连接，无法发送{axis_name}轴{action}指令")
                return False
            if enable and (axis in self._stop_pending or axis in self._offline_axes):
                self.log_message(f"{axis_name}轴未确认停机或离线，暂不使能")
                return False
            cmd_bytes = [0x01 if enable else 0x00, axis]
            checksum = self.calculate_checksum(cmd_bytes)
            command = bytes([0xA5, 0x5A] + cmd_bytes + [checksum, 0x0D, 0x0A])
            if self.send_serial_data(command):
                if not enable:
                    self._stop_pending[axis] = time.monotonic()
                    self._telemetry_power[axis] = None
                if axis == 0x00:
                    self.az_power_state = -1 if enable else -2
                    self.device_power2_status = False
                    self.start_2.setText("开机请求中" if enable else "停机待确认")
                else:
                    self.el_power_state = -1 if enable else -2
                    self.device_power_status = False
                    self.start.setText("开机请求中" if enable else "停机待确认")
                self.update_power_button_styles()
                self.log_message(
                    f"{axis_name}轴{action}指令已发送: {command.hex().upper()}"
                )
                if enable:
                    self.target_sync_valid = False
                    QTimer.singleShot(100, self.request_target_angles)
                    QTimer.singleShot(300, self.request_target_angles)
                return True
            self.log_message(f"{axis_name}轴{action}指令发送失败")
            return False
        except Exception as e:
            axis_name = "方位" if axis == 0x00 else "俯仰"
            action = "开机" if enable else "停机"
            self.log_message(f"{axis_name}轴{action}失败: {str(e)}")
            return False

    def open_video(self):
        """切换到图像跟踪模式"""
        if not self.is_connected:
            self.log_message("错误：串口未连接，无法切换到图像跟踪模式")
            return
        if self.current_mode == "tracking":
            self.log_message("已经处于图像跟踪模式")
            return
        if not self.send_tracking_enable(True):
            return
        self.current_mode = "tracking"
        self.update_all_mode_buttons_status()

        # 切换绘图模式
        self.switch_plot_mode('tracking')

        self.update_feature_buttons()

        # ✅ 更新手动面板控件状态（如果手动面板已打开）
        if self.second_window and self.second_window.isVisible():
            self.second_window.update_controls_by_mode()

        if (self.video_url_input.text().strip() and
                not (self.video_worker and self.video_worker.isRunning())):
            self.start_video_stream()

        self.log_message("切换到图像跟踪模式")

    def send_tracking_enable(self, enabled):
        if not self.is_connected:
            self.log_message("错误：串口未连接，无法切换跟踪状态")
            return False
        command = build_tracking_enable_command(enabled)
        if not self.send_serial_data(command):
            self.log_message("跟踪模式开关指令发送失败")
            return False
        self.log_message("下位机跟踪控制已开启" if enabled
                         else "下位机跟踪控制已关闭")
        return True

    def reset_turntable(self):
        """切换到伺服模式"""
        if self.current_mode == "servo":
            self.log_message("已经处于伺服控制模式")
            return

        if not self.send_tracking_enable(False):
            return

        self.current_mode = "servo"
        self.update_all_mode_buttons_status()

        # 切换绘图模式
        self.switch_plot_mode('servo')

        self.update_feature_buttons()

        # ✅ 更新手动面板控件状态（如果手动面板已打开）
        if self.second_window and self.second_window.isVisible():
            self.second_window.update_controls_by_mode()

        self.log_message("切换到伺服控制模式")

    def update_feature_buttons(self):
        """根据开关状态更新按钮颜色和可用性"""

        def set_button_style(button, on):
            if not self.is_connected:
                button.setEnabled(False)
                button.setStyleSheet("""
                    background-color: #272d33;
                    color: #7e8993;
                    border: 1px solid #343c44;
                """)

            elif self.current_mode in ["servo", "tracking"]:
                button.setEnabled(True)
                if on:
                    button.setStyleSheet("""
                        background-color: #23875f;
                        color: white;
                        border: 1px solid #48b987;
                        font-weight: bold;
                    """)
                else:
                    button.setStyleSheet("""
                        background-color: #35414c;
                        color: #dce3ea;
                        border: 1px solid #52616e;
                    """)
            else:
                button.setEnabled(False)
                button.setStyleSheet("""
                    background-color: #272d33;
                    color: #7e8993;
                    border: 1px solid #343c44;
                """)


        set_button_style(self.video1, self.visible_light_on)  # 可见光按钮
        set_button_style(self.video2, self.infrared_on)  # 红外按钮
        set_button_style(self.video3, self.laser_on)  # 激光测距按钮

    def send_feature_command(self, feature_name, turn_on):
        """发送功能开关指令，feature_name: 'visible_light','infrared','laser'"""
        if self.current_mode == "tracking":
            feature_code_map = {
                'visible_light': 0x00,
                'infrared': 0x01,
                'laser': 0x02
            }
        else:
            feature_code_map = {
                'visible_light': 0x03,
                'infrared': 0x04,
                'laser': 0x05
            }
        if feature_name not in feature_code_map:
            self.log_message(f"未知功能名: {feature_name}")
            return

        feature_code = feature_code_map[feature_name]

        try:
            data = bytearray()
            data.append(0xA5)
            data.append(0x5A)

            if self.current_mode == "tracking":
                data.append(0x03)
            elif self.current_mode == "servo":
                data.append(0x02)
            else:
                self.log_message(f"当前模式不支持{feature_name}操作")
                return

            data.append(feature_code)
            data.append(0x01 if turn_on else 0x00)

            checksum = sum(data[2:]) & 0xFF
            data.append(checksum)
            data += b'\x0D\x0A'

            if self.send_serial_data(data):
                status = "开启" if turn_on else "关闭"
                feature_names = {
                    'visible_light': '可见光',
                    'infrared': '红外',
                    'laser': '激光测距'
                }
                self.log_message(f"{feature_names[feature_name]}功能{status}成功，发送数据: {data.hex().upper()}")
            else:
                self.log_message(f"{feature_name}功能指令发送失败")

        except Exception as e:
            self.log_message(f"发送{feature_name}指令异常: {e}")

    def on_visible_light_clicked(self):
        if not self.is_connected:
            self.log_message("错误：串口未连接")
            return

        if self.current_mode not in ["servo", "tracking"]:
            self.log_message("当前模式不支持可见光操作")
            return

        # 切换状态
        self.visible_light_on = not self.visible_light_on
        self.update_feature_buttons()
        self.send_feature_command("visible_light", self.visible_light_on)

    def on_infrared_clicked(self):
        if not self.is_connected:
            self.log_message("错误：串口未连接")
            return

        if self.current_mode not in ["servo", "tracking"]:
            self.log_message("当前模式不支持红外操作")
            return

        # 切换状态
        self.infrared_on = not self.infrared_on
        self.update_feature_buttons()
        self.send_feature_command("infrared", self.infrared_on)

    def on_laser_ranging_clicked(self):
        if not self.is_connected:
            self.log_message("错误：串口未连接")
            return

        if self.current_mode not in ["servo", "tracking"]:
            self.log_message("当前模式不支持激光测距操作")
            return

        # 切换状态
        self.laser_on = not self.laser_on
        self.update_feature_buttons()
        self.send_feature_command("laser", self.laser_on)

    def closeEvent(self, event):
        """窗口关闭事件，确保串口正确关闭"""
        try:
            self.stop_video_stream()
            if self.is_connected and self.serial_connection:
                if self.current_mode == "tracking":
                    self.send_tracking_enable(False)
                if self.experiment_sweep_is_running():
                    self.stop_experiment_sweep()
                if self.learning_is_running():
                    self.pause_learning_feedforward()
                self.stop_active_electrical_calibration()
                self.disconnect_serial()
                self.log_message("程序退出，串口连接已关闭")
        except Exception as e:
            print(f"关闭串口时发生错误: {str(e)}")
        finally:
            try:
                self.video_control_socket.close()
            except Exception:
                pass
            event.accept()

if __name__ == '__main__':
        app = QApplication(sys.argv)
        window = MainWindow()
        window.show()
        sys.exit(app.exec_())
