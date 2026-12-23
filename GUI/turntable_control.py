"""Dual-Axis Photoelectric Turntable Host Control UI (V3.0 + Phase 2 Reliability).

Combines the modern V3 dark aerospace interface with the complete Phase 2
serial protocol, link-health supervision, raw serial evidence capture,
PID tuning, Position-Domain Experiment / ESO / LFF / Sweep, and Dual-Axis
Electrical Angle & ADC Current Calibration.
"""

import csv
import math
import socket
import struct
import sys
import time
from datetime import datetime
from pathlib import Path
from urllib.parse import urlsplit

import numpy as np
import pyqtgraph as pg
import pyqtgraph.exporters
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QFrame, QLabel, QPushButton,
    QVBoxLayout, QHBoxLayout, QGridLayout, QSplitter, QComboBox,
    QDoubleSpinBox, QSpinBox, QLineEdit, QTextEdit, QTabWidget,
    QButtonGroup, QCheckBox, QFileDialog
)

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

from legacy_stream import extract
from serial_evidence import open_capture, record
from theme import APP_STYLESHEET
from protocol import (
    FY_SOFT_LIMIT_MIN_DEG,
    FY_SOFT_LIMIT_MAX_DEG,
    get_fy_soft_limits,
    set_fy_soft_limits,
    normalize_angle_deg,
    fy_angle_inside_limit,
    clamp_fy_target_angle,
    fy_limited_angle_error,
    build_axis_power_frame,
    build_tracking_enable_command,
    build_dual_angle_frame,
    build_single_angle_frame,
    build_speed_frame,
    build_target_query_frame,
    build_pid_query_frame,
    build_pid_set_frame,
    build_payload_feature_frame,
    ELECTRICAL_CALIBRATION_ACTION_START,
    ELECTRICAL_CALIBRATION_ACTION_CAPTURE,
    ELECTRICAL_CALIBRATION_ACTION_STOP,
    ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET,
    ELECTRICAL_CALIBRATION_ACTION_NAMES,
    FOC_FAULT_NAMES,
    build_electrical_calibration_command,
    build_electrical_calibration_query_frame,
    build_adc_phase_current_query_frame,
    build_adc_current_offset_calibration_frame,
    parse_adc_phase_current_report_frame,
    parse_electrical_calibration_report_frame,
    EXPERIMENT_MODE_NAMES,
    EXPERIMENT_SWEEP_STATE_NAMES,
    build_experiment_config_frame,
    build_experiment_query_frame,
    parse_experiment_report_frame,
    build_eso_config_frame,
    build_eso_query_frame,
    parse_eso_report_frame,
    build_lff_query_frame,
    parse_lff_report_frame,
    build_lff_order_query_frame,
    parse_lff_order_report_frame,
    build_lff_table_query_frame,
    parse_lff_table_report_frame,
    build_sweep_result_query_frame,
    parse_sweep_result_report_frame,
    CONFIG_ACTION_NAMES,
    build_config_query_frame,
    build_config_save_flash_frame,
    build_config_reset_flash_frame,
    build_fy_limits_set_frame,
    parse_config_report_frame,
)
from widgets import (
    DualAxisAttitudeWidget,
    SmartVideoCanvas,
    VideoStreamWorker,
)
from dialogs import (
    PidTuningDialog,
    ExperimentControlDialog,
    ElectricalCalibrationDialog,
    SystemConfigDialog,
)


def make_card(parent=None):
    card = QFrame(parent)
    card.setProperty("card", True)
    return card


def make_subcard(parent=None):
    card = QFrame(parent)
    card.setProperty("subcard", True)
    return card


def section_title(text, parent=None):
    lbl = QLabel(text, parent)
    lbl.setProperty("sectionTitle", True)
    return lbl


class MainWindow(QMainWindow):
    TRAJECTORY_SHAPES = (
        ("figure8", "8 字复合轨迹 (Lissajous)"),
        ("circle", "圆周扫描轨迹 (Circle)"),
        ("az_sine", "水平正弦摇摆 (AZ Sine)"),
        ("el_sine", "俯仰正弦摇摆 (EL Sine)"),
    )

    def __init__(self):
        super().__init__()
        self.setWindowTitle("光电双轴转台测控系统 V3.0 (Phase 2)")
        self.resize(1460, 880)
        self.setMinimumSize(1240, 760)
        self.setStyleSheet(APP_STYLESHEET)

        # Serial & Phase 2 link supervision state
        self.serial_connection = None
        self.is_connected = False
        self._capture = None
        self._serial_buffer = b""
        self._discarded_bytes = 0
        self._position_pending = False
        self._serial_raw_count = 0
        self._servo_rx_count = 0
        self._telemetry_rx_count = 0
        self._telemetry_start_time = None
        self._last_telemetry_time = None
        self._last_health_time = None
        self._link_stale = False
        self._offline_axes = set()
        self._stop_pending = {}
        self._telemetry_power = [None, None]
        self._pending_by_axis = {}
        self._speed_command_sequence = 0
        self._last_speed_ack_sequence = 0
        self._pending_speed_target = None
        self._pending_speed_axis = None
        self._speed_command_comm_baseline = None

        # Health & fault counters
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
        self.last_rx_valid_frame_count = 0
        self.last_rx_invalid_frame_count = 0
        self.last_rx_dropped_frame_count = 0
        self.last_rx_uart_error_count = 0
        self.last_confirmed_speed_target = None
        self.last_confirmed_control_mode = None
        self.last_confirmed_vbus = None
        self.last_confirmed_iq_target = None

        # Video & UDP ROI
        self.video_worker = None
        self._last_video_error = None
        self._close_after_video = False
        self.video_board_ip = None
        self.video_udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        # Motion & Servo state
        self.current_mode = "servo"  # "servo" | "tracking"
        self.az_power_state = 2      # offline sim starts enabled; real connect reads hardware state
        self.el_power_state = 2
        self.device_power2_status = True
        self.device_power_status = True
        self._az_display_stale = False
        self._el_display_stale = False

        self.current_az_actual = 245.0
        self.current_el_actual = 12.0
        self.current_az_target = 245.0
        self.current_el_target = 12.0
        self.target_sync_valid = False
        self.current_az_speed_target = 0.0
        self.current_el_speed_target = 0.0
        self.last_az_speed_deg_s = 0.0
        self.last_el_speed_deg_s = 0.0
        self.last_q_current_a = 0.08
        self.last_d_current_a = 0.00
        self.last_el_q_current_a = 0.05
        self.last_el_d_current_a = 0.00
        self._sim_az_speed_mode = False
        self._sim_el_speed_mode = False
        self.step_size = 5.0
        self._recent_speed_samples = []

        # PID, Experiment, ESO, LFF & Calibration state caches
        self.pid_cache = {}
        self.init_pid_cache_defaults()
        self.experiment_status = {}
        self._last_experiment_status_key = None
        self.experiment_results = {}
        self._pending_experiment_result_orders = set()
        self._last_sweep_start_order = 1
        self._last_sweep_end_order = 12
        self._experiment_poll_counter = 0

        self.eso_status = {}
        self._last_eso_status_key = None

        self.lff_status = {}
        self._last_lff_status_key = None
        self.lff_update_metadata = {}
        self.lff_order_results = {}
        self._pending_lff_order_keys = set()
        self._last_auto_lff_order_update = 0
        self.lff_table_values = {}
        self.lff_table_dc_current_a = 0.0
        self._pending_lff_table_bins = set()

        self.electrical_calibration_status = {}
        self.adc_phase_current_status = {}
        self._last_calibration_result_key = None

        # Virtual Trajectory Generator state (OFF by default)
        self.vtraj_active = False
        self.vtraj_t = 0.0
        self._vtraj_tx_tick = 0
        self.vtraj_center_az = 245.0
        self.vtraj_center_el = 12.0
        self.vtraj_ramp_sec = 1.5

        # Plot state & full telemetry buffers (53-column compatible)
        self.plot_channel = "position"  # "position" | "velocity" | "current"
        self.speed_unit = "deg_s"       # "deg_s" | "rpm"
        self.max_points = 1000
        self._sim_t = 0.0
        self._init_telemetry_buffers()

        # Secondary dialogs
        self.pid_dialog = None
        self.experiment_dialog = None
        self.electrical_calibration_dialog = None
        self.config_dialog = None
        self.config_status = {}

        # Build UI
        self._build_ui()
        self.refresh_ports()
        self._sync_hud()
        self._update_health_pill()
        self._update_power_pills()

        # Serial polling timer (20 ms)
        self.serial_timer = QTimer(self)
        self.serial_timer.setInterval(20)
        self.serial_timer.timeout.connect(self.read_serial_data)
        self.serial_timer.start()

        # Phase 2 Host Lease Heartbeat timer (250 ms, started on serial connect)
        self.heartbeat_timer = QTimer(self)
        self.heartbeat_timer.setInterval(250)
        self.heartbeat_timer.timeout.connect(self.send_heartbeat)

        # Experiment/ESO/LFF polling timer (100 ms when dialog is visible)
        self.experiment_poll_timer = QTimer(self)
        self.experiment_poll_timer.setInterval(100)
        self.experiment_poll_timer.timeout.connect(self.poll_experiment_status)
        self.experiment_poll_timer.start()

        # Main 20 Hz control & offline simulation loop
        self.ctrl_timer = QTimer(self)
        self.ctrl_timer.setInterval(50)
        self.ctrl_timer.timeout.connect(self._on_control_tick)
        self.ctrl_timer.start()

        self.log_success("系统初始化完成（Phase 2 通信加固已就绪；未连接串口时运行离线仿真）")

    # ------------------------------------------------------------------
    # Telemetry Buffers (Full Phase 2 / ESO / LFF CSV Compatibility)
    # ------------------------------------------------------------------
    def _init_telemetry_buffers(self):
        self.time_data = []
        self.az_actual_data = []
        self.el_actual_data = []
        self.az_target_data = []
        self.el_target_data = []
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

    def _all_telemetry_lists(self):
        return (
            self.time_data, self.az_actual_data, self.el_actual_data,
            self.az_target_data, self.el_target_data,
            self.az_error_data, self.el_error_data,
            self.az_speed_data, self.el_speed_data,
            self.iq_current_data_sp, self.id_current_data_sp,
            self.iq_current_data_fy, self.id_current_data_fy,
            self.experiment_mode_data, self.iq_feedback_data,
            self.iq_fixed_ff_data, self.iq_learning_ff_data,
            self.iq_eso_raw_data, self.iq_eso_data, self.iq_composite_data,
            self.eso_bandwidth_data, self.eso_gain_data,
            self.eso_current_limit_data, self.eso_z1_data, self.eso_z2_data,
            self.eso_speed_error_data, self.eso_residual_torque_data,
            self.eso_saturated_data, self.eso_saturation_ratio_data,
            self.lff_learning_requested_data, self.lff_learning_active_data,
            self.lff_learning_mode_data, self.lff_revolution_count_data,
            self.lff_covered_revolution_count_data, self.lff_update_count_data,
            self.lff_dropped_revolution_count_data, self.lff_last_coverage_data,
            self.lff_rho_mean_data, self.lff_selected_order_count_data,
            self.lff_table_rms_current_data, self.lff_table_peak_current_data,
            self.lff_current_bin_data, self.lff_learning_frozen_data,
            self.lff_global_rho_data, self.lff_learning_dc_current_data,
            self.lff_learning_ac_current_data, self.lff_table_mean_current_data,
            self.lff_training_noise_current_data,
            self.lff_training_noise_amplitude_data,
            self.lff_training_noise_seed_data,
            self.lff_training_noise_enabled_data,
        )

    def trim_plot_data(self):
        limit = int(self.max_points)
        if limit <= 0 or len(self.time_data) <= limit:
            return
        excess = len(self.time_data) - limit
        for series in self._all_telemetry_lists():
            if len(series) > limit:
                del series[:excess]

    # ------------------------------------------------------------------
    # UI Construction (V3 Modern Dark Aerospace Layout + Health Pill)
    # ------------------------------------------------------------------
    def _build_ui(self):
        central = QWidget(self)
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        root.addWidget(self._build_topbar())

        body = QWidget(central)
        body_layout = QHBoxLayout(body)
        body_layout.setContentsMargins(12, 12, 12, 12)
        body_layout.setSpacing(10)

        main_splitter = QSplitter(Qt.Horizontal, body)
        main_splitter.setChildrenCollapsible(False)

        left_pane = self._build_left_pane()
        right_pane = self._build_right_pane()
        right_pane.setMinimumWidth(445)
        right_pane.setMaximumWidth(540)

        main_splitter.addWidget(left_pane)
        main_splitter.addWidget(right_pane)
        main_splitter.setStretchFactor(0, 3)
        main_splitter.setStretchFactor(1, 2)
        main_splitter.setSizes([880, 490])

        body_layout.addWidget(main_splitter)
        root.addWidget(body, 1)

    def _build_topbar(self):
        bar = QFrame(self)
        bar.setObjectName("TopBar")
        bar.setFixedHeight(56)
        layout = QHBoxLayout(bar)
        layout.setContentsMargins(16, 8, 16, 8)
        layout.setSpacing(8)

        # Brand title
        brand_col = QVBoxLayout()
        brand_col.setSpacing(0)
        t_lbl = QLabel("光电双轴转台测控系统", bar)
        t_lbl.setObjectName("AppTitle")
        s_lbl = QLabel("DUAL-AXIS GIMBAL CONTROL  ·  V3.0 PHASE-2", bar)
        s_lbl.setObjectName("AppSubtitle")
        brand_col.addWidget(t_lbl)
        brand_col.addWidget(s_lbl)
        layout.addLayout(brand_col)

        layout.addSpacing(8)

        # Mode segmented switcher
        self.mode_group = QButtonGroup(self)
        self.btn_mode_servo = QPushButton("伺服控制", bar)
        self.btn_mode_track = QPushButton("视觉目标跟踪", bar)
        for btn in (self.btn_mode_servo, self.btn_mode_track):
            btn.setCheckable(True)
            btn.setProperty("toggle", True)
            self.mode_group.addButton(btn)
            layout.addWidget(btn)
        self.btn_mode_servo.setChecked(True)
        self.btn_mode_servo.clicked.connect(lambda: self._set_mode("servo"))
        self.btn_mode_track.clicked.connect(lambda: self._set_mode("tracking"))

        layout.addStretch(1)

        # Connection + Phase 2 Health Status Pills
        self.lbl_conn_pill = QLabel("离线仿真", bar)
        self.lbl_conn_pill.setProperty("pill", "warn")
        layout.addWidget(self.lbl_conn_pill)

        self.lbl_health_pill = QLabel("链路待机", bar)
        self.lbl_health_pill.setProperty("pill", "idle")
        layout.addWidget(self.lbl_health_pill)

        self.combo_port = QComboBox(bar)
        self.combo_port.setMinimumWidth(105)
        self.btn_refresh = QPushButton("刷新", bar)
        self.btn_refresh.setProperty("variant", "ghost")
        self.btn_connect = QPushButton("连接串口", bar)
        self.btn_connect.setProperty("variant", "primary")
        self.btn_connect.setMinimumWidth(84)

        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.btn_connect.clicked.connect(self.toggle_connection)

        layout.addWidget(self.combo_port)
        layout.addWidget(self.btn_refresh)
        layout.addWidget(self.btn_connect)

        layout.addSpacing(4)

        # Dual-Axis Power Enable Pills
        self.btn_power_az = QPushButton("● 方位已使能", bar)
        self.btn_power_az.setCheckable(True)
        self.btn_power_az.setChecked(True)
        self.btn_power_az.setProperty("powerToggle", True)
        self.btn_power_az.clicked.connect(self._toggle_az_power)

        self.btn_power_el = QPushButton("● 俯仰已使能", bar)
        self.btn_power_el.setCheckable(True)
        self.btn_power_el.setChecked(True)
        self.btn_power_el.setProperty("powerToggle", True)
        self.btn_power_el.clicked.connect(self._toggle_el_power)

        layout.addWidget(self.btn_power_az)
        layout.addWidget(self.btn_power_el)

        layout.addSpacing(2)

        # Prominent E-STOP
        self.btn_estop = QPushButton("急停 E-STOP", bar)
        self.btn_estop.setProperty("variant", "danger")
        self.btn_estop.setMinimumWidth(100)
        self.btn_estop.clicked.connect(self._emergency_stop)
        layout.addWidget(self.btn_estop)

        return bar

    def _build_left_pane(self):
        splitter = QSplitter(Qt.Vertical, self)
        splitter.setChildrenCollapsible(False)
        splitter.addWidget(self._build_video_card())
        splitter.addWidget(self._build_plot_card())
        splitter.setStretchFactor(0, 11)
        splitter.setStretchFactor(1, 9)
        splitter.setSizes([430, 350])
        return splitter

    def _build_video_card(self):
        card = make_card(self)
        layout = QVBoxLayout(card)
        layout.setContentsMargins(12, 10, 12, 12)
        layout.setSpacing(8)

        hdr = QHBoxLayout()
        hdr.setSpacing(8)
        hdr.addWidget(section_title("实时视频与光电载荷", card))

        self.lbl_video_pill = QLabel("待机画面", card)
        self.lbl_video_pill.setProperty("pill", "idle")
        hdr.addWidget(self.lbl_video_pill)
        hdr.addStretch(1)

        self.btn_vtraj_quick = QPushButton("◎ 虚拟轨迹", card)
        self.btn_vtraj_quick.setCheckable(True)
        self.btn_vtraj_quick.setChecked(False)
        self.btn_vtraj_quick.setProperty("virtualToggle", True)
        self.btn_vtraj_quick.setToolTip("开启/关闭虚拟目标轨迹（连接真实转台时同样可驱动转台连续跟踪）")
        self.btn_vtraj_quick.clicked.connect(self._on_quick_vtraj_toggled)
        hdr.addWidget(self.btn_vtraj_quick)

        self.btn_vis = QPushButton("可见光", card)
        self.btn_ir = QPushButton("红外", card)
        self.btn_laser = QPushButton("激光测距", card)
        for btn, key in ((self.btn_vis, "visible_light"), (self.btn_ir, "infrared"), (self.btn_laser, "laser")):
            btn.setCheckable(True)
            btn.setProperty("chip", True)
            btn.clicked.connect(lambda checked, k=key: self._on_payload_toggled(k, checked))
            hdr.addWidget(btn)
        self.btn_vis.setChecked(True)

        self.btn_video_cfg = QPushButton("视频源 ▾", card)
        self.btn_video_cfg.setCheckable(True)
        self.btn_video_cfg.setProperty("variant", "ghost")
        self.btn_video_cfg.toggled.connect(self._toggle_video_cfg_bar)
        hdr.addWidget(self.btn_video_cfg)

        self.btn_video_conn = QPushButton("连接视频", card)
        self.btn_video_conn.setProperty("variant", "primary")
        self.btn_video_conn.clicked.connect(self._toggle_video_stream)
        hdr.addWidget(self.btn_video_conn)
        layout.addLayout(hdr)

        # Collapsible RK3588 video stream settings bar
        self.video_cfg_bar = make_subcard(card)
        cfg_layout = QHBoxLayout(self.video_cfg_bar)
        cfg_layout.setContentsMargins(10, 6, 10, 6)
        cfg_layout.setSpacing(8)
        cfg_layout.addWidget(QLabel("RK3588 IP:"))
        self.input_video_ip = QLineEdit("192.168.110.68", self.video_cfg_bar)
        self.input_video_ip.setPlaceholderText("IPv4 或完整视频流 URL")
        self.input_video_ip.setToolTip("仅输入 IP 时使用视频端口和 /stream.mjpg，完整 URL 使用自带端口")
        self.input_video_ip.setMinimumWidth(130)
        cfg_layout.addWidget(self.input_video_ip, 1)
        cfg_layout.addWidget(QLabel("视频端口:"))
        self.spin_video_port = QSpinBox(self.video_cfg_bar)
        self.spin_video_port.setRange(1, 65535)
        self.spin_video_port.setValue(8080)
        cfg_layout.addWidget(self.spin_video_port)
        cfg_layout.addWidget(QLabel("控制端口:"))
        self.spin_ctrl_port = QSpinBox(self.video_cfg_bar)
        self.spin_ctrl_port.setRange(1, 65535)
        self.spin_ctrl_port.setValue(12345)
        cfg_layout.addWidget(self.spin_ctrl_port)
        self.video_cfg_bar.setVisible(False)
        layout.addWidget(self.video_cfg_bar)

        self.video_canvas = SmartVideoCanvas(card)
        self.video_canvas.roi_selected.connect(self._on_roi_selected)
        layout.addWidget(self.video_canvas, 1)

        actions = QHBoxLayout()
        actions.setSpacing(6)
        self.btn_video_track = QPushButton("开始跟踪", card)
        self.btn_video_track.setToolTip("框选目标，待画面显示 READY 后请求 RK3588 开始跟踪。自动变焦由板端配置。")
        self.btn_video_track.clicked.connect(lambda: self._send_video_command("TRACK", "已发送开始跟踪请求"))
        actions.addWidget(self.btn_video_track)
        self.btn_clear_roi = QPushButton("清除目标", card)
        self.btn_clear_roi.setProperty("variant", "ghost")
        self.btn_clear_roi.clicked.connect(self._clear_roi)
        actions.addWidget(self.btn_clear_roi)
        actions.addStretch(1)

        self.btn_video_zoom_in = QPushButton("变焦 +", card)
        self.btn_video_zoom_out = QPushButton("变焦 −", card)
        self.btn_video_zoom_stop = QPushButton("停止变焦", card)
        for button, command in ((self.btn_video_zoom_in, "ZOOM_IN"),
                                (self.btn_video_zoom_out, "ZOOM_OUT"),
                                (self.btn_video_zoom_stop, "ZOOM_STOP")):
            button.setToolTip("手动变焦会暂停 RK3588 自动变焦")
            button.clicked.connect(lambda _, cmd=command, btn=button: self._send_video_command(
                cmd, f"已发送视频控制请求 · {btn.text()}"))
            actions.addWidget(button)
        actions.addStretch(1)

        self.video_fps_label = QLabel(card)
        self.video_fps_label.setProperty("monoValue", True)
        self.video_fps_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        self.video_fps_label.setMinimumWidth(76)
        self.video_fps_label.setToolTip("上位机实际显示帧率")
        actions.addWidget(self.video_fps_label)
        layout.addLayout(actions)
        self._reset_video_display()


        return card

    def _build_plot_card(self):
        card = make_card(self)
        layout = QVBoxLayout(card)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(8)

        bar = QHBoxLayout()
        bar.setSpacing(6)
        bar.addWidget(section_title("实时遥测波形", card))
        bar.addSpacing(6)

        self.plot_group = QButtonGroup(self)
        self.btn_plt_pos = QPushButton("位置 (°)", card)
        self.btn_plt_vel = QPushButton("速度", card)
        self.btn_plt_cur = QPushButton("电流 (A)", card)
        for btn, ch in ((self.btn_plt_pos, "position"), (self.btn_plt_vel, "velocity"), (self.btn_plt_cur, "current")):
            btn.setCheckable(True)
            btn.setProperty("chip", True)
            self.plot_group.addButton(btn)
            btn.clicked.connect(lambda _, c=ch: self._set_plot_channel(c))
            bar.addWidget(btn)
        self.btn_plt_pos.setChecked(True)

        self.combo_speed_unit = QComboBox(card)
        self.combo_speed_unit.addItem("°/s", "deg_s")
        self.combo_speed_unit.addItem("RPM", "rpm")
        self.combo_speed_unit.setFixedWidth(74)
        self.combo_speed_unit.setVisible(False)
        self.combo_speed_unit.currentIndexChanged.connect(self._on_speed_unit_changed)
        bar.addWidget(self.combo_speed_unit)

        bar.addStretch(1)

        btn_fit = QPushButton("自动适配", card)
        btn_fit.setProperty("variant", "ghost")
        btn_fit.clicked.connect(self._auto_fit_plot)
        btn_save_img = QPushButton("截图", card)
        btn_save_img.setProperty("variant", "ghost")
        btn_save_img.clicked.connect(self.save_plot)
        btn_clear = QPushButton("清空", card)
        btn_clear.setProperty("variant", "ghost")
        btn_clear.clicked.connect(self.clear_plot_data)
        btn_export = QPushButton("导出 CSV", card)
        btn_export.setProperty("variant", "ghost")
        btn_export.clicked.connect(self.export_data)

        for b in (btn_fit, btn_save_img, btn_clear, btn_export):
            bar.addWidget(b)
        layout.addLayout(bar)

        pg.setConfigOptions(antialias=True)
        self.plot_widget = pg.PlotWidget(card)
        self.plot_widget.setBackground("#0B1016")
        self.plot_widget.showGrid(x=True, y=True, alpha=0.16)
        axis_font = QFont("Consolas", 9)
        for axis_name in ("left", "bottom"):
            ax = self.plot_widget.getAxis(axis_name)
            ax.setTickFont(axis_font)
            ax.setPen(pg.mkPen("#334457"))
            ax.setTextPen(pg.mkPen("#94A3B8"))
        self.plot_widget.setLabel("bottom", "时间", units="s", color="#94A3B8")
        self._rebuild_curves()
        layout.addWidget(self.plot_widget, 1)

        return card

    def _build_right_pane(self):
        pane = QWidget(self)
        layout = QVBoxLayout(pane)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(10)

        layout.addWidget(self._build_telemetry_card())
        layout.addWidget(self._build_control_card())
        layout.addWidget(self._build_tools_card())
        layout.addWidget(self._build_log_card(), 1)
        return pane

    def _build_telemetry_card(self):
        card = make_card(self)
        outer = QVBoxLayout(card)
        outer.setContentsMargins(14, 10, 14, 12)
        outer.setSpacing(8)

        hdr = QHBoxLayout()
        hdr.addWidget(section_title("双轴姿态与实时遥测", card))
        hdr.addStretch(1)
        self.lbl_fy_limit = QLabel("", card)
        self.lbl_fy_limit.setProperty("caption", True)
        self._refresh_fy_limit_ui()
        hdr.addWidget(self.lbl_fy_limit)
        outer.addLayout(hdr)

        row = QHBoxLayout()
        row.setSpacing(12)

        self.attitude_gauge = DualAxisAttitudeWidget(card)
        row.addWidget(self.attitude_gauge)

        readout_col = QVBoxLayout()
        readout_col.setSpacing(8)

        # Azimuth subcard
        az_box = make_subcard(card)
        az_l = QVBoxLayout(az_box)
        az_l.setContentsMargins(12, 8, 12, 8)
        az_l.setSpacing(2)
        az_top = QHBoxLayout()
        az_name = QLabel("方位轴  AZ (SP)", az_box)
        az_name.setProperty("muted", True)
        self.lbl_az_meta = QLabel("0.0 °/s · Iq 0.08A", az_box)
        self.lbl_az_meta.setProperty("caption", True)
        az_top.addWidget(az_name)
        az_top.addStretch(1)
        az_top.addWidget(self.lbl_az_meta)
        self.lbl_az_val = QLabel("245.00°", az_box)
        self.lbl_az_val.setProperty("readoutAz", True)
        az_l.addLayout(az_top)
        az_l.addWidget(self.lbl_az_val)
        readout_col.addWidget(az_box)

        # Elevation subcard
        el_box = make_subcard(card)
        el_l = QVBoxLayout(el_box)
        el_l.setContentsMargins(12, 8, 12, 8)
        el_l.setSpacing(2)
        el_top = QHBoxLayout()
        el_name = QLabel("俯仰轴  EL (FY)", el_box)
        el_name.setProperty("muted", True)
        self.lbl_el_meta = QLabel("0.0 °/s · Iq 0.05A", el_box)
        self.lbl_el_meta.setProperty("caption", True)
        el_top.addWidget(el_name)
        el_top.addStretch(1)
        el_top.addWidget(self.lbl_el_meta)
        self.lbl_el_val = QLabel(" 12.00°", el_box)
        self.lbl_el_val.setProperty("readoutEl", True)
        el_l.addLayout(el_top)
        el_l.addWidget(self.lbl_el_val)
        readout_col.addWidget(el_box)

        row.addLayout(readout_col, 1)
        outer.addLayout(row)
        return card

    def _build_control_card(self):
        card = make_card(self)
        outer = QVBoxLayout(card)
        outer.setContentsMargins(12, 10, 12, 12)
        outer.setSpacing(8)

        self.control_tabs = QTabWidget(card)
        self.control_tabs.addTab(self._build_pos_jog_tab(), "定位与点动")
        self.control_tabs.addTab(self._build_speed_tab(), "定速运行")
        self.control_tabs.addTab(self._build_virtual_traj_tab(), "虚拟轨迹")
        outer.addWidget(self.control_tabs)
        return card

    def _build_pos_jog_tab(self):
        page = QWidget(self)
        layout = QHBoxLayout(page)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(14)

        dpad_col = QVBoxLayout()
        dpad_col.setSpacing(8)
        grid = QGridLayout()
        grid.setSpacing(6)

        self.btn_up = QPushButton("▲", page); self.btn_up.setProperty("dpad", True); self.btn_up.setToolTip("俯仰轴向上 (+)")
        self.btn_down = QPushButton("▼", page); self.btn_down.setProperty("dpad", True); self.btn_down.setToolTip("俯仰轴向下 (-)")
        self.btn_left = QPushButton("◀", page); self.btn_left.setProperty("dpad", True); self.btn_left.setToolTip("方位轴向左 (-)")
        self.btn_right = QPushButton("▶", page); self.btn_right.setProperty("dpad", True); self.btn_right.setToolTip("方位轴向右 (+)")
        self.btn_home = QPushButton("归位", page); self.btn_home.setProperty("dpadHome", True); self.btn_home.setToolTip("回机械零位 (AZ=245°, EL=0°)")

        grid.addWidget(self.btn_up, 0, 1)
        grid.addWidget(self.btn_left, 1, 0)
        grid.addWidget(self.btn_home, 1, 1)
        grid.addWidget(self.btn_right, 1, 2)
        grid.addWidget(self.btn_down, 2, 1)
        dpad_col.addLayout(grid)

        step_row = QHBoxLayout()
        step_row.setSpacing(4)
        self.step_group = QButtonGroup(page)
        for val in (0.5, 1.0, 5.0, 15.0):
            chip = QPushButton(f"{val:g}°", page)
            chip.setCheckable(True)
            chip.setProperty("chip", True)
            if val == 5.0:
                chip.setChecked(True)
            chip.clicked.connect(lambda _, v=val: self._set_step_size(v))
            self.step_group.addButton(chip)
            step_row.addWidget(chip)
        dpad_col.addLayout(step_row)
        layout.addLayout(dpad_col)

        form_col = QVBoxLayout()
        form_col.setSpacing(8)

        form_grid = QGridLayout()
        form_grid.setVerticalSpacing(8)
        form_grid.setHorizontalSpacing(8)

        self.input_az_target = QLineEdit("245.000", page)
        self.input_az_target.setPlaceholderText("留空则不发方位")
        self.input_az_target.setToolTip("方位目标角度 (°)，留空可仅发送俯仰单轴指令")

        self.input_el_target = QLineEdit("12.000", page)
        self.input_el_target.setPlaceholderText("留空则不发俯仰")
        self.input_el_target.setToolTip(
            f"俯仰目标角度 (°)，软件限位 {FY_SOFT_LIMIT_MIN_DEG:g}°→0°→{FY_SOFT_LIMIT_MAX_DEG:g}°，留空可仅发送方位单轴指令"
        )

        form_grid.addWidget(QLabel("目标 AZ (°)：", page), 0, 0)
        form_grid.addWidget(self.input_az_target, 0, 1)
        form_grid.addWidget(QLabel("目标 EL (°)：", page), 1, 0)
        form_grid.addWidget(self.input_el_target, 1, 1)
        form_col.addLayout(form_grid)

        self.btn_send_pos = QPushButton("发送角度指令", page)
        self.btn_send_pos.setProperty("variant", "primary")
        self.btn_sync_pos = QPushButton("同步下位机目标 / 当前角", page)
        self.btn_sync_pos.setProperty("variant", "ghost")
        form_col.addWidget(self.btn_send_pos)
        form_col.addWidget(self.btn_sync_pos)
        form_col.addStretch(1)
        layout.addLayout(form_col, 1)

        self.btn_up.clicked.connect(lambda: self._jog_el(1))
        self.btn_down.clicked.connect(lambda: self._jog_el(-1))
        self.btn_left.clicked.connect(lambda: self._jog_az(-1))
        self.btn_right.clicked.connect(lambda: self._jog_az(1))
        self.btn_home.clicked.connect(self._go_home)
        self.btn_send_pos.clicked.connect(self.send_target_angle)
        self.btn_sync_pos.clicked.connect(self._sync_target_from_actual)

        return page

    def _build_speed_tab(self):
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(12, 12, 12, 12)
        layout.setSpacing(10)

        row1 = QHBoxLayout()
        row1.setSpacing(8)
        row1.addWidget(QLabel("控制轴：", page))
        self.speed_axis_combo = QComboBox(page)
        self.speed_axis_combo.addItem("方位轴 (SP)", 0x00)
        self.speed_axis_combo.addItem("俯仰轴 (FY)", 0x01)
        row1.addWidget(self.speed_axis_combo)

        row1.addWidget(QLabel("目标转速：", page))
        self.input_speed_target = QDoubleSpinBox(page)
        self.input_speed_target.setRange(-800.0, 800.0)
        self.input_speed_target.setDecimals(2)
        self.input_speed_target.setValue(5.0)
        self.input_speed_target.setSuffix(" RPM")
        row1.addWidget(self.input_speed_target, 1)
        layout.addLayout(row1)

        preset_row = QHBoxLayout()
        preset_row.setSpacing(6)
        preset_lbl = QLabel("常用转速：", page)
        preset_lbl.setProperty("muted", True)
        preset_row.addWidget(preset_lbl)
        for rpm in (0.0, 5.0, 15.0, 30.0, -5.0):
            b = QPushButton(f"{rpm:g} RPM", page)
            b.setProperty("chip", True)
            b.clicked.connect(lambda _, v=rpm: self.input_speed_target.setValue(v))
            preset_row.addWidget(b)
        preset_row.addStretch(1)
        layout.addLayout(preset_row)

        act_row = QHBoxLayout()
        act_row.setSpacing(8)
        self.btn_send_speed = QPushButton("发送速度指令", page)
        self.btn_send_speed.setProperty("variant", "primary")
        self.btn_stop_speed = QPushButton("归零停转 (0 RPM)", page)
        self.btn_stop_speed.setProperty("variant", "ghost")
        act_row.addWidget(self.btn_send_speed, 1)
        act_row.addWidget(self.btn_stop_speed)
        layout.addLayout(act_row)
        layout.addStretch(1)

        self.btn_send_speed.clicked.connect(self.send_speed_target)
        self.btn_stop_speed.clicked.connect(self._stop_speed_command)
        return page

    def _build_virtual_traj_tab(self):
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(8)

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(8)

        self.combo_vtraj_shape = QComboBox(page)
        for key, label in self.TRAJECTORY_SHAPES:
            self.combo_vtraj_shape.addItem(label, key)
        self.combo_vtraj_shape.currentIndexChanged.connect(self._on_vtraj_param_changed)

        self.spin_vtraj_freq = QDoubleSpinBox(page)
        self.spin_vtraj_freq.setRange(0.02, 1.00)
        self.spin_vtraj_freq.setDecimals(2)
        self.spin_vtraj_freq.setSingleStep(0.02)
        self.spin_vtraj_freq.setValue(0.10)
        self.spin_vtraj_freq.setSuffix(" Hz")

        self.spin_vtraj_az_amp = QDoubleSpinBox(page)
        self.spin_vtraj_az_amp.setRange(0.5, 120.0)
        self.spin_vtraj_az_amp.setDecimals(1)
        self.spin_vtraj_az_amp.setSingleStep(2.0)
        self.spin_vtraj_az_amp.setValue(20.0)
        self.spin_vtraj_az_amp.setPrefix("±")
        self.spin_vtraj_az_amp.setSuffix(" °")
        self.spin_vtraj_az_amp.valueChanged.connect(self._on_vtraj_param_changed)

        self.spin_vtraj_el_amp = QDoubleSpinBox(page)
        self.spin_vtraj_el_amp.setRange(0.5, 60.0)
        self.spin_vtraj_el_amp.setDecimals(1)
        self.spin_vtraj_el_amp.setSingleStep(1.0)
        self.spin_vtraj_el_amp.setValue(10.0)
        self.spin_vtraj_el_amp.setPrefix("±")
        self.spin_vtraj_el_amp.setSuffix(" °")
        self.spin_vtraj_el_amp.valueChanged.connect(self._on_vtraj_param_changed)

        grid.addWidget(QLabel("轨迹类型：", page), 0, 0)
        grid.addWidget(self.combo_vtraj_shape, 0, 1, 1, 3)

        grid.addWidget(QLabel("AZ 幅值：", page), 1, 0)
        grid.addWidget(self.spin_vtraj_az_amp, 1, 1)
        grid.addWidget(QLabel("EL 幅值：", page), 1, 2)
        grid.addWidget(self.spin_vtraj_el_amp, 1, 3)

        self.chk_vtraj_use_current = QCheckBox("以启动时当前实际角度为中心（零阶跃软启动）", page)
        self.chk_vtraj_use_current.setChecked(True)

        grid.addWidget(QLabel("运动频率：", page), 2, 0)
        grid.addWidget(self.spin_vtraj_freq, 2, 1)
        grid.addWidget(self.chk_vtraj_use_current, 2, 2, 1, 2)
        layout.addLayout(grid)

        act_row = QHBoxLayout()
        act_row.setSpacing(8)
        self.btn_vtraj_run = QPushButton("启动虚拟轨迹引导", page)
        self.btn_vtraj_run.setProperty("variant", "primary")
        self.btn_vtraj_run.clicked.connect(lambda: self.set_virtual_trajectory_active(not self.vtraj_active))
        act_row.addWidget(self.btn_vtraj_run, 1)
        layout.addLayout(act_row)

        hint = QLabel(
            "说明：连接真实转台后同样可用（受链路健康与使能状态约束）——上位机按 20Hz 下发平滑双轴位置帧，并在视频画面叠加虚拟目标。",
            page,
        )
        hint.setWordWrap(True)
        hint.setProperty("caption", True)
        layout.addWidget(hint)
        layout.addStretch(1)
        return page

    def _build_tools_card(self):
        card = make_card(self)
        layout = QHBoxLayout(card)
        layout.setContentsMargins(10, 10, 10, 10)
        layout.setSpacing(8)

        b_pid = QPushButton("PID 整定", card)
        b_exp = QPushButton("位置域实验", card)
        b_cal = QPushButton("电角度标定", card)
        b_cfg = QPushButton("限位 / Flash", card)
        for b in (b_pid, b_exp, b_cal, b_cfg):
            b.setProperty("toolBtn", True)
            layout.addWidget(b, 1)

        b_pid.clicked.connect(self.open_pid_tuning)
        b_exp.clicked.connect(self.open_experiment_control)
        b_cal.clicked.connect(self.open_electrical_calibration)
        b_cfg.clicked.connect(self.open_system_config)
        return card

    def _build_log_card(self):
        card = make_card(self)
        layout = QVBoxLayout(card)
        layout.setContentsMargins(12, 8, 12, 10)
        layout.setSpacing(6)

        hdr = QHBoxLayout()
        hdr.addWidget(section_title("运行日志", card))
        hdr.addStretch(1)
        btn_clr = QPushButton("清空", card)
        btn_clr.setProperty("variant", "ghost")
        btn_clr.setFixedHeight(24)
        btn_clr.clicked.connect(lambda: self.log_console.clear())
        hdr.addWidget(btn_clr)
        layout.addLayout(hdr)

        self.log_console = QTextEdit(card)
        self.log_console.setObjectName("LogConsole")
        self.log_console.setReadOnly(True)
        self.log_console.document().setMaximumBlockCount(600)
        layout.addWidget(self.log_console, 1)
        return card

    # ------------------------------------------------------------------
    # Logging & Styling Helpers
    # ------------------------------------------------------------------
    def _repolish(self, widget):
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    def _set_pill(self, label, text, kind):
        label.setText(text)
        label.setProperty("pill", kind)
        self._repolish(label)

    def _append_log(self, msg, color=None):
        console = vars(self).get("log_console")
        if console is None:
            return
        ts = datetime.now().strftime("%H:%M:%S")
        safe = str(msg).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
        if color:
            console.append(f'<span style="color:#64748B;">[{ts}]</span> <span style="color:{color};">{safe}</span>')
        else:
            console.append(f'<span style="color:#64748B;">[{ts}]</span> {safe}')
        sb = console.verticalScrollBar()
        sb.setValue(sb.maximum())

    def log_message(self, msg):
        text = str(msg)
        if any(k in text for k in ("错误", "失败", "急停", "告警", "中断", "拒绝", "故障")):
            self._append_log(text, "#FCA5A5")
        elif any(k in text for k in ("警告", "提示", "暂停", "超时", "限位")):
            self._append_log(text, "#FCD34D")
        elif any(k in text for k in ("成功", "已确认", "完成", "已接受", "通过")):
            self._append_log(text, "#86EFAC")
        else:
            self._append_log(text, "#CBD5E1")

    def log_info(self, msg):
        self._append_log(msg, "#CBD5E1")

    def log_success(self, msg):
        self._append_log(msg, "#86EFAC")

    def log_warn(self, msg):
        self._append_log(msg, "#FCD34D")

    def log_error(self, msg):
        self._append_log(msg, "#FCA5A5")

    # ------------------------------------------------------------------
    # Phase 2 Health Pill & Power Pill Visuals
    # ------------------------------------------------------------------
    def _update_health_pill(self):
        pill = vars(self).get("lbl_health_pill")
        if pill is None:
            return
        if not self.is_connected:
            self._set_pill(pill, "链路待机", "idle")
            pill.setToolTip("未连接串口，当前运行离线仿真模式")
            return

        if self._link_stale:
            self._set_pill(pill, "健康超时", "danger")
        else:
            az_f = self.last_foc_fault_code or 0
            el_f = self.last_foc_fault_code_fy or 0
            if az_f or el_f:
                parts = []
                if az_f:
                    parts.append(f"AZ:{az_f}")
                if el_f:
                    parts.append(f"EL:{el_f}")
                self._set_pill(pill, "故障 " + "/".join(parts), "danger")
            elif self._last_health_time is None:
                self._set_pill(pill, "等待健康帧", "warn")
            else:
                self._set_pill(pill, "链路正常", "ok")

        az_age = "--" if self.last_ssi_frame_age_ms is None else (
            "无效" if self.last_ssi_frame_age_ms == 0xFFFFFFFF else f"{self.last_ssi_frame_age_ms} ms"
        )
        el_age = "--" if self.last_ssi_frame_age_ms_fy is None else (
            "无效" if self.last_ssi_frame_age_ms_fy == 0xFFFFFFFF else f"{self.last_ssi_frame_age_ms_fy} ms"
        )
        az_ft = FOC_FAULT_NAMES.get(self.last_foc_fault_code or 0, f"故障{self.last_foc_fault_code}")
        el_ft = FOC_FAULT_NAMES.get(self.last_foc_fault_code_fy or 0, f"故障{self.last_foc_fault_code_fy}")
        pill.setToolTip(
            f"方位(SP): {az_ft} | SSI帧龄: {az_age}\n"
            f"俯仰(FY): {el_ft} | SSI帧龄: {el_age}\n"
            f"主控RX统计: 有效={self.last_rx_valid_frame_count}, "
            f"无效={self.last_rx_invalid_frame_count}, "
            f"丢弃={self.last_rx_dropped_frame_count}, "
            f"UART错={self.last_rx_uart_error_count}"
        )

    def _update_power_pills(self):
        if "btn_power_az" not in vars(self):
            return
        for axis, btn, state, name in (
            (0x00, self.btn_power_az, self.az_power_state, "方位"),
            (0x01, self.btn_power_el, self.el_power_state, "俯仰"),
        ):
            btn.blockSignals(True)
            if axis in self._offline_axes:
                btn.setChecked(False)
                btn.setText(f"! {name}离线")
                btn.setProperty("powerState", "fault")
            elif axis in self._stop_pending:
                btn.setChecked(False)
                btn.setText(f"◌ {name}待停机")
                btn.setProperty("powerState", "wait")
            elif state == 2:
                btn.setChecked(True)
                btn.setText(f"● {name}已使能")
                btn.setProperty("powerState", "")
            elif state == 1:
                btn.setChecked(False)
                btn.setText(f"◌ {name}等编码器")
                btn.setProperty("powerState", "wait")
            elif state == -1:
                btn.setChecked(False)
                btn.setText(f"◌ {name}开机中")
                btn.setProperty("powerState", "wait")
            elif state == -2:
                btn.setChecked(False)
                btn.setText(f"! {name}未知")
                btn.setProperty("powerState", "fault")
            else:
                btn.setChecked(False)
                btn.setText(f"○ {name}已停机")
                btn.setProperty("powerState", "")
            btn.blockSignals(False)
            self._repolish(btn)

    def _set_readout_stale(self, axis, stale):
        if axis == 0:
            self._az_display_stale = bool(stale)
            lbl = vars(self).get("lbl_az_val")
            if lbl is not None:
                lbl.setProperty("readoutAz", not stale)
                lbl.setProperty("readoutStale", stale)
                if stale:
                    lbl.setText("----")
                lbl.setToolTip("角度已过期，功率状态需现场确认" if stale else "")
                self._repolish(lbl)
        else:
            self._el_display_stale = bool(stale)
            lbl = vars(self).get("lbl_el_val")
            if lbl is not None:
                lbl.setProperty("readoutEl", not stale)
                lbl.setProperty("readoutStale", stale)
                if stale:
                    lbl.setText("----")
                lbl.setToolTip("角度已过期，功率状态需现场确认" if stale else "")
                self._repolish(lbl)

    # ------------------------------------------------------------------
    # Serial Connection, Evidence Capture & Phase 2 Heartbeat
    # ------------------------------------------------------------------
    def get_available_ports(self):
        if serial is None:
            return []
        return list(serial.tools.list_ports.comports())

    def refresh_ports(self):
        prev = self.combo_port.currentData() or self.combo_port.currentText()
        self.combo_port.clear()
        ports = self.get_available_ports()
        for p in ports:
            desc = f"{p.device} - {p.description}" if p.description and p.description != "n/a" else p.device
            self.combo_port.addItem(p.device, p.device)
            self.combo_port.setItemData(self.combo_port.count() - 1, desc, Qt.ToolTipRole)
        if not ports:
            self.combo_port.addItem("未检测到串口", "")
        idx = self.combo_port.findData(prev)
        if idx >= 0:
            self.combo_port.setCurrentIndex(idx)

    def get_selected_port(self):
        data = self.combo_port.currentData()
        if data:
            return str(data).strip()
        txt = self.combo_port.currentText().strip()
        return "" if (not txt or txt == "未检测到串口") else txt

    def connect_serial(self, port_name):
        if serial is None:
            self.log_error("未安装 pyserial，无法连接物理串口")
            return False
        try:
            conn = serial.Serial(
                port=port_name,
                baudrate=115200,
                bytesize=8,
                parity="N",
                stopbits=1,
                timeout=0.05,
            )
            if not conn.is_open:
                self.log_error(f"串口连接失败: {port_name}")
                return False
            self.serial_connection = conn
            self._serial_buffer = b""
            self._discarded_bytes = 0
            self._position_pending = False
            self._serial_raw_count = 0
            self._servo_rx_count = 0
            self._telemetry_rx_count = 0
            self._last_health_time = time.monotonic()
            self._link_stale = False
            self._offline_axes.clear()
            self._stop_pending.clear()
            self._telemetry_power = [None, None]
            self._pending_by_axis.clear()
            self._recent_speed_samples.clear()
            try:
                self._capture = open_capture()
            except OSError as exc:
                self._capture = None
                self.log_warn(f"原始串口采证打开失败: {exc}")
            return True
        except Exception as exc:
            self.log_error(f"连接串口 {port_name} 失败: {exc}")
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
                    if self.vtraj_active:
                        self.set_virtual_trajectory_active(False, reason="健康帧中断")
                    self.log_message("健康帧中断，暂停心跳并请求停机。请核实实机状态")
                    self._set_readout_stale(0, True)
                    self._set_readout_stale(1, True)
                    self._update_health_pill()
                    for axis in (0, 1):
                        self._send_axis_power_command(axis, False)
                return False
            return self.send_serial_data(
                build_electrical_calibration_query_frame() * 2,
                log_success=False,
            )
        return False

    def disconnect_serial(self):
        try:
            if self.serial_connection and self.serial_connection.is_open:
                self.heartbeat_timer.stop()
                self._pending_by_axis.clear()
                self._offline_axes.clear()
                self._serial_buffer = b""
                self._position_pending = False
                if self.current_mode == "tracking":
                    self.send_serial_data(build_tracking_enable_command(False), log_success=False)
                self._send_axis_power_command(0, False)
                self._send_axis_power_command(1, False)
                port_name = self.serial_connection.port
                self.serial_connection.close()
                self.log_message(f"串口已断开: {port_name}")
                return True
            else:
                self.log_message("没有活动的串口连接")
                return True
        except Exception as exc:
            self.log_message(f"断开串口时发生错误: {exc}")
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

    def toggle_connection(self):
        if self.is_connected:
            if self.vtraj_active:
                self.set_virtual_trajectory_active(False, reason="串口断开")
            if self.experiment_sweep_is_running():
                self.stop_experiment_sweep()
            if self.learning_is_running():
                self.pause_learning_feedforward()
            self.stop_active_electrical_calibration()
            if self.disconnect_serial():
                self.is_connected = False
                self._link_stale = False
                self._stop_pending.clear()
                self._offline_axes.clear()
                self._set_readout_stale(0, False)
                self._set_readout_stale(1, False)
                self.az_power_state = 2
                self.el_power_state = 2
                self.device_power2_status = True
                self.device_power_status = True
                self._update_power_pills()
                self._update_health_pill()

                self.btn_connect.setText("连接串口")
                self.btn_connect.setProperty("variant", "primary")
                self._repolish(self.btn_connect)
                self._set_pill(self.lbl_conn_pill, "离线仿真", "warn")

                if self.pid_dialog:
                    self.pid_dialog.set_connected(False)
                if self.experiment_dialog:
                    self.experiment_dialog.set_connected(False)
                if self.electrical_calibration_dialog:
                    self.electrical_calibration_dialog.set_connected(False)
                if self.config_dialog:
                    self.config_dialog.set_connected(False)
                self.log_warn("设备连接已断开，已切回离线仿真模式")
            return

        selected_port = self.get_selected_port()
        if not selected_port:
            self.log_warn("未检测到可用物理串口，当前继续运行离线仿真模式")
            return

        if self.connect_serial(selected_port):
            self.is_connected = True
            self.clear_plot_data()
            self.az_power_state = 0
            self.el_power_state = 0
            self.device_power2_status = False
            self.device_power_status = False
            self._update_power_pills()
            self._update_health_pill()

            self.send_heartbeat()
            self.heartbeat_timer.start()

            self.btn_connect.setText("断开串口")
            self.btn_connect.setProperty("variant", "success")
            self._repolish(self.btn_connect)
            self._set_pill(self.lbl_conn_pill, f"已连接 {selected_port}", "ok")

            if self.pid_dialog:
                self.pid_dialog.set_connected(True)
            if self.experiment_dialog:
                self.experiment_dialog.set_connected(True)
            if self.electrical_calibration_dialog:
                self.electrical_calibration_dialog.set_connected(True)
            if self.config_dialog:
                self.config_dialog.set_connected(True)

            self.log_success(f"已连接真实转台串口 {selected_port} (115200 8N1)")
            QTimer.singleShot(100, self.request_target_angles)
            QTimer.singleShot(180, lambda: self.request_experiment_status(manual=False))
            QTimer.singleShot(240, lambda: self.request_lff_status(manual=False))
            QTimer.singleShot(320, lambda: self.request_electrical_calibration_status(False))
            QTimer.singleShot(380, lambda: self.request_config_status(0x00, manual=False))
            QTimer.singleShot(440, lambda: self.request_config_status(0x01, manual=False))

    def send_serial_data(self, data, log_success=True):
        try:
            if self.serial_connection and self.serial_connection.is_open:
                if isinstance(data, str):
                    data = data.encode("utf-8")
                if self._link_stale and data[2:3] != b"\x00":
                    self.log_message("健康状态未知，仅允许停机")
                    return False
                written = self.serial_connection.write(data)
                self._record_bytes("tx", data if written is None else data[:written])
                if written is not None and written != len(data):
                    raise IOError("串口写入不完整")
                if log_success:
                    self.log_info(f"TX: {bytes(data).hex().upper()}")
                return True
            else:
                self.log_message("错误: 串口未连接")
                return False
        except Exception as exc:
            self.log_message(f"发送数据失败: {exc}")
            return False

    def read_serial_data(self):
        try:
            if self.is_connected and self.serial_connection and self.serial_connection.in_waiting > 0:
                data = self.serial_connection.read(self.serial_connection.in_waiting)
                self._record_bytes("rx", data)
                self._serial_raw_count += 1
                self._serial_buffer += data
                self.parse_servo_tracking_data()
        except Exception as exc:
            self.log_message(f"读取串口数据异常: {exc}")

    def parse_servo_tracking_data(self):
        """使用 legacy_stream.extract 严格拆包并分发至各协议处理器。"""
        handlers = {
            0x11: self.handle_pid_report_frame,
            0x12: self.handle_telemetry_report_frame,
            0x14: self.handle_target_report_frame,
            0x16: self.handle_experiment_report_frame,
            0x17: self.handle_speed_report_frame,
            0x18: self.handle_health_report_frame,
            0x19: self.handle_adc_phase_current_report_frame,
            0x1A: self.handle_sweep_result_report_frame,
            0x1C: self.handle_eso_report_frame,
            0x1D: self.handle_lff_report_frame,
            0x1E: self.handle_lff_order_report_frame,
            0x1F: self.handle_lff_table_report_frame,
            0x21: self.handle_electrical_calibration_report_frame,
            0x22: self.handle_config_report_frame,
        }
        while self._serial_buffer:
            code, frame, self._serial_buffer, skipped = extract(self._serial_buffer)
            if skipped:
                self._discarded_bytes = vars(self).get("_discarded_bytes", 0) + skipped
                self._position_pending = False
            if frame is None:
                break
            if code:
                handlers[code](frame)
                self._position_pending = False
                continue

            self._position_pending = True
            az_value = struct.unpack("<f", frame[2:6])[0]
            el_value = struct.unpack("<f", frame[6:10])[0]
            self.current_az_actual = az_value
            self.current_el_actual = el_value
            self._servo_rx_count = vars(self).get("_servo_rx_count", 0) + 1
            self.append_servo_telemetry(az_value, el_value)
            if "lbl_az_val" in vars(self):
                self._refresh_readouts_and_plot()

    # ------------------------------------------------------------------
    # Telemetry Snapshot & Appending
    # ------------------------------------------------------------------
    def _append_experiment_snapshot(self):
        eso = vars(self).get("eso_status") or {}
        experiment = vars(self).get("experiment_status") or {}
        lff = vars(self).get("lff_status") or {}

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
            finite_value(eso, "iq_feedback_a", finite_value(experiment, "iq_feedback_a"))
        )
        self.iq_fixed_ff_data.append(
            finite_value(eso, "iq_fixed_ff_a", finite_value(experiment, "iq_fixed_ff_a"))
        )
        self.iq_learning_ff_data.append(finite_value(experiment, "iq_learning_ff_a"))
        self.iq_eso_raw_data.append(finite_value(eso, "iq_eso_raw_a"))
        self.iq_eso_data.append(
            finite_value(eso, "iq_eso_a", finite_value(experiment, "iq_eso_a"))
        )
        self.iq_composite_data.append(finite_value(eso, "iq_composite_a"))
        self.eso_bandwidth_data.append(finite_value(eso, "bandwidth_rad_s"))
        self.eso_gain_data.append(finite_value(eso, "compensation_gain"))
        self.eso_current_limit_data.append(finite_value(eso, "current_limit_a"))
        self.eso_z1_data.append(finite_value(eso, "z1_rad_s"))
        self.eso_z2_data.append(finite_value(eso, "z2_rad_s2"))
        self.eso_speed_error_data.append(finite_value(eso, "speed_error_rad_s"))
        self.eso_residual_torque_data.append(finite_value(eso, "residual_torque_nm"))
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
        self.lff_learning_mode_data.append(finite_value(lff, "learning_mode"))
        self.lff_revolution_count_data.append(finite_value(lff, "revolution_count"))
        self.lff_covered_revolution_count_data.append(finite_value(lff, "covered_revolution_count"))
        self.lff_update_count_data.append(finite_value(lff, "update_count"))
        self.lff_dropped_revolution_count_data.append(finite_value(lff, "dropped_revolution_count"))
        self.lff_last_coverage_data.append(finite_value(lff, "last_coverage"))
        self.lff_rho_mean_data.append(finite_value(lff, "rho_mean"))
        self.lff_selected_order_count_data.append(finite_value(lff, "selected_order_count"))
        self.lff_table_rms_current_data.append(finite_value(lff, "table_rms_current_a"))
        self.lff_table_peak_current_data.append(finite_value(lff, "table_peak_current_a"))
        self.lff_current_bin_data.append(finite_value(lff, "current_bin"))
        self.lff_learning_frozen_data.append(
            1 if lff.get("learning_frozen", False) else 0 if lff else np.nan
        )
        self.lff_global_rho_data.append(finite_value(lff, "global_rho"))
        self.lff_learning_dc_current_data.append(finite_value(lff, "iq_learning_dc_a"))
        self.lff_learning_ac_current_data.append(finite_value(lff, "iq_learning_ac_a"))
        self.lff_table_mean_current_data.append(finite_value(lff, "table_mean_current_a"))
        self.lff_training_noise_current_data.append(finite_value(lff, "iq_training_noise_a"))
        self.lff_training_noise_amplitude_data.append(finite_value(lff, "training_noise_amplitude_a"))
        self.lff_training_noise_seed_data.append(finite_value(lff, "training_noise_seed"))
        self.lff_training_noise_enabled_data.append(
            1 if lff.get("training_noise_enabled", False) else 0 if lff else np.nan
        )

    def append_servo_telemetry(self, az_value, el_value,
                               iq_sp=None, id_sp=None,
                               iq_fy=None, id_fy=None):
        sample_time = time.monotonic()
        if self._telemetry_start_time is None:
            self._telemetry_start_time = sample_time
            elapsed = 0.0
            sample_interval = None
        else:
            elapsed = sample_time - self._telemetry_start_time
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

    # ------------------------------------------------------------------
    # Protocol Handlers (0x11 .. 0x21)
    # ------------------------------------------------------------------
    def handle_telemetry_report_frame(self, frame):
        if len(frame) != 33 or frame[-2:] != b"\x0D\x0A":
            return False
        if (sum(frame[2:30]) & 0xFF) != frame[30]:
            self.log_message("速度/电流遥测帧校验失败")
            return False
        try:
            az_speed, el_speed, az_q, az_d, el_q, el_d = struct.unpack("<ffffff", frame[4:28])
            az_power_state = frame[28]
            el_power_state = frame[29]
        except struct.error:
            return False
        if not all(np.isfinite(v) for v in (az_speed, el_speed, az_q, az_d, el_q, el_d)):
            self.log_message("双轴遥测帧包含无效数值")
            return False

        self._telemetry_power = [az_power_state, el_power_state]
        self.apply_azimuth_power_state(az_power_state)
        self.apply_elevation_power_state(el_power_state)
        self.last_az_speed_deg_s = float(az_speed)
        self.last_el_speed_deg_s = float(el_speed)
        self.last_q_current_a = float(az_q)
        self.last_d_current_a = float(az_d)
        self.last_el_q_current_a = float(el_q)
        self.last_el_d_current_a = float(el_d)
        self.record_recent_speed_sample(az_speed)

        if self.time_data and vars(self).get("_position_pending", True):
            self.az_speed_data[-1] = az_speed
            self.el_speed_data[-1] = el_speed
            self.iq_current_data_sp[-1] = az_q
            self.id_current_data_sp[-1] = az_d
            self.iq_current_data_fy[-1] = el_q
            self.id_current_data_fy[-1] = el_d

        if self.experiment_dialog and self.experiment_dialog.isVisible():
            self.experiment_dialog.update_live_telemetry(
                az_speed / 6.0, az_q, az_d, az_power_state,
                self.recent_speed_statistics(),
            )
        if self.electrical_calibration_dialog and self.electrical_calibration_dialog.isVisible():
            self.electrical_calibration_dialog.refresh_view()

        if "lbl_az_val" in vars(self):
            self._refresh_readouts_and_plot()

        self._telemetry_rx_count = vars(self).get("_telemetry_rx_count", 0) + 1
        return True

    def handle_health_report_frame(self, frame):
        if len(frame) not in (24, 40, 57) or frame[-2:] != b"\x0D\x0A":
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
                struct.unpack("<I", frame[6:10])[0],
                struct.unpack("<I", frame[10:14])[0],
            )
            start_error_counts = (
                struct.unpack("<I", frame[14:18])[0],
                struct.unpack("<I", frame[18:22])[0],
            )
            rejected_counts = (
                struct.unpack("<I", frame[22:26])[0],
                struct.unpack("<I", frame[26:30])[0],
            )
            spi_error_counts = (
                struct.unpack("<I", frame[30:34])[0],
                struct.unpack("<I", frame[34:38])[0],
            )
            self.last_rx_valid_frame_count = struct.unpack("<I", frame[38:42])[0]
            self.last_rx_invalid_frame_count = struct.unpack("<I", frame[42:46])[0]
            self.last_rx_dropped_frame_count = struct.unpack("<I", frame[46:50])[0]
            self.last_rx_uart_error_count = struct.unpack("<I", frame[50:54])[0]
        else:
            fault_codes = (frame[4], 0)
            frame_ages = (struct.unpack("<I", frame[5:9])[0], 0xFFFFFFFF)
            start_error_counts = (struct.unpack("<I", frame[9:13])[0], 0)
            rejected_counts = (struct.unpack("<I", frame[13:17])[0], 0)
            spi_error_counts = (struct.unpack("<I", frame[17:21])[0], 0)

        if "heartbeat_timer" in vars(self) and len(frame) == 57:
            for index in (0, 1):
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
                stale = offline or frame_ages[index] > 5
                self._set_readout_stale(index, stale)
            self._update_power_pills()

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
            self.last_rx_valid_frame_count = struct.unpack("<I", frame[21:25])[0]
            self.last_rx_invalid_frame_count = struct.unpack("<I", frame[25:29])[0]
            self.last_rx_dropped_frame_count = struct.unpack("<I", frame[29:33])[0]
            self.last_rx_uart_error_count = struct.unpack("<I", frame[33:37])[0]

        for axis_name, fault_code, previous_fault, frame_age_ms, start_errors, rejected_samples, spi_errors in zip(
            ("方位", "俯仰"), fault_codes, previous_faults, frame_ages,
            start_error_counts, rejected_counts, spi_error_counts
        ):
            if fault_code == previous_fault or (previous_fault is None and fault_code == 0):
                continue
            fault_text = FOC_FAULT_NAMES.get(fault_code, f"未知故障{fault_code}")
            if fault_code == 0:
                self.log_message(f"{axis_name}轴控制器故障状态已清除")
            else:
                age_text = "无有效帧" if frame_age_ms == 0xFFFFFFFF else f"帧龄={frame_age_ms} ms"
                self.log_message(
                    f"{axis_name}轴控制器告警: {fault_text}, {age_text}, "
                    f"启动错误={start_errors}, 拒绝样本={rejected_samples}, "
                    f"SPI错误={spi_errors}"
                )

        if "lbl_health_pill" in vars(self):
            self._update_health_pill()
        return True

    def handle_target_report_frame(self, frame):
        if len(frame) != 16 or frame[-2:] != b"\x0D\x0A":
            return False
        if (sum(frame[2:13]) & 0xFF) != frame[13]:
            self.log_message("期望角度同步帧校验失败")
            return False

        valid_flags = frame[4]
        az_valid = bool(valid_flags & 0x01)
        el_valid = bool(valid_flags & 0x02)
        try:
            az_target = struct.unpack("<f", frame[5:9])[0]
            el_target = struct.unpack("<f", frame[9:13])[0]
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

    def handle_speed_report_frame(self, frame):
        if len(frame) != 23 or frame[-2:] != b"\x0D\x0A":
            return False
        if (sum(frame[2:20]) & 0xFF) != frame[20]:
            self.log_message("速度指令确认帧校验失败")
            return False

        accepted = frame[4] != 0
        axis = frame[5]
        control_mode = frame[6]
        power_state = frame[7]
        try:
            speed_target, vbus, iq_target = struct.unpack("<fff", frame[8:20])
        except struct.error:
            return False
        if axis not in (0x00, 0x01):
            self.log_message(f"收到未知轴的速度确认帧: axis={axis}")
            return False
        if not all(np.isfinite(v) for v in (speed_target, vbus, iq_target)):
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
        power_text = {0: "停机", 1: "等待编码器", 2: "已使能"}.get(power_state, f"未知({power_state})")

        if not accepted:
            self.log_message(
                f"下位机拒绝速度指令: 模式={mode_text}, 功率={power_text}, 轴={axis_name}, Vbus={vbus:.2f}V"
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
        return True

    def handle_pid_report_frame(self, frame):
        if len(frame) != 22 or frame[-2:] != b"\x0D\x0A":
            return False
        if (sum(frame[2:19]) & 0xFF) != frame[19]:
            return False
        mode_code = frame[4]
        axis_code = frame[5]
        if axis_code not in (0x00, 0x01):
            return False
        loop_code = frame[6]
        params = struct.unpack("<fff", frame[7:19])
        self.update_pid_cache(mode_code, axis_code, loop_code, params)
        if self.pid_dialog and self.pid_dialog.isVisible():
            self.pid_dialog.apply_pid_report(mode_code, axis_code, loop_code, params)
        self.log_message(
            f"收到PID参数: mode=0x{mode_code:02X}, axis={axis_code}, "
            f"loop={loop_code}, P/I/D={params[0]:.6g}/{params[1]:.6g}/{params[2]:.6g}"
        )
        return True

    def handle_electrical_calibration_report_frame(self, frame):
        try:
            status = parse_electrical_calibration_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        self.electrical_calibration_status = status
        self.apply_axis_power_state(0x00, status["power_state_sp"])
        self.apply_axis_power_state(0x01, status["power_state_fy"])
        if self.electrical_calibration_dialog and self.electrical_calibration_dialog.isVisible():
            self.electrical_calibration_dialog.update_status(status)

        action = status["last_action"]
        result_key = (
            action, status["last_axis"], status["accepted"],
            round(status["offset_sp"], 5), round(status["offset_fy"], 5),
            status["active_mask"],
        )
        if action and result_key != self._last_calibration_result_key:
            axis_name = {0x00: "SP", 0x01: "FY"}.get(status["last_axis"], "未知轴")
            action_name = ELECTRICAL_CALIBRATION_ACTION_NAMES.get(action, f"未知动作0x{action:02X}")
            if status["accepted"]:
                self.log_message(
                    f"下位机已接受{axis_name} {action_name}："
                    f"偏置SP={status['offset_sp']:.4f}°，FY={status['offset_fy']:.4f}°"
                )
            else:
                self.log_message(f"下位机拒绝{axis_name} {action_name}")
        self._last_calibration_result_key = result_key
        return True

    def handle_adc_phase_current_report_frame(self, frame):
        try:
            status = parse_adc_phase_current_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False
        axis = int(status["axis"])
        self.adc_phase_current_status[axis] = status
        if self.electrical_calibration_dialog and self.electrical_calibration_dialog.isVisible():
            self.electrical_calibration_dialog.update_adc_phase_current(status)
        return True

    def _refresh_fy_limit_ui(self):
        fy_min, fy_max = get_fy_soft_limits()
        lbl = vars(self).get("lbl_fy_limit")
        if lbl is not None:
            if fy_min > fy_max:
                lbl.setText(f"俯仰软限位 {fy_min:g}°→0°→{fy_max:g}°")
            else:
                lbl.setText(f"俯仰软限位 {fy_min:g}°→{fy_max:g}°")
        gauge = vars(self).get("attitude_gauge")
        if gauge is not None:
            gauge.update()

    def handle_config_report_frame(self, frame):
        try:
            status = parse_config_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False

        axis = int(status["axis"])
        self.config_status[axis] = status
        if axis == 0x01:
            try:
                set_fy_soft_limits(status["fy_limit_min_deg"], status["fy_limit_max_deg"])
                self._refresh_fy_limit_ui()
            except ValueError:
                pass
        if self.config_dialog and self.config_dialog.isVisible():
            self.config_dialog.update_status(status)

        action = status["last_action"]
        if action != 0:
            axis_name = "SP" if axis == 0x00 else "FY"
            act_name = CONFIG_ACTION_NAMES.get(action, f"动作{action}")
            if status["accepted"]:
                extra = ""
                if action == 1:
                    extra = f"（Flash 序号 #{status['flash_sequence']}）"
                elif action == 3:
                    extra = f"（{status['fy_limit_min_deg']:g}° → {status['fy_limit_max_deg']:g}°）"
                self.log_success(f"{axis_name} {act_name} 成功{extra}")
            else:
                self.log_warn(f"{axis_name} {act_name} 被下位机拒绝（请确认该轴已停机）")
        return True

    def request_config_status(self, axis, manual=False):
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(build_config_query_frame(axis), log_success=manual)
        if sent and manual:
            self.log_info(f"已查询 {'SP' if axis == 0 else 'FY'} 配置与 Flash 状态")
        return sent

    def send_fy_soft_limits(self, min_deg, max_deg):
        try:
            frame = build_fy_limits_set_frame(min_deg, max_deg)
        except ValueError as exc:
            self.log_warn(f"俯仰软限位无效: {exc}")
            return False
        if not self.is_connected:
            set_fy_soft_limits(min_deg, max_deg)
            self._refresh_fy_limit_ui()
            self.log_success(f"[仿真] 俯仰软限位已更新：{min_deg:g}° → {max_deg:g}°")
            return True
        if self.send_serial_data(frame, log_success=False):
            self.log_info(f"已发送俯仰软限位：{min_deg:g}° → {max_deg:g}°（等待下位机确认）")
            return True
        return False

    def send_save_flash(self, axis):
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        if self.send_serial_data(build_config_save_flash_frame(axis), log_success=False):
            self.log_info(f"已请求将 {'方位轴(SP)' if axis == 0 else '俯仰轴(FY)'} 当前参数写入内部 Flash...")
            QTimer.singleShot(350, lambda a=axis: self.request_config_status(a, manual=False))
            return True
        return False

    def send_reset_flash(self, axis):
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        if self.send_serial_data(build_config_reset_flash_frame(axis), log_success=False):
            self.log_warn(f"已请求清空 {'方位轴(SP)' if axis == 0 else '俯仰轴(FY)'} Flash 并恢复默认参数...")
            QTimer.singleShot(350, lambda a=axis: self.request_config_status(a, manual=False))
            return True
        return False

    def open_system_config(self):
        if self.config_dialog and self.config_dialog.isVisible():
            self.config_dialog.raise_()
            self.config_dialog.activateWindow()
            return
        if self.config_dialog is None:
            self.config_dialog = SystemConfigDialog(self)
        self.config_dialog.set_connected(self.is_connected)
        for st in self.config_status.values():
            self.config_dialog.update_status(st)
        self.config_dialog.show()

    def handle_experiment_report_frame(self, frame):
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
                f"阶次={status['active_order']}, 完成={int(status['sweep_complete'])}, "
                f"已完成阶数={status['completed_order_count']}"
            )
            if not status["runtime_enabled"]:
                self.log_message("警告: 当前固件已锁定基线，运行时实验模式不可用")
            if status["sweep_complete"] and status["completed_order_count"] > 0:
                QTimer.singleShot(150, self.query_experiment_results)
        return True

    def handle_eso_report_frame(self, frame):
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
                self.log_message(f"警告: ESO补偿已触及±{status['current_limit_a']:.2f} A独立限幅")
            elif status["eso_active"]:
                self.log_message(
                    f"ESO运行中: 带宽={status['bandwidth_rad_s']:.1f} rad/s, "
                    f"增益={status['compensation_gain']:.2f}, 限幅={status['current_limit_a']:.2f} A"
                )
        return True

    def handle_lff_report_frame(self, frame):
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
            if status["dropped_revolution_count"] > previous.get("dropped_revolution_count", 0):
                self.log_message(
                    f"警告: 学习前馈后台处理未及时完成，累计丢弃{status['dropped_revolution_count']}圈"
                )
            if status["update_count"] > previous.get("update_count", 0):
                self.log_message(
                    f"学习表已更新#{status['update_count']}: 总圈={status['revolution_count']}, "
                    f"有效圈={status['covered_revolution_count']}, 选中阶次={status['selected_order_count']}/41, "
                    f"表峰值={status['table_peak_current_a']:.4f} A"
                )
                if status["update_count"] > self._last_auto_lff_order_update:
                    self._last_auto_lff_order_update = status["update_count"]
                    QTimer.singleShot(120, lambda: self.query_lff_order_diagnostics(manual=False))
            elif status["learning_active"] and not previous.get("learning_active", False):
                self.log_message(f"学习前馈正在采集: 策略={status['learning_mode']}，等待完整机械圈")
        return True

    def handle_lff_order_report_frame(self, frame):
        try:
            result = parse_lff_order_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False
        update_count = result["update_count"]
        self.lff_order_results.setdefault(update_count, {})[result["order"]] = result
        self._pending_lff_order_keys.discard(result["order"])
        if not self._pending_lff_order_keys:
            received = len(self.lff_order_results.get(update_count, {}))
            self.log_message(f"学习更新#{update_count}逐阶诊断读取完成: {received}/41阶")
        return True

    def handle_lff_table_report_frame(self, frame):
        try:
            result = parse_lff_table_report_frame(frame)
        except ValueError as exc:
            self.log_message(str(exc))
            return False
        start_bin = int(result["start_bin"])
        self.lff_table_dc_current_a = result["dc_current_a"]
        for offset, value in enumerate(result["ac_current_a"]):
            bin_index = start_bin + offset
            if bin_index < 720:
                self.lff_table_values[bin_index] = value
        self._pending_lff_table_bins.discard(start_bin)
        if not self._pending_lff_table_bins and len(self.lff_table_values) == 720:
            values = np.asarray([self.lff_table_values[i] for i in range(720)], dtype=float)
            self.log_message(
                f"学习表读取完成: DC={self.lff_table_dc_current_a:.4f} A，"
                f"AC均值={np.mean(values):.6f} A，AC峰值={np.max(np.abs(values)):.4f} A"
            )
        return True

    def handle_sweep_result_report_frame(self, frame):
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
            valid_count = sum(1 for item in self.experiment_results.values() if item["valid"])
            self.log_message(f"扫频结果查询完成: 收到{len(self.experiment_results)}阶，其中{valid_count}阶有效")
        return True

    # ------------------------------------------------------------------
    # Power State & Axis Control
    # ------------------------------------------------------------------
    def apply_azimuth_power_state(self, state):
        self.apply_axis_power_state(0x00, state)

    def apply_elevation_power_state(self, state):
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
            axis_name = "方位"
        else:
            previous_state = self.el_power_state
            self.el_power_state = state
            self.device_power_status = (state == 2)
            axis_name = "俯仰"

        self._update_power_pills()
        if previous_state != state:
            state_text = {0: "已停机", 1: "等待编码器有效数据", 2: "已使能"}[state]
            self.log_message(f"{axis_name}轴状态更新: {state_text}")

    def _send_axis_power_command(self, axis, enable):
        axis_name = "方位" if axis == 0x00 else "俯仰"
        action = "开机" if enable else "停机"
        if not self.is_connected:
            self.log_message(f"串口未连接，无法发送{axis_name}轴{action}指令")
            return False
        if enable and (axis in self._stop_pending or axis in self._offline_axes):
            self.log_message(f"{axis_name}轴未确认停机或离线，暂不使能")
            return False
        command = build_axis_power_frame(axis, enable)
        if self.send_serial_data(command, log_success=False):
            if not enable:
                self._stop_pending[axis] = time.monotonic()
                self._telemetry_power[axis] = None
            if axis == 0x00:
                self.az_power_state = -1 if enable else -2
                self.device_power2_status = False
            else:
                self.el_power_state = -1 if enable else -2
                self.device_power_status = False
            self._update_power_pills()
            self.log_message(f"{axis_name}轴{action}指令已发送: {command.hex().upper()}")
            if enable:
                self.target_sync_valid = False
                QTimer.singleShot(100, self.request_target_angles)
                QTimer.singleShot(300, self.request_target_angles)
            return True
        self.log_message(f"{axis_name}轴{action}指令发送失败")
        return False

    def _toggle_az_power(self, checked):
        if not checked:
            if self.vtraj_active and self.el_power_state != 2:
                self.set_virtual_trajectory_active(False, reason="双轴停机")
            if self.experiment_sweep_is_running():
                self.stop_experiment_sweep()
            if self.learning_is_running():
                self.pause_learning_feedforward()
        if self.is_connected:
            ok = self._send_axis_power_command(0x00, checked)
            if not ok:
                self._update_power_pills()
            return
        # Offline simulation
        self.az_power_state = 2 if checked else 0
        self.device_power2_status = checked
        if not checked:
            self._sim_az_speed_mode = False
            self.current_az_speed_target = 0.0
        self._update_power_pills()
        self.log_info(f"[仿真] 方位轴已{'使能' if checked else '停机'}")

    def _toggle_el_power(self, checked):
        if not checked and self.vtraj_active and self.az_power_state != 2:
            self.set_virtual_trajectory_active(False, reason="双轴停机")
        if self.is_connected:
            ok = self._send_axis_power_command(0x01, checked)
            if not ok:
                self._update_power_pills()
            return
        self.el_power_state = 2 if checked else 0
        self.device_power_status = checked
        if not checked:
            self._sim_el_speed_mode = False
            self.current_el_speed_target = 0.0
        self._update_power_pills()
        self.log_info(f"[仿真] 俯仰轴已{'使能' if checked else '停机'}")

    def _emergency_stop(self):
        if self.vtraj_active:
            self.set_virtual_trajectory_active(False, reason="触发急停")
        if self.is_connected:
            if self.experiment_sweep_is_running():
                self.stop_experiment_sweep()
            if self.learning_is_running():
                self.pause_learning_feedforward()
            self.stop_active_electrical_calibration()
            self._send_axis_power_command(0x00, False)
            self._send_axis_power_command(0x01, False)
        else:
            self.az_power_state = 0
            self.el_power_state = 0
            self.device_power2_status = False
            self.device_power_status = False
            self._sim_az_speed_mode = False
            self._sim_el_speed_mode = False
            self.current_az_speed_target = 0.0
            self.current_el_speed_target = 0.0
            self.current_az_target = self.current_az_actual
            self.current_el_target = self.current_el_actual
            self._update_power_pills()
        self.log_error("触发一键急停 (E-STOP)：双轴已立即发送停机指令！")

    # ------------------------------------------------------------------
    # Mode, Target Angle, Jog, Speed, Payload
    # ------------------------------------------------------------------
    def _update_servo_controls_enabled(self, is_servo):
        for w in (
            self.btn_up, self.btn_down, self.btn_left, self.btn_right,
            self.btn_home, self.btn_send_pos, self.btn_send_speed
        ):
            w.setEnabled(is_servo)

    def _set_mode(self, mode):
        if mode == self.current_mode:
            return
        if mode == "tracking" and self.vtraj_active:
            self.set_virtual_trajectory_active(False, reason="切换到 RK3588 视觉目标跟踪模式")

        if self.is_connected:
            if not self.send_serial_data(build_tracking_enable_command(mode == "tracking"), log_success=False):
                self.btn_mode_servo.setChecked(self.current_mode == "servo")
                self.btn_mode_track.setChecked(self.current_mode == "tracking")
                return

        self.current_mode = mode
        is_servo = (mode == "servo")
        self._update_servo_controls_enabled(is_servo)
        if mode == "tracking" and self.input_video_ip.text().strip() and self.video_worker is None:
            self._start_video_stream()
        self._sync_hud()
        self.log_info("工作模式 → " + ("伺服控制模式" if is_servo else "RK3588 视觉目标跟踪模式（手动指令已锁定）"))

    def _stop_vtraj_on_manual(self):
        if self.vtraj_active:
            self.set_virtual_trajectory_active(False, reason="手动指令介入")

    def _set_step_size(self, val):
        self.step_size = float(val)
        self.log_info(f"手动点动步长设为 {val:g}°/次")

    def _jog_az(self, direction):
        self._stop_vtraj_on_manual()
        if self.az_power_state != 2:
            self.log_warn("方位轴未使能，无法点动")
            return
        self._sim_az_speed_mode = False
        new_az = normalize_angle_deg(self.current_az_target + direction * self.step_size)
        if self.is_connected:
            if not self.send_serial_data(build_single_angle_frame(0x00, new_az), log_success=False):
                return
        self.current_az_target = new_az
        self.input_az_target.setText(f"{new_az:.3f}")
        self.log_info(f"方位轴点动 {'+' if direction > 0 else '-'}{self.step_size:g}° → 目标 {new_az:.2f}°")

    def _jog_el(self, direction):
        self._stop_vtraj_on_manual()
        if self.el_power_state != 2:
            self.log_warn("俯仰轴未使能，无法点动")
            return
        self._sim_el_speed_mode = False
        req = self.current_el_target + direction * self.step_size
        clamped = clamp_fy_target_angle(req)
        if clamped == self.current_el_target and clamped != normalize_angle_deg(req):
            self.log_warn(f"俯仰轴已触及软限位 {clamped:.1f}°，禁止继续向外移动")
            return
        if self.is_connected:
            if not self.send_serial_data(build_single_angle_frame(0x01, clamped), log_success=False):
                return
        self.current_el_target = clamped
        self.input_el_target.setText(f"{clamped:.3f}")
        self.log_info(f"俯仰轴点动 {'+' if direction > 0 else '-'}{self.step_size:g}° → 目标 {clamped:.2f}°")

    def _go_home(self):
        self._stop_vtraj_on_manual()
        self._sim_az_speed_mode = False
        self._sim_el_speed_mode = False
        if self.is_connected:
            if not self.send_serial_data(build_dual_angle_frame(245.0, 0.0), log_success=False):
                return
        self.current_az_target = 245.0
        self.current_el_target = 0.0
        self.input_az_target.setText("245.000")
        self.input_el_target.setText("0.000")
        self.log_success("发送双轴归位指令：AZ = 245.00°, EL = 0.00°")

    def send_target_angle(self):
        if self.current_mode != "servo":
            self.log_message("当前处于图像跟踪模式，禁止发送期望角度指令")
            return
        if vars(self).get("vtraj_active", False):
            self._stop_vtraj_on_manual()

        try:
            az_value_str = self.input_az_target.text().strip()
            el_value_str = self.input_el_target.text().strip()
            if not az_value_str and not el_value_str:
                self.log_message("错误: 请至少输入一个轴的角度值")
                return

            az_value = float(az_value_str) if az_value_str else None
            el_value = float(el_value_str) if el_value_str else None
            values = [v for v in (az_value, el_value) if v is not None]
            if not all(np.isfinite(v) for v in values):
                self.log_message("错误: 角度必须是有限数值")
                return

            if el_value is not None:
                limited_el = clamp_fy_target_angle(el_value)
                if limited_el != el_value:
                    self.log_message(f"俯仰目标 {el_value:g}° 超出软件限位，已限制为 {limited_el:g}°")
                    el_value = limited_el
                    self.input_el_target.setText(f"{el_value:.3f}")

            if not self.is_connected:
                # Offline simulation mode
                self._sim_az_speed_mode = False
                self._sim_el_speed_mode = False
                if az_value is not None:
                    self.current_az_target = normalize_angle_deg(az_value)
                if el_value is not None:
                    self.current_el_target = el_value
                self.log_success(
                    f"[仿真] 目标角度已更新：AZ={self.current_az_target:.2f}°, EL={self.current_el_target:.2f}°"
                )
                return

            if az_value is not None and el_value is not None:
                data = build_dual_angle_frame(az_value, el_value)
                description = f"双轴: AZ={az_value:g}°, EL={el_value:g}°"
            elif az_value is not None:
                data = build_single_angle_frame(0x00, az_value)
                description = f"方位轴: AZ={az_value:g}°"
            else:
                data = build_single_angle_frame(0x01, el_value)
                description = f"俯仰轴: EL={el_value:g}°"

            if self.send_serial_data(data):
                if az_value is not None:
                    self.current_az_target = az_value
                if el_value is not None:
                    self.current_el_target = el_value
                self.target_sync_valid = (az_value is not None and el_value is not None)
                self.log_message(f"角度指令发送成功，{description}")
            else:
                self.log_message("角度指令发送失败")
        except Exception as exc:
            self.log_message(f"发送指令失败: {exc}")

    def _sync_target_from_actual(self):
        if self.is_connected:
            self.request_target_angles()
            return
        self.current_az_target = self.current_az_actual
        self.current_el_target = self.current_el_actual
        self.input_az_target.setText(f"{self.current_az_actual:.3f}")
        self.input_el_target.setText(f"{self.current_el_actual:.3f}")
        self.log_info(f"[仿真] 已同步当前角度：AZ={self.current_az_actual:.2f}°, EL={self.current_el_actual:.2f}°")

    def request_target_angles(self):
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        if self.send_serial_data(build_target_query_frame(), log_success=False):
            self.log_message("已请求下位机期望角度")
            return True
        return False

    def send_speed_target(self):
        if self.current_mode != "servo":
            self.log_message("当前处于图像跟踪模式，禁止发送速度指令")
            return
        self._stop_vtraj_on_manual()

        speed_rpm = float(self.input_speed_target.value())
        if not np.isfinite(speed_rpm):
            self.log_message("错误: 请输入有效的速度值")
            return
        axis = int(self.speed_axis_combo.currentData())
        axis_name = "方位" if axis == 0x00 else "俯仰"

        if not self.is_connected:
            if axis == 0x00:
                if self.az_power_state != 2:
                    self.log_warn("方位轴未使能，无法执行速度指令")
                    return
                self._sim_az_speed_mode = True
                self.current_az_speed_target = speed_rpm
            else:
                if self.el_power_state != 2:
                    self.log_warn("俯仰轴未使能，无法执行速度指令")
                    return
                self._sim_el_speed_mode = True
                self.current_el_speed_target = speed_rpm
            self.log_success(f"[仿真] {axis_name}轴速度指令：{speed_rpm:g} RPM")
            return

        data = build_speed_frame(axis, speed_rpm)
        if self.send_serial_data(data, log_success=False):
            self._speed_command_sequence += 1
            seq = self._speed_command_sequence
            self._pending_by_axis[axis] = (seq, speed_rpm)
            self._pending_speed_target = speed_rpm
            self._pending_speed_axis = axis
            self._speed_command_comm_baseline = (
                self.last_rx_valid_frame_count,
                self.last_rx_invalid_frame_count,
                self.last_rx_dropped_frame_count,
                self.last_rx_uart_error_count,
            )
            self.log_message(f"速度指令已写入串口，等待下位机确认: {axis_name}={speed_rpm:g} RPM")
            power_state = self.az_power_state if axis == 0x00 else self.el_power_state
            if power_state != 2:
                self.log_warn(f"提示: 当前{axis_name}轴未使能，即使目标被接收，电机也暂时不会转")
            QTimer.singleShot(600, lambda s=seq, a=axis: self.check_speed_command_ack(s, a))
        else:
            self.log_message("速度指令发送失败")

    def check_speed_command_ack(self, command_sequence, axis):
        if self._pending_by_axis.get(axis, (None,))[0] == command_sequence:
            self._pending_by_axis.pop(axis)
            self.log_warn("警告: 600 ms 内未收到速度指令确认，速度目标没有可靠进入控制器")

    def _stop_speed_command(self):
        self._stop_vtraj_on_manual()
        self.input_speed_target.setValue(0.0)
        if not self.is_connected:
            self._sim_az_speed_mode = False
            self._sim_el_speed_mode = False
            self.current_az_speed_target = 0.0
            self.current_el_speed_target = 0.0
            self.current_az_target = self.current_az_actual
            self.current_el_target = self.current_el_actual
            self.log_info("[仿真] 已归零停转 (0 RPM)")
            return
        self.send_speed_target()

    def _on_payload_toggled(self, feature_name, checked):
        if self.is_connected:
            self.send_serial_data(build_payload_feature_frame(self.current_mode, feature_name, checked), log_success=False)
        self._sync_hud()
        labels = {"visible_light": "可见光", "infrared": "红外", "laser": "激光测距"}
        self.log_info(f"光电载荷 [{labels[feature_name]}] 已{'开启' if checked else '关闭'}")

    # ------------------------------------------------------------------
    # PID, Experiment, ESO, LFF & Calibration Requests & Exports
    # ------------------------------------------------------------------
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
        if axis_code in (0x00, 0x01):
            self.pid_cache[(mode_code, axis_code, loop_code)] = tuple(params)

    def request_pid_params(self, mode_code, axis_code, loop_code=0xFF):
        if not self.is_connected or axis_code not in (0x00, 0x01):
            return False
        return self.send_serial_data(build_pid_query_frame(mode_code, axis_code, loop_code), log_success=False)

    def send_pid_packet(self, mode_code, feature_code, axis_code, loop_code, params):
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        try:
            frame = build_pid_set_frame(mode_code, feature_code, axis_code, loop_code, params)
        except ValueError as exc:
            self.log_message(str(exc))
            return False
        if self.send_serial_data(frame, log_success=False):
            self.update_pid_cache(mode_code, axis_code, loop_code, params)
            return True
        return False

    def request_electrical_calibration_status(self, manual=False):
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(build_electrical_calibration_query_frame(), log_success=manual)
        if sent and manual:
            self.log_message("已请求双轴电角度标定状态")
        return sent

    def request_adc_phase_current(self, axis, manual=False):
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
        self.log_message(f"已请求{axis_name}停止并重新校准电流零点，请等待三相电流状态刷新")
        return True

    def send_electrical_calibration_command(self, action, axis, value=0.0):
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
        detail = ""
        if int(action) == ELECTRICAL_CALIBRATION_ACTION_START:
            detail = f"，Ud={float(value):.3f} V，Uq=0"
        elif int(action) == ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET:
            detail = f"，偏置={float(value):.4f}°"
        self.log_message(f"已发送{axis_name} {action_name}{detail}")
        return True

    def stop_active_electrical_calibration(self):
        active_mask = int(self.electrical_calibration_status.get("active_mask", 0))
        stopped = False
        for axis, bit in ((0x00, 0x01), (0x01, 0x02)):
            if active_mask & bit:
                stopped = self.send_electrical_calibration_command(
                    ELECTRICAL_CALIBRATION_ACTION_STOP, axis, 0.0
                ) or stopped
        return stopped

    def request_experiment_status(self, manual=False):
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(build_experiment_query_frame(), log_success=manual)
        if sent and manual:
            self.log_message("已请求下位机实验状态")
        return sent

    def request_eso_status(self, manual=False):
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(build_eso_query_frame(), log_success=manual)
        if sent and manual:
            self.log_message("已请求下位机ESO状态")
        return sent

    def request_lff_status(self, manual=False):
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        sent = self.send_serial_data(build_lff_query_frame(), log_success=manual)
        if sent and manual:
            self.log_message("已请求下位机学习前馈状态")
        return sent

    def poll_experiment_status(self):
        if self.is_connected and self.experiment_dialog and self.experiment_dialog.isVisible():
            self._experiment_poll_counter += 1
            self.request_eso_status(manual=False)
            if self._experiment_poll_counter % 5 == 0:
                self.request_experiment_status(manual=False)
                self.request_lff_status(manual=False)

    def _experiment_config_from_dialog(self):
        if not self.experiment_dialog:
            raise ValueError("实验控制面板尚未打开")
        return self.experiment_dialog.experiment_config()

    def _send_experiment_config(self, flags=0, mode_override=None, action_text="应用实验配置"):
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        try:
            config = self._experiment_config_from_dialog()
            if mode_override is not None:
                config["mode"] = int(mode_override)
            send_flags = int(flags)
            if config["noise_enabled"] and config["mode"] in (4, 5):
                send_flags |= 0x10
            configured_injection_a = (
                config["injection_a"] if config["mode"] == 6 else config["noise_amplitude_a"]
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
            f"学习策略={config['learning_mode']}, 阶次={config['start_order']}~{config['end_order']}, "
            f"flags=0x{send_flags:02X}"
        )
        QTimer.singleShot(120, lambda: self.request_experiment_status(manual=False))
        return True

    def apply_experiment_config(self):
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
                lambda: self._send_experiment_config(flags=0x00, action_text="已应用实验配置"),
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
            f"增益={config['compensation_gain']:.2f}, 独立限幅={config['current_limit_a']:.2f} A"
        )
        QTimer.singleShot(100, lambda: self.request_eso_status(manual=False))
        return True

    def apply_eso_config(self):
        return self._send_eso_config("已应用ESO参数并复位状态")

    def reset_eso_state(self):
        return self._send_eso_config("已请求复位ESO状态")

    def reset_experiment_sweep(self):
        self.clear_local_experiment_results()
        self._send_experiment_config(flags=0x08, action_text="已请求清空扫频结果")

    def clear_learning_table(self):
        active_mode = self.experiment_status.get("active_mode")
        if active_mode not in EXPERIMENT_MODE_NAMES:
            try:
                active_mode = self._experiment_config_from_dialog()["mode"]
            except ValueError as exc:
                self.log_message(str(exc))
                return
        if self._send_experiment_config(flags=0x02, mode_override=active_mode, action_text="已请求清空学习表"):
            self.lff_status = {}
            QTimer.singleShot(150, lambda: self.request_lff_status(False))

    def start_learning_feedforward(self):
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
            self.log_message("错误: 当前下位机模式与界面选择不一致，请先点击“应用配置”")
            return
        if self.az_power_state != 2:
            self.log_message("错误: 方位轴尚未使能，禁止启动学习")
            return
        speed_statistics = self.recent_speed_statistics()
        if speed_statistics is None:
            self.log_message("错误: 需要先连续接收至少1秒速度遥测，再启动学习")
            return
        if self.last_foc_fault_code not in (None, 0):
            self.log_message(f"错误: 控制器故障码为{self.last_foc_fault_code}，禁止启动学习")
            return
        self.log_message(
            f"学习启动检查通过：近2秒均值={speed_statistics['mean']:.3f} RPM，"
            f"标准差={speed_statistics['standard_deviation']:.3f} RPM"
        )
        if self._send_experiment_config(flags=0x01, mode_override=active_mode, action_text="已开始/继续学习前馈"):
            QTimer.singleShot(150, lambda: self.request_lff_status(False))

    def pause_learning_feedforward(self):
        active_mode = self.experiment_status.get("active_mode")
        if active_mode not in EXPERIMENT_MODE_NAMES:
            try:
                active_mode = self._experiment_config_from_dialog()["mode"]
            except ValueError as exc:
                self.log_message(str(exc))
                return
        if self._send_experiment_config(flags=0x00, mode_override=active_mode, action_text="已暂停学习并保留学习表"):
            QTimer.singleShot(150, lambda: self.request_lff_status(False))

    def learning_is_running(self):
        return bool(
            self.lff_status.get("learning_active", self.experiment_status.get("learning_active", False))
        )

    def start_experiment_sweep(self):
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
                f"错误: 近2秒速度不满足扫频条件：均值={speed_statistics['mean']:.3f} RPM，"
                f"范围={speed_statistics['minimum']:.3f}~{speed_statistics['maximum']:.3f} RPM；"
                "要求均值4.75~5.25 RPM且所有样本位于3.5~6.5 RPM"
            )
            return
        if self.last_foc_fault_code not in (None, 0):
            self.log_message(f"错误: 控制器故障码为{self.last_foc_fault_code}，禁止启动扫频")
            return
        self.log_message(
            f"扫频启动检查通过：近2秒均值={speed_statistics['mean']:.3f} RPM，"
            f"标准差={speed_statistics['standard_deviation']:.3f} RPM"
        )
        if self._send_experiment_config(flags=0x04, action_text="已启动固定前馈扫频"):
            self.experiment_results.clear()
            self._pending_experiment_result_orders.clear()
            if self.experiment_dialog:
                self.experiment_dialog.clear_result_table()

    def stop_experiment_sweep(self):
        active_mode = self.experiment_status.get("active_mode", 6)
        self._send_experiment_config(flags=0x00, mode_override=active_mode, action_text="已停止扫频注入")

    def experiment_sweep_is_running(self):
        return (
            self.experiment_status.get("active_mode") == 6 and
            self.experiment_status.get("sweep_state") in (1, 2, 3, 4) and
            not self.experiment_status.get("sweep_complete", False)
        )

    def return_experiment_baseline(self):
        if self._send_experiment_config(flags=0x00, mode_override=0, action_text="已请求返回基线模式"):
            if self.experiment_dialog:
                idx = self.experiment_dialog.mode_combo.findData(0)
                if idx >= 0:
                    self.experiment_dialog.mode_combo.setCurrentIndex(idx)

    def recent_speed_statistics(self, window_seconds=2.0):
        if not self._recent_speed_samples:
            return None
        latest_time = self._recent_speed_samples[-1][0]
        cutoff_time = latest_time - float(window_seconds)
        samples = [
            (ts, rpm) for ts, rpm in self._recent_speed_samples
            if ts >= cutoff_time and np.isfinite(rpm)
        ]
        if len(samples) < 8 or (samples[-1][0] - samples[0][0]) < 1.0:
            return None
        values = np.asarray([s[1] for s in samples], dtype=float)
        return {
            "mean": float(np.mean(values)),
            "minimum": float(np.min(values)),
            "maximum": float(np.max(values)),
            "standard_deviation": float(np.std(values)),
            "sample_count": int(values.size),
        }

    def record_recent_speed_sample(self, speed_deg_s):
        speed_rpm = float(speed_deg_s) / 6.0
        now = time.monotonic()
        self._recent_speed_samples.append((now, speed_rpm))
        cutoff = now - 3.0
        self._recent_speed_samples = [s for s in self._recent_speed_samples if s[0] >= cutoff]

    def request_lff_order_diagnostic(self, order):
        if not self.is_connected:
            return False
        try:
            frame = build_lff_order_query_frame(order)
        except (TypeError, ValueError) as exc:
            self.log_message(f"学习逐阶查询参数无效: {exc}")
            return False
        return self.send_serial_data(frame, log_success=False)

    def query_lff_order_diagnostics(self, manual=False):
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        self._pending_lff_order_keys = set(range(41))
        for index, order in enumerate(range(41)):
            QTimer.singleShot(index * 45, lambda ov=order: self.request_lff_order_diagnostic(ov))
        QTimer.singleShot(41 * 45 + 800, self.finish_lff_order_query)
        if manual:
            self.log_message("正在读取0~40阶学习诊断")
        return True

    def finish_lff_order_query(self):
        if self._pending_lff_order_keys:
            missing = ",".join(str(o) for o in sorted(self._pending_lff_order_keys))
            self.log_message(f"学习逐阶诊断缺少阶次: {missing}")

    def request_lff_table_chunk(self, start_bin):
        if not self.is_connected:
            return False
        try:
            frame = build_lff_table_query_frame(start_bin)
        except (TypeError, ValueError) as exc:
            self.log_message(f"学习表查询参数无效: {exc}")
            return False
        return self.send_serial_data(frame, log_success=False)

    def query_lff_table(self, manual=False):
        if not self.is_connected:
            if manual:
                self.log_message("错误: 请先连接串口")
            return False
        starts = list(range(0, 720, 16))
        self.lff_table_values.clear()
        self._pending_lff_table_bins = set(starts)
        for index, start_bin in enumerate(starts):
            QTimer.singleShot(index * 45, lambda sv=start_bin: self.request_lff_table_chunk(sv))
        QTimer.singleShot(len(starts) * 45 + 800, self.finish_lff_table_query)
        if manual:
            self.log_message("正在读取720槽零均值学习表")
        return True

    def finish_lff_table_query(self):
        if self._pending_lff_table_bins:
            self.log_message(f"学习表读取不完整，缺少{len(self._pending_lff_table_bins)}个分块")

    def export_lff_order_diagnostics(self):
        if not self.lff_order_results:
            self.log_message("没有逐阶诊断数据，请先点击“查询逐阶诊断”")
            return
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename, _ = QFileDialog.getSaveFileName(
            self, "导出学习逐阶诊断", f"学习前馈逐阶诊断_{ts}.csv", "CSV 表格 (*.csv);;所有文件 (*)"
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
        with open(filename, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.writer(f)
            writer.writerow(headers)
            for uc in sorted(self.lff_order_results):
                meta = self.lff_update_metadata.get(uc, {})
                for order in sorted(self.lff_order_results[uc]):
                    r = self.lff_order_results[uc][order]
                    writer.writerow((
                        uc, r["learning_mode"],
                        int(meta.get("training_noise_enabled", False)),
                        meta.get("training_noise_amplitude_a", ""),
                        meta.get("training_noise_seed", ""),
                        order, int(r["selected"]), r["rho"],
                        r["residual_cos_current_a"], r["residual_sin_current_a"],
                        np.hypot(r["residual_cos_current_a"], r["residual_sin_current_a"]),
                        r["learned_cos_current_a"], r["learned_sin_current_a"],
                        np.hypot(r["learned_cos_current_a"], r["learned_sin_current_a"]),
                    ))
        self.log_success(f"学习逐阶诊断已导出: {Path(filename).name}")

    def export_lff_table(self):
        if len(self.lff_table_values) != 720:
            self.log_message("学习表尚未完整读取，请先点击“读取 720 槽学习表”")
            return
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename, _ = QFileDialog.getSaveFileName(
            self, "导出学习前馈位置表", f"学习前馈位置表_{ts}.csv", "CSV 表格 (*.csv);;所有文件 (*)"
        )
        if not filename:
            return
        if not filename.lower().endswith(".csv"):
            filename += ".csv"
        dc = float(self.lff_table_dc_current_a)
        with open(filename, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.writer(f)
            writer.writerow((
                "位置槽", "机械角中心(°)", "0阶平均负载电流(A)",
                "零均值位置交流电流(A)", "合成学习前馈电流(A)",
            ))
            for b in range(720):
                ac = self.lff_table_values[b]
                writer.writerow((b, (b + 0.5) * 360.0 / 720.0, dc, ac, dc + ac))
        self.log_success(f"学习前馈位置表已导出: {Path(filename).name}")

    def request_experiment_result(self, order):
        if not self.is_connected:
            return False
        try:
            frame = build_sweep_result_query_frame(order)
        except (TypeError, ValueError) as exc:
            self.log_message(f"扫频结果查询参数无效: {exc}")
            return False
        return self.send_serial_data(frame, log_success=False)

    def query_experiment_results(self):
        if not self.is_connected:
            self.log_message("错误: 请先连接串口")
            return False
        if self.experiment_dialog:
            cfg = self.experiment_dialog.experiment_config()
            start_order, end_order = cfg["start_order"], cfg["end_order"]
        else:
            start_order, end_order = self._last_sweep_start_order, self._last_sweep_end_order
        completed = int(self.experiment_status.get("completed_order_count", 0))
        if completed > 0:
            end_order = min(end_order, start_order + completed - 1)
        orders = list(range(start_order, end_order + 1))
        if not orders:
            self.log_message("没有可查询的扫频阶次")
            return False
        self.experiment_results.clear()
        self._pending_experiment_result_orders = set(orders)
        if self.experiment_dialog:
            self.experiment_dialog.clear_result_table()
        for idx, order in enumerate(orders):
            QTimer.singleShot(idx * 80, lambda ov=order: self.request_experiment_result(ov))
        QTimer.singleShot(len(orders) * 80 + 1000, self.finish_experiment_result_query)
        self.log_message(f"正在查询扫频结果: 阶次{start_order}~{end_order}，共{len(orders)}阶")
        return True

    def finish_experiment_result_query(self):
        if self._pending_experiment_result_orders:
            missing = ",".join(str(o) for o in sorted(self._pending_experiment_result_orders))
            self.log_message(f"扫频结果查询未完成，缺少阶次: {missing}")

    def clear_local_experiment_results(self):
        self.experiment_results.clear()
        self._pending_experiment_result_orders.clear()
        if self.experiment_dialog:
            self.experiment_dialog.clear_result_table()
        self.log_message("已清空上位机扫频结果显示，下位机结果仍保留")

    def export_experiment_results(self):
        if not self.experiment_results:
            self.log_message("没有可导出的扫频结果，请先点击查询全部结果")
            return
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        filename, _ = QFileDialog.getSaveFileName(
            self, "导出固定前馈扫频结果", f"固定前馈扫频结果_{ts}.csv", "CSV 表格 (*.csv);;所有文件 (*)"
        )
        if not filename:
            return
        if not filename.lower().endswith(".csv"):
            filename += ".csv"
        headers = (
            "阶次", "结果有效", "基线余弦系数(RPM)", "基线正弦系数(RPM)",
            "响应余弦系数(RPM/A)", "响应正弦系数(RPM/A)", "响应幅值(RPM/A)",
            "建议余弦前馈电流(A)", "建议正弦前馈电流(A)", "建议单阶前馈幅值(A)",
        )
        with open(filename, "w", newline="", encoding="utf-8-sig") as f:
            writer = csv.writer(f)
            writer.writerow(headers)
            for order in sorted(self.experiment_results):
                r = self.experiment_results[order]
                writer.writerow((
                    order, 1 if r["valid"] else 0,
                    r["baseline_cos_rpm"], r["baseline_sin_rpm"],
                    r["response_cos_rpm_per_a"], r["response_sin_rpm_per_a"],
                    r["response_magnitude_rpm_per_a"],
                    r["recommended_cos_current_a"], r["recommended_sin_current_a"],
                    r["recommended_magnitude_a"],
                ))
        self.log_success(f"扫频结果已导出: {Path(filename).name}")

    # ------------------------------------------------------------------
    # Secondary Dialog Launchers
    # ------------------------------------------------------------------
    def open_pid_tuning(self):
        if self.pid_dialog and self.pid_dialog.isVisible():
            self.pid_dialog.raise_()
            self.pid_dialog.activateWindow()
            return
        if self.pid_dialog is None:
            self.pid_dialog = PidTuningDialog(self)
        self.pid_dialog.set_connected(self.is_connected)
        self.pid_dialog.refresh_from_cache()
        self.pid_dialog.show()

    def open_experiment_control(self):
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
            self.experiment_dialog.update_sweep_result(self.experiment_results[order])
        if self.last_az_speed_deg_s is not None:
            self.experiment_dialog.update_live_telemetry(
                self.last_az_speed_deg_s / 6.0,
                self.last_q_current_a,
                self.last_d_current_a,
                self.az_power_state,
                self.recent_speed_statistics(),
            )
        self.experiment_dialog.show()

    def open_electrical_calibration(self):
        if self.electrical_calibration_dialog and self.electrical_calibration_dialog.isVisible():
            self.electrical_calibration_dialog.raise_()
            self.electrical_calibration_dialog.activateWindow()
            return
        if self.electrical_calibration_dialog is None:
            self.electrical_calibration_dialog = ElectricalCalibrationDialog(self)
        self.electrical_calibration_dialog.set_connected(self.is_connected)
        if self.electrical_calibration_status:
            self.electrical_calibration_dialog.update_status(self.electrical_calibration_status)
        for st in self.adc_phase_current_status.values():
            self.electrical_calibration_dialog.update_adc_phase_current(st)
        self.electrical_calibration_dialog.show()

    # ------------------------------------------------------------------
    # Virtual Trajectory Generator (Works on Real Turntable & Simulator)
    # ------------------------------------------------------------------
    def _on_quick_vtraj_toggled(self, checked):
        if checked:
            self.control_tabs.setCurrentIndex(2)
        self.set_virtual_trajectory_active(checked)

    def _compute_vtraj_offset(self, shape, phase_rad, az_amp, el_amp):
        if shape == "figure8":
            sx, sy = math.sin(phase_rad), math.sin(2.0 * phase_rad)
        elif shape == "circle":
            sx, sy = math.cos(phase_rad), math.sin(phase_rad)
        elif shape == "az_sine":
            sx, sy = math.sin(phase_rad), 0.0
        else:
            sx, sy = 0.0, math.sin(phase_rad)
        return sx * az_amp, sy * el_amp, sx, sy

    def _build_vtraj_hud_path(self):
        shape = self.combo_vtraj_shape.currentData()
        az_amp = self.spin_vtraj_az_amp.value()
        el_amp = self.spin_vtraj_el_amp.value()
        rx = min(0.34, max(0.10, az_amp / 90.0 * 0.34))
        ry = min(0.30, max(0.08, el_amp / 45.0 * 0.30))
        pts = []
        for i in range(73):
            ph = 2.0 * math.pi * i / 72.0
            _, _, sx, sy = self._compute_vtraj_offset(shape, ph, az_amp, el_amp)
            pts.append((0.5 + sx * rx, 0.5 - sy * ry))
        return pts, rx, ry

    def _on_vtraj_param_changed(self):
        if self.vtraj_active:
            pts, _, _ = self._build_vtraj_hud_path()
            self.video_canvas.update_virtual_trajectory(
                self.video_canvas._virtual_pos.x(),
                self.video_canvas._virtual_pos.y(),
                preview_path=pts,
            )

    def set_virtual_trajectory_active(self, active, reason=None):
        active = bool(active)
        if active == self.vtraj_active:
            self.btn_vtraj_quick.setChecked(active)
            return

        if active:
            if self.is_connected and self._link_stale:
                self.log_warn("链路健康状态未知，禁止启动虚拟轨迹")
                self.btn_vtraj_quick.setChecked(False)
                return
            if not (self.az_power_state == 2 or self.el_power_state == 2):
                self.log_warn("双轴均未处于已使能状态，请先使能转台轴再启动虚拟轨迹")
                self.btn_vtraj_quick.setChecked(False)
                return

            if self.current_mode == "tracking":
                if self.is_connected:
                    self.send_serial_data(build_tracking_enable_command(False), log_success=False)
                self.current_mode = "servo"
                self.btn_mode_servo.setChecked(True)
                self._update_servo_controls_enabled(True)
                self.log_info("已切回上位机伺服位置控制，准备由虚拟轨迹接管双轴指令")

            self._sim_az_speed_mode = False
            self._sim_el_speed_mode = False
            self.vtraj_t = 0.0
            self._vtraj_tx_tick = 0
            if self.chk_vtraj_use_current.isChecked():
                self.vtraj_center_az = self.current_az_actual
                self.vtraj_center_el = clamp_fy_target_angle(self.current_el_actual)
            else:
                try:
                    self.vtraj_center_az = normalize_angle_deg(float(self.input_az_target.text().strip() or self.current_az_actual))
                    self.vtraj_center_el = clamp_fy_target_angle(float(self.input_el_target.text().strip() or self.current_el_actual))
                except ValueError:
                    self.vtraj_center_az = self.current_az_actual
                    self.vtraj_center_el = clamp_fy_target_angle(self.current_el_actual)

            self.vtraj_active = True
            self.btn_vtraj_quick.setChecked(True)
            self.btn_vtraj_run.setText("停止虚拟轨迹引导")
            self.btn_vtraj_run.setProperty("variant", "danger")
            self._repolish(self.btn_vtraj_run)

            pts, _, _ = self._build_vtraj_hud_path()
            self.video_canvas.update_virtual_trajectory(0.5, 0.5, "VIRTUAL TGT", preview_path=pts)
            self.video_canvas.set_virtual_trajectory_visible(True)
            self._sync_hud()

            target_desc = "真实转台串口实时下发" if self.is_connected else "离线仿真"
            self.log_success(
                f"已启动虚拟轨迹 [{self.combo_vtraj_shape.currentText()}] ({target_desc})："
                f"中心=({self.vtraj_center_az:.2f}°, {self.vtraj_center_el:.2f}°)"
            )
        else:
            self.vtraj_active = False
            self.btn_vtraj_quick.setChecked(False)
            self.btn_vtraj_run.setText("启动虚拟轨迹引导")
            self.btn_vtraj_run.setProperty("variant", "primary")
            self._repolish(self.btn_vtraj_run)
            self.video_canvas.set_virtual_trajectory_visible(False)
            self._sync_hud()
            self.log_info(f"虚拟轨迹已停止（{reason}）" if reason else "虚拟轨迹已停止，保持当前目标位置")

    def _step_virtual_trajectory(self, dt):
        self.vtraj_t += dt
        freq = self.spin_vtraj_freq.value()
        az_amp = self.spin_vtraj_az_amp.value()
        el_amp = self.spin_vtraj_el_amp.value()
        shape = self.combo_vtraj_shape.currentData()

        phase = 2.0 * math.pi * freq * self.vtraj_t
        d_az, d_el, sx, sy = self._compute_vtraj_offset(shape, phase, az_amp, el_amp)

        if self.vtraj_t < self.vtraj_ramp_sec:
            ramp = 0.5 * (1.0 - math.cos(math.pi * self.vtraj_t / self.vtraj_ramp_sec))
        else:
            ramp = 1.0

        cmd_az = normalize_angle_deg(self.vtraj_center_az + ramp * d_az)
        cmd_el = clamp_fy_target_angle(self.vtraj_center_el + ramp * d_el)
        self.current_az_target = cmd_az
        self.current_el_target = cmd_el

        rx = min(0.34, max(0.10, az_amp / 90.0 * 0.34))
        ry = min(0.30, max(0.08, el_amp / 45.0 * 0.30))
        nx = 0.5 + (ramp * sx) * rx
        ny = 0.5 - (ramp * sy) * ry
        self.video_canvas.update_virtual_trajectory(
            nx, ny, caption=f"VIRTUAL  AZ {cmd_az:5.1f}°  EL {cmd_el:4.1f}°"
        )

        if self.is_connected:
            if self._link_stale:
                self.set_virtual_trajectory_active(False, reason="健康帧中断")
                return
            # Alternate single-axis angle frames (10 Hz per axis, 1 RS485 write per 50 ms)
            # to avoid saturating F407's RS485 queue or triggering paired linked_move stop_both
            # on an occasional single-slot bus retry.
            send_az = (self._vtraj_tx_tick % 2 == 0)
            self._vtraj_tx_tick += 1
            if send_az and self.az_power_state == 2:
                self.send_serial_data(build_single_angle_frame(0x00, cmd_az), log_success=False)
            elif (not send_az) and self.el_power_state == 2:
                self.send_serial_data(build_single_angle_frame(0x01, cmd_el), log_success=False)
            elif self.az_power_state == 2:
                self.send_serial_data(build_single_angle_frame(0x00, cmd_az), log_success=False)
            elif self.el_power_state == 2:
                self.send_serial_data(build_single_angle_frame(0x01, cmd_el), log_success=False)

    # ------------------------------------------------------------------
    # RK3588 Video Stream & UDP ROI
    # ------------------------------------------------------------------
    def _toggle_video_cfg_bar(self, checked):
        self.video_cfg_bar.setVisible(checked)
        self.btn_video_cfg.setText("视频源 ▴" if checked else "视频源 ▾")

    def _toggle_video_stream(self):
        if self.video_worker is not None:
            self._stop_video_stream()
        else:
            self._start_video_stream()

    def _start_video_stream(self):
        if self.video_worker is not None:
            return
        address = self.input_video_ip.text().strip()
        url = address if "://" in address else f"http://{address}:{self.spin_video_port.value()}/stream.mjpg"
        try:
            parts = urlsplit(url)
            host = parts.hostname
            if not host or any(c.isspace() for c in host) or parts.port == 0:
                raise ValueError
            if "://" not in address:
                socket.inet_pton(socket.AF_INET, address)
        except (ValueError, OSError):
            self.log_warn("请输入有效的 RK3588 IPv4 地址或完整视频流 URL")
            self.btn_video_cfg.setChecked(True)
            return

        self._last_video_error = None
        self.video_board_ip = host
        worker = VideoStreamWorker(url, self)
        self.video_worker = worker
        worker.frame_ready.connect(self._on_video_frame)
        worker.status_changed.connect(self._on_video_status)
        worker.finished.connect(self._video_finished)
        for control in (self.input_video_ip, self.spin_video_port, self.spin_ctrl_port):
            control.setEnabled(False)
        self.btn_video_conn.setText("断开视频")
        self._set_pill(self.lbl_video_pill, "连接中", "warn")
        self._sync_hud()
        worker.start()
        self.log_info(f"正在连接视频流 · {host}")

    def _stop_video_stream(self):
        if self.video_worker is None:
            return
        # Stop asynchronously so the serial heartbeat keeps running during a read timeout.
        self.video_board_ip = None
        self.video_worker.stop()
        self.btn_video_conn.setEnabled(False)
        self._reset_video_display()
        self._set_pill(self.lbl_video_pill, "断开中", "idle")
        self._sync_hud()

    def _video_finished(self):
        worker = self.sender()
        worker.deleteLater()
        if worker is not self.video_worker:
            return
        self.video_worker = None
        self.video_board_ip = None
        self._reset_video_display()
        for control in (self.input_video_ip, self.spin_video_port, self.spin_ctrl_port, self.btn_video_conn):
            control.setEnabled(True)
        self.btn_video_conn.setText("连接视频")
        self._set_pill(self.lbl_video_pill, "待机画面", "idle")
        self._sync_hud()
        self.log_info("视频流已断开")
        if self._close_after_video:
            self.close()

    def _reset_video_display(self):
        self.latest_video_image = None
        self.video_canvas.clear_image()
        self._video_fps_started = None
        self._video_fps_frames = 0
        self.video_fps_label.setText("— FPS")
        self.btn_video_track.setEnabled(False)
        self.btn_clear_roi.setEnabled(False)
        self.btn_video_zoom_in.setEnabled(False)
        self.btn_video_zoom_out.setEnabled(False)
        self.btn_video_zoom_stop.setEnabled(False)

    def _on_video_frame(self):
        if self.sender() is not self.video_worker or not self.video_board_ip:
            return
        image = self.video_worker.take_latest_frame()
        if image is None or image.isNull():
            return
        first = self.latest_video_image is None
        self.latest_video_image = image
        self.video_canvas.set_image(image)
        now = time.monotonic()
        if first:
            self._last_video_error = None
            self._video_fps_started = now
            self._set_pill(self.lbl_video_pill, "视频已连接", "ok")
            for button in (self.btn_clear_roi, self.btn_video_zoom_in,
                           self.btn_video_zoom_out, self.btn_video_zoom_stop):
                button.setEnabled(True)
            self._sync_hud()
            return
        self._video_fps_frames += 1
        elapsed = now - self._video_fps_started
        if elapsed >= 1.0:
            self.video_fps_label.setText(f"{self._video_fps_frames / elapsed:.1f} FPS")
            self._video_fps_started = now
            self._video_fps_frames = 0

    def _on_video_status(self, status):
        if self.sender() is not self.video_worker or not self.video_board_ip:
            return
        if "失败" in status or "缺少" in status:
            self._reset_video_display()
            self._set_pill(self.lbl_video_pill, "重连中" if "重试" in status else "连接失败", "warn")
            if status != self._last_video_error:
                self.log_warn(status)
                self._last_video_error = status
            self._sync_hud()

    def _on_roi_selected(self, roi):
        image = self.latest_video_image
        if image is None or image.isNull():
            return
        x, y, width, height = roi
        coords = (x / image.width(), y / image.height(),
                  width / image.width(), height / image.height())
        # Board restores the box in detector coordinates, even for a scaled preview.
        message = "ROI_N,%d,%d,%d,%d" % tuple(
            max(0, min(10000, round(v * 10000))) for v in coords
        )
        sent = self._send_video_command(message, f"已发送目标框 {roi}，待画面显示 READY 后点击开始跟踪")
        self.btn_video_track.setEnabled(sent)
        self._sync_hud()

    def _send_video_command(self, command, description):
        if not self.video_board_ip or self.latest_video_image is None:
            return False
        target = (self.video_board_ip, self.spin_ctrl_port.value())
        try:
            payload = command.encode("ascii")
            for _ in range(2):
                self.video_udp_sock.sendto(payload, target)
        except OSError as exc:
            self.log_error(f"视频控制发送失败 · {exc}")
            return False
        self.log_info(description)
        return True

    def _clear_roi(self):
        if self._send_video_command("CLEAR", "已发送清除跟踪目标请求"):
            self.video_canvas.clear_selection()
            self.btn_video_track.setEnabled(False)
            self._sync_hud()

    # ------------------------------------------------------------------
    # Plotting, Screenshot & Full 53-Column Telemetry CSV Export
    # ------------------------------------------------------------------
    def speed_unit_label(self):
        return "RPM" if self.speed_unit == "rpm" else "°/s"

    def _rebuild_curves(self):
        self.plot_widget.clear()
        legend = self.plot_widget.addLegend(offset=(10, 8))
        legend.setBrush(pg.mkBrush(18, 25, 34, 190))
        legend.setPen(pg.mkPen("#293848"))

        if self.plot_channel == "position":
            self.plot_widget.setLabel("left", "角度", units="°", color="#94A3B8")
            self.c1 = self.plot_widget.plot([], [], pen=pg.mkPen("#38BDF8", width=2.2), name="方位实际 AZ")
            self.c2 = self.plot_widget.plot([], [], pen=pg.mkPen("#F59E0B", width=1.5, style=Qt.DashLine), name="方位期望")
            self.c3 = self.plot_widget.plot([], [], pen=pg.mkPen("#34D399", width=2.2), name="俯仰实际 EL")
            self.c4 = self.plot_widget.plot([], [], pen=pg.mkPen("#A78BFA", width=1.5, style=Qt.DashLine), name="俯仰期望")
        elif self.plot_channel == "velocity":
            unit = self.speed_unit_label()
            self.plot_widget.setLabel("left", "角速度", units=unit, color="#94A3B8")
            self.c1 = self.plot_widget.plot([], [], pen=pg.mkPen("#38BDF8", width=2.2), name=f"方位速度 ({unit})")
            self.c2 = self.plot_widget.plot([], [], pen=pg.mkPen("#34D399", width=2.2), name=f"俯仰速度 ({unit})")
            self.c3 = self.c4 = None
        else:
            self.plot_widget.setLabel("left", "电流", units="A", color="#94A3B8")
            self.c1 = self.plot_widget.plot([], [], pen=pg.mkPen("#F59E0B", width=2.2), name="方位 Iq (A)")
            self.c2 = self.plot_widget.plot([], [], pen=pg.mkPen("#38BDF8", width=1.5, style=Qt.DashLine), name="方位 Id (A)")
            self.c3 = self.plot_widget.plot([], [], pen=pg.mkPen("#F87171", width=2.2), name="俯仰 Iq (A)")
            self.c4 = self.plot_widget.plot([], [], pen=pg.mkPen("#A78BFA", width=1.5, style=Qt.DashLine), name="俯仰 Id (A)")

    def _set_plot_channel(self, channel):
        self.plot_channel = channel
        self.combo_speed_unit.setVisible(channel == "velocity")
        self._rebuild_curves()
        self._update_plot()

    def _on_speed_unit_changed(self):
        self.speed_unit = self.combo_speed_unit.currentData()
        if self.plot_channel == "velocity":
            self._rebuild_curves()
            self._update_plot()

    def _auto_fit_plot(self):
        self.plot_widget.enableAutoRange(x=True, y=True)

    def clear_plot_data(self):
        self._init_telemetry_buffers()
        self._telemetry_start_time = None
        self._last_telemetry_time = None
        self._rebuild_curves()

    def _update_plot(self):
        if not self.time_data:
            return
        t = self.time_data
        if self.plot_channel == "position":
            self.c1.setData(t, self.az_actual_data)
            self.c2.setData(t, self.az_target_data)
            self.c3.setData(t, self.el_actual_data)
            self.c4.setData(t, self.el_target_data)
        elif self.plot_channel == "velocity":
            scale = (1.0 / 6.0) if self.speed_unit == "rpm" else 1.0
            self.c1.setData(t, [v * scale for v in self.az_speed_data])
            self.c2.setData(t, [v * scale for v in self.el_speed_data])
        else:
            self.c1.setData(t, self.iq_current_data_sp)
            self.c2.setData(t, self.id_current_data_sp)
            self.c3.setData(t, self.iq_current_data_fy)
            self.c4.setData(t, self.id_current_data_fy)

    def save_plot(self):
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        path, _ = QFileDialog.getSaveFileName(
            self, "保存波形截图", f"turntable_plot_{ts}.png", "PNG 图片 (*.png)"
        )
        if not path:
            return
        try:
            exporter = pg.exporters.ImageExporter(self.plot_widget.plotItem)
            exporter.export(path)
            self.log_success(f"波形截图已保存: {Path(path).name}")
        except Exception as exc:
            self.log_error(f"保存波形截图失败: {exc}")

    def export_data(self):
        """把全部已记录遥测字段（含实验/ESO/LFF 扩展列）导出到 CSV。"""
        try:
            if not self.time_data:
                self.log_message("没有数据可导出")
                return

            timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            filename, _ = QFileDialog.getSaveFileName(
                self, "导出遥测表格", f"转台遥测数据_{timestamp}.csv", "CSV 表格 (*.csv);;所有文件 (*)"
            )
            if not filename:
                return
            if not filename.lower().endswith(".csv"):
                filename += ".csv"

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

            with open(filename, "w", newline="", encoding="utf-8-sig") as file:
                writer = csv.writer(file)
                writer.writerow([
                    "时间(s)",
                    "方位期望位置(°)", "方位实际位置(°)",
                    "俯仰期望位置(°)", "俯仰实际位置(°)",
                    "方位跟踪误差(°)", "俯仰跟踪误差(°)",
                    f"方位实际速度({self.speed_unit_label()})",
                    f"俯仰实际速度({self.speed_unit_label()})",
                    "方位轴Iq(A)", "方位轴Id(A)",
                    "俯仰轴Iq(A)", "俯仰轴Id(A)",
                    "实验模式",
                    "速度PI电流(A)", "固定前馈电流(A)", "学习前馈电流(A)",
                    "ESO原始补偿电流(A)", "ESO实际补偿电流(A)",
                    "合成Q轴指令(A)",
                    "ESO带宽(rad/s)", "ESO补偿增益", "ESO独立限幅(A)",
                    "ESO_z1(rad/s)", "ESO_z1(RPM)", "ESO_z2(rad/s^2)",
                    "ESO速度观测误差(rad/s)", "ESO速度观测误差(RPM)",
                    "ESO剩余扰动转矩(Nm)", "ESO当前限幅标志",
                    "ESO累计限幅比例",
                    "学习请求标志", "学习运行标志", "学习策略",
                    "学习总圈数", "学习有效覆盖圈数", "学习表更新次数",
                    "学习丢弃圈数", "学习最近覆盖率", "学习相关度均值",
                    "学习选中阶次数", "学习表RMS电流(A)",
                    "学习表峰值电流(A)", "学习当前位置槽",
                    "学习冻结标志", "学习全局rho",
                    "学习0阶平均负载电流(A)", "学习位置交流电流(A)",
                    "学习交流表均值电流(A)", "训练随机扰动实际电流(A)",
                    "训练随机扰动配置幅值(A)", "训练随机扰动种子",
                    "训练随机扰动使能标志",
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
            self.log_success(f"遥测数据已导出: {Path(filename).name}")
        except Exception as exc:
            self.log_error(f"导出数据失败: {exc}")

    # ------------------------------------------------------------------
    # Main 20 Hz Control & Offline Simulation Loop
    # ------------------------------------------------------------------
    def _active_payloads(self):
        tags = []
        if self.btn_vis.isChecked():
            tags.append("可见光")
        if self.btn_ir.isChecked():
            tags.append("红外")
        if self.btn_laser.isChecked():
            tags.append("激光测距")
        return tags

    def _sync_hud(self):
        mode_str = "伺服控制" if self.current_mode == "servo" else "视觉目标跟踪"
        if self.vtraj_active:
            status = "虚拟轨迹引导中（20Hz 实时驱动" + ("真实转台" if self.is_connected else "离线仿真") + "）"
        elif self.latest_video_image is not None:
            status = ("目标框已发送 · 在画面中确认跟踪状态" if self.btn_video_track.isEnabled()
                      else "拖拽框选目标，待画面显示 READY 后点击「开始跟踪」")
        elif self.video_worker:
            status = "正在断开视频" if not self.video_board_ip else (
                "视频中断，正在重连" if self._last_video_error else "正在连接视频流")
        else:
            status = "连接视频后可拖拽框选目标"
        self.video_canvas.set_hud_info(mode_str, self._active_payloads(), status_text=status)

    def _refresh_readouts_and_plot(self):
        if not self._az_display_stale:
            self.lbl_az_val.setText(f"{self.current_az_actual:6.2f}°")
        if not self._el_display_stale:
            self.lbl_el_val.setText(f"{self.current_el_actual:6.2f}°")
        az_spd = self.last_az_speed_deg_s or 0.0
        el_spd = self.last_el_speed_deg_s or 0.0
        az_iq = self.last_q_current_a or 0.0
        el_iq = self.last_el_q_current_a or 0.0
        self.lbl_az_meta.setText(f"{az_spd:+5.1f} °/s · Iq {az_iq:+.2f}A")
        self.lbl_el_meta.setText(f"{el_spd:+5.1f} °/s · Iq {el_iq:+.2f}A")
        self.attitude_gauge.set_angles(
            self.current_az_actual, self.current_el_actual,
            self.current_az_target, self.current_el_target,
        )
        self._update_plot()

    def _on_control_tick(self):
        dt = 0.05
        if self.vtraj_active:
            self._step_virtual_trajectory(dt)

        if self.is_connected:
            return

        # Offline simulation physics
        self._sim_t += dt
        if self.az_power_state == 2:
            if self._sim_az_speed_mode:
                self.last_az_speed_deg_s = self.current_az_speed_target * 6.0
                self.current_az_actual = normalize_angle_deg(self.current_az_actual + self.last_az_speed_deg_s * dt)
                self.current_az_target = self.current_az_actual
            else:
                err_az = (self.current_az_target - self.current_az_actual + 180.0) % 360.0 - 180.0
                self.last_az_speed_deg_s = max(-90.0, min(90.0, err_az * 3.8))
                self.current_az_actual = normalize_angle_deg(self.current_az_actual + self.last_az_speed_deg_s * dt)
            self.last_q_current_a = 0.08 + self.last_az_speed_deg_s * 0.008 + 0.004 * math.sin(self._sim_t * 4.0)
        else:
            self.last_az_speed_deg_s *= 0.80
            self.last_q_current_a = 0.0

        if self.el_power_state == 2:
            if self._sim_el_speed_mode:
                self.last_el_speed_deg_s = self.current_el_speed_target * 6.0
                next_el = clamp_fy_target_angle(self.current_el_actual + self.last_el_speed_deg_s * dt)
                if next_el == self.current_el_actual and self.last_el_speed_deg_s != 0.0:
                    self.last_el_speed_deg_s = 0.0
                self.current_el_actual = next_el
                self.current_el_target = self.current_el_actual
            else:
                err_el = fy_limited_angle_error(self.current_el_target, self.current_el_actual)
                self.last_el_speed_deg_s = max(-60.0, min(60.0, err_el * 3.8))
                self.current_el_actual = clamp_fy_target_angle(self.current_el_actual + self.last_el_speed_deg_s * dt)
            self.last_el_q_current_a = 0.05 + self.last_el_speed_deg_s * 0.007 + 0.003 * math.cos(self._sim_t * 3.0)
        else:
            self.last_el_speed_deg_s *= 0.80
            self.last_el_q_current_a = 0.0

        self.append_servo_telemetry(
            self.current_az_actual, self.current_el_actual,
            self.last_q_current_a, self.last_d_current_a,
            self.last_el_q_current_a, self.last_el_d_current_a,
        )
        if self.time_data:
            self.az_speed_data[-1] = self.last_az_speed_deg_s
            self.el_speed_data[-1] = self.last_el_speed_deg_s
        self._refresh_readouts_and_plot()

    def closeEvent(self, event):
        if self.vtraj_active:
            self.set_virtual_trajectory_active(False)
        self._stop_video_stream()
        if self.is_connected:
            if self.experiment_sweep_is_running():
                self.stop_experiment_sweep()
            if self.learning_is_running():
                self.pause_learning_feedforward()
            self.stop_active_electrical_calibration()
            self.disconnect_serial()
        try:
            self.video_udp_sock.close()
        except OSError:
            pass
        if self.video_worker is not None:
            self._close_after_video = True
            self.setEnabled(False)
            event.ignore()
            return
        super().closeEvent(event)


def main():
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    QApplication.setAttribute(Qt.AA_UseHighDpiPixmaps, True)
    app = QApplication(sys.argv)
    win = MainWindow()
    win.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
