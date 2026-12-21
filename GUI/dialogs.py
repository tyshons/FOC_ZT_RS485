"""Redesigned V3 secondary dialogs wired to real Phase 2 serial protocols."""

import numpy as np
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import (
    QDialog, QVBoxLayout, QHBoxLayout, QGridLayout, QFrame, QLabel,
    QPushButton, QDoubleSpinBox, QSpinBox, QComboBox, QCheckBox,
    QTabWidget, QWidget, QTableWidget, QTableWidgetItem, QHeaderView,
    QAbstractItemView, QButtonGroup
)

from theme import APP_STYLESHEET
from protocol import (
    get_fy_soft_limits,
    EXPERIMENT_MODE_NAMES,
    EXPERIMENT_SWEEP_STATE_NAMES,
    ELECTRICAL_CALIBRATION_ACTION_START,
    ELECTRICAL_CALIBRATION_ACTION_CAPTURE,
    ELECTRICAL_CALIBRATION_ACTION_STOP,
    ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET,
    ELECTRICAL_CALIBRATION_ACTION_NAMES,
    CONFIG_ACTION_NAMES,
)


def _make_card(parent=None):
    card = QFrame(parent)
    card.setProperty("card", True)
    return card


def _make_subcard(parent=None):
    card = QFrame(parent)
    card.setProperty("subcard", True)
    return card


def _section_label(text, parent=None):
    lbl = QLabel(text, parent)
    lbl.setProperty("sectionTitle", True)
    return lbl


class PidTuningDialog(QDialog):
    """Clean tabbed PID tuning dialog for Servo & Tracking modes (real protocol)."""

    LOOP_SPECS = (
        (0x02, "outer"),
        (0x01, "speed"),
        (0x00, "iq"),
        (0x03, "id"),
    )

    def __init__(self, main_window):
        super().__init__(main_window)
        self.main_window = main_window
        self.setWindowTitle("PID 参数整定")
        self.setMinimumSize(720, 440)
        self.setWindowFlag(Qt.WindowContextHelpButtonHint, False)
        self.setStyleSheet(APP_STYLESHEET)

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 16, 16, 16)
        root.setSpacing(12)

        # Header row with axis selector
        header = QHBoxLayout()
        title = _section_label("双轴三闭环 PID 整定（含 Q/D 双电流环）", self)
        header.addWidget(title)
        header.addStretch(1)

        header.addWidget(QLabel("目标轴：", self))
        self.axis_group = QButtonGroup(self)
        self.btn_az = QPushButton("方位轴 (SP)", self)
        self.btn_el = QPushButton("俯仰轴 (FY)", self)
        for idx, btn in enumerate((self.btn_az, self.btn_el)):
            btn.setCheckable(True)
            btn.setProperty("toggle", True)
            self.axis_group.addButton(btn, idx)
            header.addWidget(btn)
        self.btn_az.setChecked(True)
        root.addLayout(header)

        # Tabs: Servo (0x02) vs Tracking (0x03)
        self.tabs = QTabWidget(self)
        self.servo_inputs = {}
        self.tracking_inputs = {}
        self.tabs.addTab(
            self._build_pid_grid("位置环", self.servo_inputs, (0.25, 0.0, 0.0)),
            "伺服模式 PID"
        )
        self.tabs.addTab(
            self._build_pid_grid("图像环", self.tracking_inputs, (0.10, 0.0, 0.0)),
            "目标跟踪 PID"
        )
        root.addWidget(self.tabs, 1)

        hint = QLabel(
            "固件安全范围：Kp ∈ [0, 100]，Ki ∈ [0, 1000]，Kd ∈ [0, 1]。切换轴或模式自动同步缓存，点击“从下位机读取”可拉取最新实机参数。",
            self,
        )
        hint.setWordWrap(True)
        hint.setProperty("caption", True)
        root.addWidget(hint)

        # Bottom action bar
        footer = QHBoxLayout()
        self.btn_read = QPushButton("从下位机读取", self)
        self.btn_read.setProperty("variant", "ghost")
        self.btn_apply = QPushButton("下发当前页 PID 参数", self)
        self.btn_apply.setProperty("variant", "primary")
        self.btn_close = QPushButton("关闭", self)
        footer.addWidget(self.btn_read)
        footer.addStretch(1)
        footer.addWidget(self.btn_apply)
        footer.addWidget(self.btn_close)
        root.addLayout(footer)

        self.btn_az.clicked.connect(self.refresh_from_cache)
        self.btn_el.clicked.connect(self.refresh_from_cache)
        self.tabs.currentChanged.connect(lambda _: self.refresh_from_cache())
        self.btn_read.clicked.connect(self._on_read)
        self.btn_apply.clicked.connect(self._on_apply)
        self.btn_close.clicked.connect(self.close)

        self.refresh_from_cache()
        self.set_connected(self.main_window.is_connected)

    def _build_pid_grid(self, outer_name, store, outer_default):
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 14, 14, 14)

        grid = QGridLayout()
        grid.setHorizontalSpacing(14)
        grid.setVerticalSpacing(10)

        loops = (
            (0x02, outer_name, outer_default),
            (0x01, "速度环", (1.00, 0.70, 0.0)),
            (0x00, "Q轴电流环", (1.00, 35.0, 0.0)),
            (0x03, "D轴电流环", (1.00, 35.0, 0.0)),
        )
        for col, (_, name, _) in enumerate(loops, start=1):
            hdr = QLabel(name, page)
            hdr.setAlignment(Qt.AlignCenter)
            hdr.setProperty("sectionTitle", True)
            grid.addWidget(hdr, 0, col)

        bounds = ((0.0, 100.0, 0.05), (0.0, 1000.0, 0.1), (0.0, 1.0, 0.005))
        for row, param_name in enumerate(("比例 Kp", "积分 Ki", "微分 Kd"), start=1):
            lbl = QLabel(param_name, page)
            lbl.setProperty("muted", True)
            grid.addWidget(lbl, row, 0)
            lo, hi, step = bounds[row - 1]
            for col, (loop_code, _, defaults) in enumerate(loops, start=1):
                spin = QDoubleSpinBox(page)
                spin.setDecimals(4)
                spin.setRange(lo, hi)
                spin.setSingleStep(step)
                spin.setValue(defaults[row - 1])
                grid.addWidget(spin, row, col)
                store[(loop_code, row - 1)] = spin

        layout.addLayout(grid)
        layout.addStretch(1)
        return page

    def current_axis_code(self):
        return 0x00 if self.btn_az.isChecked() else 0x01

    def current_mode_code(self):
        return 0x02 if self.tabs.currentIndex() == 0 else 0x03

    def _current_axis_name(self):
        return "方位轴(SP)" if self.current_axis_code() == 0x00 else "俯仰轴(FY)"

    def set_connected(self, connected):
        self.btn_read.setEnabled(bool(connected))
        self.btn_apply.setEnabled(bool(connected))

    def refresh_from_cache(self):
        axis_code = self.current_axis_code()
        for mode_code, store in ((0x02, self.servo_inputs), (0x03, self.tracking_inputs)):
            for loop_code, _ in self.LOOP_SPECS:
                params = self.main_window.get_pid_cache(mode_code, axis_code, loop_code)
                if params is None:
                    continue
                for idx in range(3):
                    spin = store.get((loop_code, idx))
                    if spin is not None:
                        spin.blockSignals(True)
                        spin.setValue(float(params[idx]))
                        spin.blockSignals(False)

    def apply_pid_report(self, mode_code, axis_code, loop_code, params):
        if axis_code != self.current_axis_code():
            return
        store = self.servo_inputs if mode_code == 0x02 else self.tracking_inputs
        for idx in range(3):
            spin = store.get((loop_code, idx))
            if spin is not None:
                spin.blockSignals(True)
                spin.setValue(float(params[idx]))
                spin.blockSignals(False)

    def _on_read(self):
        mode_code = self.current_mode_code()
        axis_code = self.current_axis_code()
        mode_name = "伺服模式" if mode_code == 0x02 else "跟踪模式"
        if self.main_window.request_pid_params(mode_code, axis_code, 0xFF):
            self.main_window.log_info(f"[PID] 已请求读取 {self._current_axis_name()} {mode_name} PID 参数")

    def _on_apply(self):
        mode_code = self.current_mode_code()
        feature_code = 0x00 if mode_code == 0x02 else 0x03
        axis_code = self.current_axis_code()
        store = self.servo_inputs if mode_code == 0x02 else self.tracking_inputs
        mode_name = "伺服模式" if mode_code == 0x02 else "跟踪模式"

        loop_names = {
            0x02: "位置环" if mode_code == 0x02 else "图像环",
            0x01: "速度环",
            0x00: "Q轴电流环",
            0x03: "D轴电流环",
        }
        sent_count = 0
        for loop_code, _ in self.LOOP_SPECS:
            params = tuple(store[(loop_code, i)].value() for i in range(3))
            if self.main_window.send_pid_packet(mode_code, feature_code, axis_code, loop_code, params):
                sent_count += 1
            else:
                self.main_window.log_warn(
                    f"[PID] 下发 {self._current_axis_name()} {mode_name} {loop_names[loop_code]} 失败"
                )
        if sent_count == len(self.LOOP_SPECS):
            self.main_window.log_success(
                f"[PID] 已下发 {self._current_axis_name()} {mode_name} 全部 4 环 PID 参数"
            )

    def showEvent(self, event):
        super().showEvent(event)
        self.set_connected(self.main_window.is_connected)
        self.refresh_from_cache()
        if self.main_window.is_connected:
            self.main_window.request_pid_params(self.current_mode_code(), self.current_axis_code(), 0xFF)


class ExperimentControlDialog(QDialog):
    """Tabbed Position-Domain Experiment, ESO, LFF & Sweep Results dialog (real protocol)."""

    def __init__(self, main_window):
        super().__init__(main_window)
        self.main_window = main_window
        self._eso_controls_initialized = False
        self.setWindowTitle("位置域实验与扫频分析")
        self.setMinimumSize(900, 600)
        self.setWindowFlag(Qt.WindowContextHelpButtonHint, False)
        self.setStyleSheet(APP_STYLESHEET)

        self.status_labels = {}
        self.current_labels = {}
        self.eso_status_labels = {}
        self.learning_status_labels = {}

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 16, 16, 16)
        root.setSpacing(10)

        # Persistent live status bar
        status_card = _make_card(self)
        status_outer = QVBoxLayout(status_card)
        status_outer.setContentsMargins(14, 10, 14, 10)
        status_outer.setSpacing(6)

        row_top = QHBoxLayout()
        row_top.setSpacing(10)
        self.status_labels["connection"] = QLabel("未连接", status_card)
        self.status_labels["connection"].setProperty("pill", "idle")
        self.status_labels["active_mode"] = QLabel("0 - 基线", status_card)
        self.status_labels["active_mode"].setProperty("pill", "ok")
        self.status_labels["power"] = QLabel("停机", status_card)
        self.status_labels["power"].setProperty("monoValue", True)
        self.status_labels["speed"] = QLabel("-- RPM", status_card)
        self.status_labels["speed"].setProperty("monoValue", True)
        self.status_labels["iq"] = QLabel("-- A", status_card)
        self.status_labels["iq"].setProperty("monoValue", True)
        self.status_labels["id"] = QLabel("-- A", status_card)
        self.status_labels["id"].setProperty("monoValue", True)

        row_top.addWidget(self.status_labels["connection"])
        row_top.addWidget(QLabel("当前模式:", status_card))
        row_top.addWidget(self.status_labels["active_mode"])
        row_top.addSpacing(8)
        row_top.addWidget(QLabel("功率:", status_card))
        row_top.addWidget(self.status_labels["power"])
        row_top.addSpacing(8)
        row_top.addWidget(QLabel("速度:", status_card))
        row_top.addWidget(self.status_labels["speed"])
        row_top.addStretch(1)
        row_top.addWidget(QLabel("Iq:", status_card))
        row_top.addWidget(self.status_labels["iq"])
        row_top.addWidget(QLabel("Id:", status_card))
        row_top.addWidget(self.status_labels["id"])
        status_outer.addLayout(row_top)

        row_bot = QHBoxLayout()
        row_bot.setSpacing(10)
        for key, label_txt in (
            ("iq_feedback_a", "PI"),
            ("iq_fixed_ff_a", "固定FF"),
            ("iq_learning_ff_a", "学习FF"),
            ("iq_eso_a", "ESO"),
        ):
            k_lbl = QLabel(f"{label_txt}:", status_card)
            k_lbl.setProperty("muted", True)
            v_lbl = QLabel("-- A", status_card)
            v_lbl.setProperty("monoValue", True)
            row_bot.addWidget(k_lbl)
            row_bot.addWidget(v_lbl)
            self.current_labels[key] = v_lbl
        row_bot.addStretch(1)
        self.status_labels["speed_quality"] = QLabel("等待速度遥测", status_card)
        self.status_labels["speed_quality"].setProperty("caption", True)
        row_bot.addWidget(self.status_labels["speed_quality"])
        status_outer.addLayout(row_bot)

        root.addWidget(status_card)

        # Tabbed workspace
        self.tabs = QTabWidget(self)
        self.tabs.addTab(self._build_sweep_tab(), "实验模式与扫频")
        self.tabs.addTab(self._build_eso_tab(), "ESO 观测器")
        self.tabs.addTab(self._build_lff_tab(), "学习前馈 (LFF)")
        self.tabs.addTab(self._build_results_tab(), "扫频结果表")
        root.addWidget(self.tabs, 1)

        self.set_connected(self.main_window.is_connected)

    def _build_sweep_tab(self):
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(12)

        grid = QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(10)

        self.mode_combo = QComboBox(page)
        for code, name in EXPERIMENT_MODE_NAMES.items():
            self.mode_combo.addItem(f"{code} - {name}", code)

        self.learning_mode_combo = QComboBox(page)
        self.learning_mode_combo.addItem("0 - 普通学习", 0)
        self.learning_mode_combo.addItem("1 - 选择性学习", 1)
        self.learning_mode_combo.addItem("2 - 全局学习", 2)
        self.learning_mode_combo.setCurrentIndex(1)

        self.start_order_spin = QSpinBox(page)
        self.start_order_spin.setRange(1, 40)
        self.start_order_spin.setValue(1)
        self.end_order_spin = QSpinBox(page)
        self.end_order_spin.setRange(1, 40)
        self.end_order_spin.setValue(12)
        self.start_order_spin.valueChanged.connect(self._keep_order_range_valid)

        self.injection_spin = QDoubleSpinBox(page)
        self.injection_spin.setRange(0.0, 0.10)
        self.injection_spin.setDecimals(3)
        self.injection_spin.setSingleStep(0.005)
        self.injection_spin.setValue(0.030)
        self.injection_spin.setSuffix(" A")

        self.noise_enable_check = QCheckBox("启用训练随机扰动", page)
        self.noise_amplitude_spin = QDoubleSpinBox(page)
        self.noise_amplitude_spin.setRange(0.0, 0.20)
        self.noise_amplitude_spin.setDecimals(3)
        self.noise_amplitude_spin.setSingleStep(0.005)
        self.noise_amplitude_spin.setValue(0.050)
        self.noise_amplitude_spin.setSuffix(" A")

        self.noise_seed_spin = QSpinBox(page)
        self.noise_seed_spin.setRange(1, 2147483647)
        self.noise_seed_spin.setValue(0x13579BDF)

        grid.addWidget(QLabel("实验模式："), 0, 0)
        grid.addWidget(self.mode_combo, 0, 1)
        grid.addWidget(QLabel("学习策略："), 0, 2)
        grid.addWidget(self.learning_mode_combo, 0, 3)

        grid.addWidget(QLabel("起始阶次："), 1, 0)
        grid.addWidget(self.start_order_spin, 1, 1)
        grid.addWidget(QLabel("结束阶次："), 1, 2)
        grid.addWidget(self.end_order_spin, 1, 3)

        grid.addWidget(QLabel("扫频注入幅值："), 2, 0)
        grid.addWidget(self.injection_spin, 2, 1)
        grid.addWidget(self.noise_enable_check, 2, 2)
        grid.addWidget(self.noise_amplitude_spin, 2, 3)

        grid.addWidget(QLabel("随机扰动种子："), 3, 0)
        grid.addWidget(self.noise_seed_spin, 3, 1)
        layout.addLayout(grid)

        btns = QHBoxLayout()
        self.apply_button = QPushButton("应用配置", page)
        self.apply_button.setProperty("variant", "primary")
        self.start_button = QPushButton("启动扫频", page)
        self.start_button.setProperty("variant", "success")
        self.stop_button = QPushButton("停止扫频", page)
        self.stop_button.setProperty("variant", "danger")
        self.baseline_button = QPushButton("返回基线", page)
        self.reset_button = QPushButton("清空下位机扫频结果", page)
        self.reset_button.setProperty("variant", "ghost")
        self.query_button = QPushButton("查询状态", page)
        self.query_button.setProperty("variant", "ghost")
        for b in (
            self.apply_button, self.start_button, self.stop_button,
            self.baseline_button, self.reset_button, self.query_button
        ):
            btns.addWidget(b)
        layout.addLayout(btns)

        # Detailed experiment status card
        st_card = _make_subcard(page)
        st_grid = QGridLayout(st_card)
        st_grid.setContentsMargins(12, 10, 12, 10)
        st_grid.setHorizontalSpacing(14)
        st_grid.setVerticalSpacing(6)
        items = (
            ("runtime", "固件实验开关"),
            ("requested_mode", "请求模式"),
            ("sweep_state", "扫频状态"),
            ("active_order", "当前扫频阶次"),
            ("completed", "完成进度"),
        )
        for i, (key, label) in enumerate(items):
            r = i // 2
            c = (i % 2) * 2
            kl = QLabel(label + "：", st_card)
            kl.setProperty("muted", True)
            vl = QLabel("--", st_card)
            vl.setProperty("monoValue", True)
            st_grid.addWidget(kl, r, c)
            st_grid.addWidget(vl, r, c + 1)
            self.status_labels[key] = vl
        layout.addWidget(st_card)

        hint = QLabel(
            "操作提示：启动扫频前请确保方位轴已使能并稳定在 5 RPM（均值 4.75~5.25 RPM）；模式 1/3/4/5 通过“应用配置”会先同步 ESO 参数。",
            page,
        )
        hint.setWordWrap(True)
        hint.setProperty("caption", True)
        layout.addWidget(hint)
        layout.addStretch(1)

        self.apply_button.clicked.connect(self.main_window.apply_experiment_config)
        self.start_button.clicked.connect(self.main_window.start_experiment_sweep)
        self.stop_button.clicked.connect(self.main_window.stop_experiment_sweep)
        self.baseline_button.clicked.connect(self.main_window.return_experiment_baseline)
        self.reset_button.clicked.connect(self.main_window.reset_experiment_sweep)
        self.query_button.clicked.connect(lambda: self.main_window.request_experiment_status(manual=True))
        return page

    def _build_eso_tab(self):
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(12)

        grid = QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(8)
        self.eso_bandwidth_spin = QDoubleSpinBox(page)
        self.eso_bandwidth_spin.setRange(5.0, 60.0)
        self.eso_bandwidth_spin.setDecimals(1)
        self.eso_bandwidth_spin.setValue(30.0)
        self.eso_bandwidth_spin.setSuffix(" rad/s")

        self.eso_gain_spin = QDoubleSpinBox(page)
        self.eso_gain_spin.setRange(0.0, 1.0)
        self.eso_gain_spin.setDecimals(2)
        self.eso_gain_spin.setSingleStep(0.05)
        self.eso_gain_spin.setValue(0.20)

        self.eso_limit_spin = QDoubleSpinBox(page)
        self.eso_limit_spin.setRange(0.0, 2.0)
        self.eso_limit_spin.setDecimals(2)
        self.eso_limit_spin.setSingleStep(0.05)
        self.eso_limit_spin.setValue(0.30)
        self.eso_limit_spin.setSuffix(" A")

        grid.addWidget(QLabel("观测器带宽："), 0, 0)
        grid.addWidget(self.eso_bandwidth_spin, 0, 1)
        grid.addWidget(QLabel("补偿增益："), 0, 2)
        grid.addWidget(self.eso_gain_spin, 0, 3)
        grid.addWidget(QLabel("独立限幅："), 0, 4)
        grid.addWidget(self.eso_limit_spin, 0, 5)
        layout.addLayout(grid)

        row = QHBoxLayout()
        self.eso_apply_button = QPushButton("应用 ESO 参数", page)
        self.eso_apply_button.setProperty("variant", "primary")
        self.eso_reset_button = QPushButton("复位观测器状态", page)
        self.eso_query_button = QPushButton("立即查询", page)
        self.eso_query_button.setProperty("variant", "ghost")
        row.addWidget(self.eso_apply_button)
        row.addWidget(self.eso_reset_button)
        row.addWidget(self.eso_query_button)
        row.addStretch(1)
        layout.addLayout(row)

        st_card = _make_subcard(page)
        st_grid = QGridLayout(st_card)
        st_grid.setContentsMargins(12, 10, 12, 10)
        st_grid.setHorizontalSpacing(14)
        st_grid.setVerticalSpacing(8)
        items = (
            ("state", "ESO 状态"),
            ("config", "下位机实际配置"),
            ("iq_eso_raw_a", "原始补偿电流"),
            ("iq_eso_a", "限幅后补偿电流"),
            ("iq_composite_a", "合成 Q 轴指令"),
            ("z1_rpm", "观测速度 z1"),
            ("speed_error_rpm", "速度观测误差"),
            ("residual_torque_nm", "剩余扰动转矩"),
            ("saturation", "累计限幅比例"),
        )
        for i, (key, label) in enumerate(items):
            r = i // 2
            c = (i % 2) * 2
            kl = QLabel(label + "：", st_card)
            kl.setProperty("muted", True)
            vl = QLabel("--", st_card)
            vl.setProperty("monoValue", True)
            st_grid.addWidget(kl, r, c)
            st_grid.addWidget(vl, r, c + 1)
            self.eso_status_labels[key] = vl
        layout.addWidget(st_card)
        layout.addStretch(1)

        self.eso_apply_button.clicked.connect(self.main_window.apply_eso_config)
        self.eso_reset_button.clicked.connect(self.main_window.reset_eso_state)
        self.eso_query_button.clicked.connect(lambda: self.main_window.request_eso_status(manual=True))
        return page

    def _build_lff_tab(self):
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(10)

        row1 = QHBoxLayout()
        self.learning_start_button = QPushButton("开始 / 继续学习", page)
        self.learning_start_button.setProperty("variant", "success")
        self.learning_pause_button = QPushButton("暂停并冻结学习表", page)
        self.learning_clear_button = QPushButton("清空学习表", page)
        self.learning_clear_button.setProperty("variant", "danger")
        row1.addWidget(self.learning_start_button)
        row1.addWidget(self.learning_pause_button)
        row1.addWidget(self.learning_clear_button)
        row1.addStretch(1)
        layout.addLayout(row1)

        row2 = QHBoxLayout()
        self.learning_query_button = QPushButton("查询学习状态", page)
        self.learning_order_query_button = QPushButton("查询逐阶诊断", page)
        self.learning_order_export_button = QPushButton("导出逐阶 CSV", page)
        self.learning_table_query_button = QPushButton("读取 720 槽学习表", page)
        self.learning_table_export_button = QPushButton("导出学习表 CSV", page)
        for b in (
            self.learning_query_button, self.learning_order_query_button,
            self.learning_order_export_button, self.learning_table_query_button,
            self.learning_table_export_button
        ):
            b.setProperty("variant", "ghost")
            row2.addWidget(b)
        row2.addStretch(1)
        layout.addLayout(row2)

        st_card = _make_subcard(page)
        st_grid = QGridLayout(st_card)
        st_grid.setContentsMargins(12, 10, 12, 10)
        st_grid.setHorizontalSpacing(14)
        st_grid.setVerticalSpacing(6)
        items = (
            ("state", "学习状态"),
            ("mode", "学习策略"),
            ("revolutions", "总圈 / 有效圈"),
            ("updates", "表更新次数"),
            ("dropped", "丢弃圈数"),
            ("coverage", "最近覆盖率"),
            ("selection", "阶次筛选"),
            ("table", "学习表统计"),
            ("current_bin", "当前位置槽"),
            ("dc", "0 阶平均负载电流"),
            ("ac", "交流学习前馈"),
            ("frozen", "冻结状态"),
            ("noise", "训练随机扰动"),
        )
        for i, (key, label) in enumerate(items):
            r = i // 2
            c = (i % 2) * 2
            kl = QLabel(label + "：", st_card)
            kl.setProperty("muted", True)
            vl = QLabel("--", st_card)
            vl.setProperty("monoValue", True)
            if key == "noise":
                st_grid.addWidget(kl, r, 0)
                st_grid.addWidget(vl, r, 1, 1, 3)
            else:
                st_grid.addWidget(kl, r, c)
                st_grid.addWidget(vl, r, c + 1)
            self.learning_status_labels[key] = vl
        layout.addWidget(st_card)
        layout.addStretch(1)

        self.learning_start_button.clicked.connect(self.main_window.start_learning_feedforward)
        self.learning_pause_button.clicked.connect(self.main_window.pause_learning_feedforward)
        self.learning_clear_button.clicked.connect(self.main_window.clear_learning_table)
        self.learning_query_button.clicked.connect(lambda: self.main_window.request_lff_status(manual=True))
        self.learning_order_query_button.clicked.connect(lambda: self.main_window.query_lff_order_diagnostics(manual=True))
        self.learning_order_export_button.clicked.connect(self.main_window.export_lff_order_diagnostics)
        self.learning_table_query_button.clicked.connect(lambda: self.main_window.query_lff_table(manual=True))
        self.learning_table_export_button.clicked.connect(self.main_window.export_lff_table)
        return page

    def _build_results_tab(self):
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(14, 14, 14, 14)
        layout.setSpacing(10)

        top = QHBoxLayout()
        self.result_query_button = QPushButton("查询全部结果", page)
        self.result_query_button.setProperty("variant", "primary")
        self.result_export_button = QPushButton("导出结果 CSV", page)
        self.result_clear_button = QPushButton("清空显示", page)
        self.result_clear_button.setProperty("variant", "ghost")
        top.addWidget(self.result_query_button)
        top.addWidget(self.result_export_button)
        top.addWidget(self.result_clear_button)
        top.addStretch(1)
        layout.addLayout(top)

        self.result_table = QTableWidget(0, 10, page)
        self.result_table.setHorizontalHeaderLabels([
            "阶次", "状态", "基线Cos", "基线Sin", "响应Cos",
            "响应Sin", "响应幅值", "建议Cos(A)", "建议Sin(A)", "建议幅值(A)"
        ])
        self.result_table.setAlternatingRowColors(True)
        self.result_table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.result_table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.result_table.verticalHeader().setVisible(False)
        self.result_table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        layout.addWidget(self.result_table, 1)

        self.result_query_button.clicked.connect(self.main_window.query_experiment_results)
        self.result_export_button.clicked.connect(self.main_window.export_experiment_results)
        self.result_clear_button.clicked.connect(self.main_window.clear_local_experiment_results)
        return page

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
        conn_lbl = self.status_labels["connection"]
        conn_lbl.setText("已连接" if connected else "未连接")
        conn_lbl.setProperty("pill", "ok" if connected else "idle")
        conn_lbl.style().unpolish(conn_lbl)
        conn_lbl.style().polish(conn_lbl)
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
        self.result_table.setRowCount(0)

    def update_sweep_result(self, result):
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

    def update_live_telemetry(self, speed_rpm, iq_a, id_a, power_state, speed_statistics=None):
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
        self.eso_status_labels["iq_eso_raw_a"].setText(f"{status['iq_eso_raw_a']:.4f} A")
        self.eso_status_labels["iq_eso_a"].setText(f"{status['iq_eso_a']:.4f} A")
        self.eso_status_labels["iq_composite_a"].setText(f"{status['iq_composite_a']:.4f} A")
        rad_s_to_rpm = 60.0 / (2.0 * np.pi)
        self.eso_status_labels["z1_rpm"].setText(f"{status['z1_rad_s'] * rad_s_to_rpm:.4f} RPM")
        self.eso_status_labels["speed_error_rpm"].setText(
            f"{status['speed_error_rad_s'] * rad_s_to_rpm:.4f} RPM"
        )
        self.eso_status_labels["residual_torque_nm"].setText(f"{status['residual_torque_nm']:.6f} N·m")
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
            f"{status['learning_mode']} - {mode_names.get(status['learning_mode'], '未知')}"
        )
        self.learning_status_labels["revolutions"].setText(
            f"{status['revolution_count']} / {status['covered_revolution_count']}"
        )
        self.learning_status_labels["updates"].setText(str(status["update_count"]))
        dropped_label = self.learning_status_labels["dropped"]
        dropped_label.setText(str(status["dropped_revolution_count"]))
        dropped_label.setStyleSheet(
            "color:#ff6b6b;font-weight:bold;" if status["dropped_revolution_count"] else ""
        )
        coverage_label = self.learning_status_labels["coverage"]
        coverage_label.setText(f"{100.0 * status['last_coverage']:.2f}%")
        coverage_label.setStyleSheet(
            "color:#ff6b6b;font-weight:bold;"
            if (status["revolution_count"] and status["last_coverage"] < 0.95) else ""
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
        self.learning_status_labels["current_bin"].setText(f"{status['current_bin']}/719")
        self.learning_status_labels["dc"].setText(f"{status['iq_learning_dc_a']:.4f} A")
        self.learning_status_labels["ac"].setText(f"{status['iq_learning_ac_a']:.4f} A")
        noise_state = "开启" if status["training_noise_enabled"] else "关闭"
        self.learning_status_labels["noise"].setText(
            f"{noise_state}，配置±{status['training_noise_amplitude_a']:.3f} A，"
            f"实际{status['iq_training_noise_a']:.4f} A，"
            f"种子{status['training_noise_seed']}"
        )
        self.learning_status_labels["frozen"].setText(
            "已冻结，可做无扰动验证" if status["learning_frozen"] else "未冻结"
        )

    def showEvent(self, event):
        super().showEvent(event)
        self.set_connected(self.main_window.is_connected)
        self.main_window.request_experiment_status(manual=False)
        self.main_window.request_eso_status(manual=False)
        self.main_window.request_lff_status(manual=False)


class ElectricalCalibrationDialog(QDialog):
    """Guided 3-step Dual-Axis Electrical Angle & Phase Current Calibration dialog (real protocol)."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.main_window = parent
        self.status = {}
        self.adc_phase_status = {}
        self.control_enabled = False
        self.setWindowTitle("双轴电角度与电流零点标定")
        self.setMinimumSize(660, 520)
        self.setWindowFlag(Qt.WindowContextHelpButtonHint, False)
        self.setStyleSheet(APP_STYLESHEET)

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 16, 16, 16)
        root.setSpacing(12)

        warning = QLabel(
            "使用方法：选择轴和 Ud 后点击开始。下位机固定输出电角度为 0°，直接给 Ud、Uq=0，不运行电流 PI；转子稳定后点击“采集偏置并停机”，该机械角即为运行偏置。",
            self,
        )
        warning.setWordWrap(True)
        warning.setStyleSheet(
            "color:#FCD34D;background:rgba(245,158,11,0.12);"
            "border:1px solid rgba(245,158,11,0.40);padding:8px 10px;border-radius:8px;"
        )
        root.addWidget(warning)

        # Step 1: Config & Action
        c1 = _make_card(self)
        g1 = QGridLayout(c1)
        g1.setContentsMargins(14, 12, 14, 12)
        g1.setSpacing(10)
        g1.addWidget(_section_label("1. 固定 Ud 标定控制", c1), 0, 0, 1, 4)

        self.axis_combo = QComboBox(c1)
        self.axis_combo.addItem("方位轴 SP", 0x00)
        self.axis_combo.addItem("俯仰轴 FY", 0x01)
        self.ud_spin = QDoubleSpinBox(c1)
        self.ud_spin.setRange(0.01, 10.0)
        self.ud_spin.setDecimals(3)
        self.ud_spin.setSingleStep(0.05)
        self.ud_spin.setValue(0.100)
        self.ud_spin.setSuffix(" V")

        g1.addWidget(QLabel("标定轴："), 1, 0)
        g1.addWidget(self.axis_combo, 1, 1)
        g1.addWidget(QLabel("Ud 给定："), 1, 2)
        g1.addWidget(self.ud_spin, 1, 3)

        row_btn = QHBoxLayout()
        self.start_button = QPushButton("开始固定 Ud (电角度 0°)", c1)
        self.start_button.setProperty("variant", "primary")
        self.capture_button = QPushButton("采集偏置并停机", c1)
        self.capture_button.setProperty("variant", "success")
        self.stop_button = QPushButton("停止", c1)
        self.stop_button.setProperty("variant", "danger")
        row_btn.addWidget(self.start_button)
        row_btn.addWidget(self.capture_button)
        row_btn.addWidget(self.stop_button)
        g1.addLayout(row_btn, 2, 0, 1, 4)

        self.current_offset_button = QPushButton("重新校准所选轴 ADC 电流零点（自动停机）", c1)
        self.current_offset_button.setProperty("variant", "ghost")
        g1.addWidget(self.current_offset_button, 3, 0, 1, 4)
        root.addWidget(c1)

        # Step 2: Live Status
        c2 = _make_card(self)
        g2 = QGridLayout(c2)
        g2.setContentsMargins(14, 12, 14, 12)
        g2.setHorizontalSpacing(14)
        g2.setVerticalSpacing(8)
        g2.addWidget(_section_label("2. 实时状态监测", c2), 0, 0, 1, 4)

        self.state_labels = {}
        rows = (
            ("axis_state", "所选轴状态"),
            ("current_angle", "当前机械角"),
            ("ud_target", "Ud 给定"),
            ("id_measured", "Id 实测"),
            ("iq_measured", "Iq 实测"),
            ("offset_sp", "SP 运行偏置"),
            ("offset_fy", "FY 运行偏置"),
            ("last_result", "最后操作"),
            ("adc_phase_current", "三相电流 U/V/W"),
        )
        for i, (key, label) in enumerate(rows):
            r = 1 + i // 2
            c = (i % 2) * 2
            lk = QLabel(label + "：", c2)
            lk.setProperty("muted", True)
            lv = QLabel("--", c2)
            lv.setProperty("monoValue", True)
            lv.setTextInteractionFlags(Qt.TextSelectableByMouse)
            if key == "adc_phase_current":
                g2.addWidget(lk, r, 0)
                g2.addWidget(lv, r, 1, 1, 3)
            else:
                g2.addWidget(lk, r, c)
                g2.addWidget(lv, r, c + 1)
            self.state_labels[key] = lv
        root.addWidget(c2)

        # Step 3: Manual offset
        c3 = _make_card(self)
        h3 = QHBoxLayout(c3)
        h3.setContentsMargins(14, 10, 14, 10)
        h3.addWidget(QLabel("手动应用已知偏置：", c3))
        self.offset_spin = QDoubleSpinBox(c3)
        self.offset_spin.setRange(0.0, 359.9999)
        self.offset_spin.setDecimals(4)
        self.offset_spin.setSingleStep(0.1)
        self.offset_spin.setSuffix(" °")
        self.apply_offset_button = QPushButton("应用到所选轴", c3)
        self.apply_offset_button.setProperty("variant", "primary")
        h3.addWidget(self.offset_spin, 1)
        h3.addWidget(self.apply_offset_button)
        root.addWidget(c3)

        note = QLabel(
            "提示：当前偏置保存在下位机 RAM 中，仅本次上电有效；确认后请写入固件 FOC_Control.h 对应默认宏。",
            self,
        )
        note.setWordWrap(True)
        note.setProperty("caption", True)
        root.addWidget(note)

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
        self.state_labels["id_measured"].setText("--" if id_measured is None else f"{id_measured:.4f} A")
        self.state_labels["iq_measured"].setText("--" if iq_measured is None else f"{iq_measured:.4f} A")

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
        self.state_labels["offset_sp"].setText(f"{float(self.status.get('offset_sp', 0.0)):.4f} °")
        self.state_labels["offset_fy"].setText(f"{float(self.status.get('offset_fy', 0.0)):.4f} °")

        connected = bool(self.control_enabled)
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
            self.state_labels["last_result"].setText(f"{axis_name} {action_name}：{result}")
            self.state_labels["last_result"].setStyleSheet(
                "color:#ff6b6b;font-weight:bold;" if not status.get("accepted") else ""
            )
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


class SystemConfigDialog(QDialog):
    """FY Soft-Limit configuration & Dual-Axis internal Flash persistence dialog (0x05/0x22)."""

    def __init__(self, main_window):
        super().__init__(main_window)
        self.main_window = main_window
        self.config_status = {}
        self.setWindowTitle("俯仰软限位与 Flash 参数固化")
        self.setMinimumSize(620, 440)
        self.setWindowFlag(Qt.WindowContextHelpButtonHint, False)
        self.setStyleSheet(APP_STYLESHEET)

        root = QVBoxLayout(self)
        root.setContentsMargins(16, 16, 16, 16)
        root.setSpacing(12)

        # Card 1: FY Soft Limits
        c1 = _make_card(self)
        g1 = QGridLayout(c1)
        g1.setContentsMargins(14, 12, 14, 12)
        g1.setSpacing(10)
        g1.addWidget(_section_label("1. 俯仰轴 (FY) 软件限位设置", c1), 0, 0, 1, 4)

        fy_min, fy_max = get_fy_soft_limits()
        self.min_spin = QDoubleSpinBox(c1)
        self.min_spin.setRange(0.0, 359.99)
        self.min_spin.setDecimals(2)
        self.min_spin.setValue(fy_min)
        self.min_spin.setSuffix(" °")

        self.max_spin = QDoubleSpinBox(c1)
        self.max_spin.setRange(0.0, 359.99)
        self.max_spin.setDecimals(2)
        self.max_spin.setValue(fy_max)
        self.max_spin.setSuffix(" °")

        g1.addWidget(QLabel("下限角 (起始)：", c1), 1, 0)
        g1.addWidget(self.min_spin, 1, 1)
        g1.addWidget(QLabel("上限角 (终止)：", c1), 1, 2)
        g1.addWidget(self.max_spin, 1, 3)

        self.lbl_span_preview = QLabel("", c1)
        self.lbl_span_preview.setProperty("monoValue", True)
        g1.addWidget(QLabel("有效行程预览：", c1), 2, 0)
        g1.addWidget(self.lbl_span_preview, 2, 1, 1, 3)

        row_lim = QHBoxLayout()
        self.btn_apply_limits = QPushButton("应用新限位（需俯仰停机）", c1)
        self.btn_apply_limits.setProperty("variant", "primary")
        self.btn_query_cfg = QPushButton("从下位机读取", c1)
        self.btn_query_cfg.setProperty("variant", "ghost")
        row_lim.addWidget(self.btn_apply_limits, 1)
        row_lim.addWidget(self.btn_query_cfg)
        g1.addLayout(row_lim, 3, 0, 1, 4)
        root.addWidget(c1)

        # Card 2: Flash Persistence
        c2 = _make_card(self)
        v2 = QVBoxLayout(c2)
        v2.setContentsMargins(14, 12, 14, 12)
        v2.setSpacing(10)
        v2.addWidget(_section_label("2. 内部 Flash 参数固化（掉电永久保存）", c2))

        st_grid = QGridLayout()
        st_grid.setHorizontalSpacing(14)
        st_grid.setVerticalSpacing(6)
        self.lbl_sp_flash = QLabel("--", c2); self.lbl_sp_flash.setProperty("monoValue", True)
        self.lbl_fy_flash = QLabel("--", c2); self.lbl_fy_flash.setProperty("monoValue", True)
        self.lbl_last_op = QLabel("--", c2); self.lbl_last_op.setProperty("monoValue", True)
        st_grid.addWidget(QLabel("方位轴 (SP) Flash：", c2), 0, 0); st_grid.addWidget(self.lbl_sp_flash, 0, 1)
        st_grid.addWidget(QLabel("俯仰轴 (FY) Flash：", c2), 1, 0); st_grid.addWidget(self.lbl_fy_flash, 1, 1)
        st_grid.addWidget(QLabel("最近一次操作：", c2), 2, 0); st_grid.addWidget(self.lbl_last_op, 2, 1)
        v2.addLayout(st_grid)

        row_save = QHBoxLayout()
        self.btn_save_sp = QPushButton("保存方位轴 (SP) 到 Flash", c2)
        self.btn_save_fy = QPushButton("保存俯仰轴 (FY) 到 Flash", c2)
        self.btn_save_both = QPushButton("保存双轴全部参数到 Flash", c2)
        self.btn_save_both.setProperty("variant", "success")
        row_save.addWidget(self.btn_save_sp)
        row_save.addWidget(self.btn_save_fy)
        row_save.addWidget(self.btn_save_both)
        v2.addLayout(row_save)

        row_rst = QHBoxLayout()
        self.btn_reset_sp = QPushButton("恢复 SP 出厂默认", c2)
        self.btn_reset_sp.setProperty("variant", "ghost")
        self.btn_reset_fy = QPushButton("恢复 FY 出厂默认", c2)
        self.btn_reset_fy.setProperty("variant", "danger")
        row_rst.addWidget(self.btn_reset_sp)
        row_rst.addWidget(self.btn_reset_fy)
        row_rst.addStretch(1)
        v2.addLayout(row_rst)

        note = QLabel(
            "说明：保存内容包含电角度偏置、俯仰软限位及全部 PID 参数（A/B 双页 + CRC32 防掉电损坏）。"
            "仅双轴处于停机状态 (power=0) 时允许写入 Flash。",
            c2,
        )
        note.setWordWrap(True)
        note.setProperty("caption", True)
        v2.addWidget(note)
        root.addWidget(c2)

        self.min_spin.valueChanged.connect(self._update_span_preview)
        self.max_spin.valueChanged.connect(self._update_span_preview)
        self.btn_apply_limits.clicked.connect(self._on_apply_limits)
        self.btn_query_cfg.clicked.connect(self._on_query)
        self.btn_save_sp.clicked.connect(lambda: self.main_window.send_save_flash(0x00))
        self.btn_save_fy.clicked.connect(lambda: self.main_window.send_save_flash(0x01))
        self.btn_save_both.clicked.connect(self._on_save_both)
        self.btn_reset_sp.clicked.connect(lambda: self.main_window.send_reset_flash(0x00))
        self.btn_reset_fy.clicked.connect(lambda: self.main_window.send_reset_flash(0x01))

        self._update_span_preview()
        self.set_connected(self.main_window.is_connected)

    def _update_span_preview(self):
        lo = self.min_spin.value() % 360.0
        hi = self.max_spin.value() % 360.0
        span = (hi - lo) % 360.0
        if lo > hi:
            text = f"{lo:g}° → 0° → {hi:g}°（跨度 {span:.1f}°）"
        else:
            text = f"{lo:g}° → {hi:g}°（跨度 {span:.1f}°）"
        if not (5.0 <= span <= 355.0):
            text += "  [无效：跨度需在 5°~355°]"
        self.lbl_span_preview.setText(text)

    def set_connected(self, connected):
        for b in (self.btn_query_cfg, self.btn_save_sp, self.btn_save_fy,
                  self.btn_save_both, self.btn_reset_sp, self.btn_reset_fy):
            b.setEnabled(bool(connected))

    def _on_apply_limits(self):
        self.main_window.send_fy_soft_limits(self.min_spin.value(), self.max_spin.value())

    def _on_query(self):
        self.main_window.request_config_status(0x00, manual=True)
        QTimer.singleShot(80, lambda: self.main_window.request_config_status(0x01, manual=True))

    def _on_save_both(self):
        self.main_window.send_save_flash(0x00)
        QTimer.singleShot(250, lambda: self.main_window.send_save_flash(0x01))

    def update_status(self, status):
        axis = int(status["axis"])
        self.config_status[axis] = dict(status)
        valid_txt = f"已固化 (序号 #{status['flash_sequence']})" if status["flash_valid"] else "未固化（使用默认）"
        if axis == 0x00:
            self.lbl_sp_flash.setText(valid_txt)
        else:
            self.lbl_fy_flash.setText(
                f"{valid_txt} | 限位 {status['fy_limit_min_deg']:g}° → {status['fy_limit_max_deg']:g}°"
            )
            self.min_spin.blockSignals(True)
            self.max_spin.blockSignals(True)
            self.min_spin.setValue(status["fy_limit_min_deg"])
            self.max_spin.setValue(status["fy_limit_max_deg"])
            self.min_spin.blockSignals(False)
            self.max_spin.blockSignals(False)
            self._update_span_preview()

        action = status["last_action"]
        axis_name = "SP" if axis == 0x00 else "FY"
        act_name = CONFIG_ACTION_NAMES.get(action, f"动作{action}")
        res_txt = "成功" if status["accepted"] else "被拒绝（请确认该轴已停机）"
        self.lbl_last_op.setText(f"{axis_name} {act_name}：{res_txt}")
        self.lbl_last_op.setStyleSheet("" if status["accepted"] else "color:#ff6b6b;font-weight:bold;")

    def showEvent(self, event):
        super().showEvent(event)
        self.set_connected(self.main_window.is_connected)
        if self.main_window.is_connected:
            self.main_window.request_config_status(0x00, manual=False)
            QTimer.singleShot(80, lambda: self.main_window.request_config_status(0x01, manual=False))
