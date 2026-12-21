import importlib.util
import os
import struct
import sys
import types


os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

# 协议测试不创建图表；测试环境没有安装 pyqtgraph 时提供最小导入占位。
if "pyqtgraph" not in sys.modules:
    pyqtgraph = types.ModuleType("pyqtgraph")
    pyqtgraph.__path__ = []
    exporters = types.ModuleType("pyqtgraph.exporters")
    pyqtgraph.exporters = exporters
    sys.modules["pyqtgraph"] = pyqtgraph
    sys.modules["pyqtgraph.exporters"] = exporters

SOURCE = os.path.join(os.path.dirname(__file__), "turntable_control.py")
SPEC = importlib.util.spec_from_file_location("turntable_dual_axis_test", SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def finish_frame(frame):
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\r\n")
    return bytes(frame)


class DummyLineEdit:
    def __init__(self):
        self.text_value = ""
        self.placeholder = ""

    def setText(self, value):
        self.text_value = value

    def text(self):
        return self.text_value

    def clear(self):
        self.text_value = ""

    def setPlaceholderText(self, value):
        self.placeholder = value


class CalibrationDialogParent(MODULE.QMainWindow):
    def __init__(self):
        super().__init__()
        self.is_connected = True
        self.az_power_state = 0
        self.el_power_state = 0
        self.current_az_actual = 96.0
        self.current_el_actual = 42.5
        self.last_d_current_a = 0.49
        self.last_el_d_current_a = 0.0
        self.last_q_current_a = 0.01
        self.last_el_q_current_a = 0.0
        self.commands = []
        self.logs = []

    def request_electrical_calibration_status(self, manual=False):
        return True

    def request_adc_phase_current(self, axis, manual=False):
        return True

    def send_adc_current_offset_calibration(self, axis):
        self.commands.append(("adc_offset", axis))
        return True

    def send_electrical_calibration_command(self, action, axis, value=0.0):
        self.commands.append((action, axis, value))
        return True

    def _send_axis_power_command(self, axis, enable):
        self.commands.append(("power", axis, enable))
        return True

    def log_message(self, message):
        self.logs.append(message)


def make_window_harness():
    window = MODULE.MainWindow.__new__(MODULE.MainWindow)
    window.logs = []
    window.log_message = window.logs.append
    window.input_az_target = DummyLineEdit()
    window.input_el_target = DummyLineEdit()
    window.current_az_target = 0.0
    window.current_el_target = 0.0
    window.target_sync_valid = False
    window.time_data = [0.0]
    window.az_speed_data = [0.0]
    window.el_speed_data = [0.0]
    window.iq_current_data_sp = [0.0]
    window.id_current_data_sp = [0.0]
    window.iq_current_data_fy = [0.0]
    window.id_current_data_fy = [0.0]
    window.experiment_dialog = None
    window.electrical_calibration_dialog = None
    window.electrical_calibration_status = {}
    window.adc_phase_current_status = {}
    window._last_calibration_result_key = None
    window.record_recent_speed_sample = lambda value: None
    window.power_updates = []
    window.apply_azimuth_power_state = (
        lambda state: window.power_updates.append((0, state))
    )
    window.apply_elevation_power_state = (
        lambda state: window.power_updates.append((1, state))
    )
    window.apply_axis_power_state = (
        lambda axis, state: window.power_updates.append((axis, state))
    )
    window._telemetry_rx_count = 0
    window._speed_command_sequence = 1
    window._last_speed_ack_sequence = 0
    window._pending_speed_target = 12.0
    window._pending_speed_axis = 1
    window.last_rx_valid_frame_count = 0
    window.last_rx_invalid_frame_count = 0
    window.last_rx_dropped_frame_count = 0
    window.last_rx_uart_error_count = 0
    window.last_foc_fault_code = None
    window.last_foc_fault_code_fy = None
    return window


def test_target_report(window):
    frame = bytearray([0xA5, 0x5A, 0x05, 0x14, 0x03])
    frame.extend(struct.pack("<ff", 123.5, 45.25))
    assert window.handle_target_report_frame(finish_frame(frame))
    assert window.target_sync_valid
    assert abs(window.current_az_target - 123.5) < 1.0e-6
    assert abs(window.current_el_target - 45.25) < 1.0e-6


def test_fy_soft_limit():
    assert MODULE.clamp_fy_target_angle(300.0) == 300.0
    assert MODULE.clamp_fy_target_angle(350.0) == 350.0
    assert MODULE.clamp_fy_target_angle(360.0) == 0.0
    assert MODULE.clamp_fy_target_angle(100.0) == 100.0
    assert MODULE.clamp_fy_target_angle(150.0) == 150.0
    assert MODULE.clamp_fy_target_angle(200.0) == 150.0
    assert MODULE.clamp_fy_target_angle(250.0) == 300.0
    assert MODULE.fy_limited_angle_error(350.0, 0.0) == -10.0
    assert MODULE.fy_limited_angle_error(0.0, 350.0) == 10.0
    assert MODULE.fy_limited_angle_error(100.0, 350.0) == 110.0
    assert MODULE.fy_limited_angle_error(350.0, 100.0) == -110.0


def test_tracking_enable_command():
    assert MODULE.build_tracking_enable_command(True) == (
        b"\xA5\x5A\x03\x04\x01\x08\x0D\x0A"
    )
    assert MODULE.build_tracking_enable_command(False) == (
        b"\xA5\x5A\x03\x04\x00\x07\x0D\x0A"
    )


def test_single_axis_fy_target(window):
    window.current_mode = "servo"
    window.is_connected = True
    window.sent_frames = []
    window.send_serial_data = lambda frame: window.sent_frames.append(frame) or True
    window.input_az_target.clear()
    window.input_el_target.setText("100")

    window.send_target_angle()

    frame = window.sent_frames[-1]
    assert len(frame) == 12
    assert frame[:5] == b"\xA5\x5A\x02\x01\x01"
    assert abs(struct.unpack("<f", frame[5:9])[0] - 100.0) < 1.0e-6
    assert (sum(frame[2:9]) & 0xFF) == frame[9]
    assert abs(window.current_el_target - 100.0) < 1.0e-6


def test_telemetry_report(window):
    frame = bytearray([0xA5, 0x5A, 0x05, 0x12])
    frame.extend(struct.pack("<ffffff", 6.0, -12.0, 1.1, 0.1, -2.2, -0.2))
    frame.extend(bytes([2, 1]))
    report = finish_frame(frame)
    assert len(report) == 33
    assert window.handle_telemetry_report_frame(report)
    assert window.power_updates[-2:] == [(0, 2), (1, 1)]
    assert abs(window.iq_current_data_sp[-1] - 1.1) < 1.0e-6
    assert abs(window.id_current_data_sp[-1] - 0.1) < 1.0e-6
    assert abs(window.iq_current_data_fy[-1] + 2.2) < 1.0e-6
    assert abs(window.id_current_data_fy[-1] + 0.2) < 1.0e-6


def test_speed_report(window):
    frame = bytearray([0xA5, 0x5A, 0x05, 0x17, 1, 1, 1, 2])
    frame.extend(struct.pack("<fff", 12.0, 47.5, 2.0))
    report = finish_frame(frame)
    assert len(report) == 23
    assert window.handle_speed_report_frame(report)
    assert abs(window.current_el_speed_target - 12.0) < 1.0e-6
    assert window.power_updates[-1] == (1, 2)


def test_health_report(window):
    frame = bytearray([0xA5, 0x5A, 0x05, 0x18, 0, 2])
    frame.extend(struct.pack("<IIIIIIIIIIII", 1, 2, 3, 4, 5, 6,
                             7, 8, 9, 10, 11, 12))
    report = finish_frame(frame)
    assert len(report) == 57
    assert window.handle_health_report_frame(report)
    assert window.last_foc_fault_code == 0
    assert window.last_foc_fault_code_fy == 2
    assert window.last_ssi_frame_age_ms == 1
    assert window.last_ssi_frame_age_ms_fy == 2
    assert window.last_rx_uart_error_count == 12

    pwm_failed = bytearray([0xA5, 0x5A, 0x05, 0x18, 0, 3])
    pwm_failed.extend(struct.pack("<IIIIIIIIIIII", *(0 for _ in range(12))))
    pwm_failed_report = finish_frame(pwm_failed)
    assert window.handle_health_report_frame(pwm_failed_report)
    assert any("PWM启动失败" in message for message in window.logs)

    damaged = bytearray(pwm_failed_report)
    damaged[20] ^= 0x01
    assert not window.handle_health_report_frame(damaged)
    assert "计算=0x" in window.logs[-1]
    assert "原始=A55A0518" in window.logs[-1]

    # 新57字节帧的载荷中可能自然出现0D0A，不能被误判成旧24字节帧尾。
    embedded_tail = bytearray([0xA5, 0x5A, 0x05, 0x18, 0, 0])
    counters = [1, 1, 0, 0, 0x00000A0D, 0, 0, 0, 1, 0, 0, 0]
    embedded_tail.extend(struct.pack("<IIIIIIIIIIII", *counters))
    window._serial_buffer = finish_frame(embedded_tail)
    window.parse_servo_tracking_data()
    assert window._serial_buffer == b""
    assert window.last_ssi_rejected_count == 0x00000A0D


def test_electrical_calibration_protocol(window):
    command = MODULE.build_electrical_calibration_command(
        MODULE.ELECTRICAL_CALIBRATION_ACTION_START, 1, 0.5
    )
    assert len(command) == 13
    assert command[:6] == b"\xA5\x5A\x05\x20\x01\x01"
    assert (sum(command[2:10]) & 0xFF) == command[10]

    frame = bytearray([0xA5, 0x5A, 0x05, 0x21, 0x02, 0x01, 0x01, 0x01])
    frame.extend(struct.pack("<ffffff", 96.0, 42.5, 96.0, 42.5, 0.0, 0.5))
    frame.extend(bytes([0, 2]))
    report = finish_frame(frame)
    assert len(report) == 37
    assert window.handle_electrical_calibration_report_frame(report)
    assert window.electrical_calibration_status["active_mask"] == 0x02
    assert abs(window.electrical_calibration_status["offset_fy"] - 42.5) < 1.0e-6
    assert window.power_updates[-2:] == [(0, 0), (1, 2)]


def test_adc_phase_current_protocol(window):
    query = MODULE.build_adc_phase_current_query_frame(1)
    assert query == b"\xA5\x5A\x05\x19\x01\x1F\x0D\x0A"

    calibration = MODULE.build_adc_current_offset_calibration_frame(1)
    assert calibration == b"\xA5\x5A\x05\x19\x01\x01\x20\x0D\x0A"

    frame = bytearray([0xA5, 0x5A, 0x05, 0x19, 0x01, 0x01])
    frame.extend(struct.pack("<fff", -1.0, 0.5, 0.5))
    report = finish_frame(frame)
    assert len(report) == 21
    assert window.handle_adc_phase_current_report_frame(report)
    status = window.adc_phase_current_status[1]
    assert status["calibrated"]
    assert abs(status["current_u"] + 1.0) < 1.0e-6
    assert abs(status["current_v"] - 0.5) < 1.0e-6
    assert abs(status["current_w"] - 0.5) < 1.0e-6


def test_electrical_calibration_dialog():
    app = MODULE.QApplication.instance() or MODULE.QApplication([])
    parent = CalibrationDialogParent()
    dialog = MODULE.ElectricalCalibrationDialog(parent)
    dialog.set_connected(True)
    dialog.update_status({
        "active_mask": 0,
        "last_action": 0,
        "last_axis": 0xFF,
        "accepted": True,
        "current_angle_sp": 96.0,
        "current_angle_fy": 42.5,
        "offset_sp": 96.0,
        "offset_fy": 42.5,
        "ud_target_sp": 0.0,
        "ud_target_fy": 0.0,
        "power_state_sp": 0,
        "power_state_fy": 0,
    })
    dialog.update_adc_phase_current({
        "axis": 0,
        "calibrated": True,
        "current_u": -1.0,
        "current_v": 0.5,
        "current_w": 0.5,
    })
    assert dialog.start_button.isEnabled()
    dialog.start_calibration()
    assert parent.commands[-1][0] == MODULE.ELECTRICAL_CALIBRATION_ACTION_START
    assert parent.commands[-1][1] == 0
    assert abs(parent.commands[-1][2] - 0.1) < 1.0e-6
    dialog.calibrate_current_offset()
    assert parent.commands[-1] == ("adc_offset", 0)
    assert "96.0000" in dialog.state_labels["offset_sp"].text()
    assert "-1.0000 / +0.5000 / +0.5000" in (
        dialog.state_labels["adc_phase_current"].text()
    )
    dialog.close()
    app.processEvents()


def main():
    window = make_window_harness()
    test_fy_soft_limit()
    test_tracking_enable_command()
    test_single_axis_fy_target(window)
    test_target_report(window)
    test_telemetry_report(window)
    test_speed_report(window)
    test_health_report(window)
    test_electrical_calibration_protocol(window)
    test_adc_phase_current_protocol(window)
    test_electrical_calibration_dialog()
    print("dual-axis upper-host protocol tests passed")


if __name__ == "__main__":
    main()
