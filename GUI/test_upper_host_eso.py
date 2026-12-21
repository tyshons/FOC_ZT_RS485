import importlib.util
import os
import struct

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication


SOURCE = os.path.join(os.path.dirname(__file__), "turntable_control.py")
SPEC = importlib.util.spec_from_file_location("turntable_control_under_test", SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def append_checksum_and_tail(frame):
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\r\n")
    return bytes(frame)


def make_eso_report():
    frame = bytearray([
        0xA5, 0x5A, 0x05, 0x1C,
        3, 1, 1, 1,
    ])
    frame.extend(struct.pack(
        "<ffffffffffff",
        30.0, 0.2, 0.3,
        0.4, 0.08, 1.5, 1.4, 0.05,
        0.5235988, -10.0, 0.001, 0.002,
    ))
    frame.extend(struct.pack("<II", 40, 400))
    return append_checksum_and_tail(frame)


class FakeSerial:
    def __init__(self):
        self.is_open = True
        self.writes = []

    def write(self, data):
        self.writes.append(bytes(data))


def main():
    config = MODULE.build_eso_config_frame(30.0, 0.2, 0.3)
    assert len(config) == 20
    assert config[:5] == b"\xA5\x5A\x05\x1B\x01"
    assert config[-2:] == b"\r\n"
    assert MODULE.build_eso_query_frame().hex().upper() == "A55A051B200D0A"

    for invalid in ((4.9, 0.2, 0.3), (30.0, 1.1, 0.3), (30.0, 0.2, 2.1)):
        try:
            MODULE.build_eso_config_frame(*invalid)
        except ValueError:
            pass
        else:
            raise AssertionError("超出安全范围的ESO参数未被拒绝")

    report = MODULE.parse_eso_report_frame(make_eso_report())
    assert report["active_mode"] == 3
    assert report["eso_active"]
    assert report["saturated"]
    assert report["config_accepted"]
    assert abs(report["iq_eso_a"] - 0.08) < 1.0e-6
    assert report["saturation_count"] == 40
    assert report["update_count"] == 400

    application = QApplication.instance() or QApplication([])
    window = MODULE.MainWindow()
    serial_port = FakeSerial()
    window.serial_connection = serial_port
    window.is_connected = True
    window.open_experiment_control()

    assert window.handle_eso_report_frame(make_eso_report())
    assert window.experiment_dialog.eso_status_labels["state"].text().startswith(
        "运行中"
    )
    assert "10.00%" in window.experiment_dialog.eso_status_labels[
        "saturation"
    ].text()

    # 状态轮询只能显示下位机实际值，不能覆盖用户正在编辑的新限幅。
    window.experiment_dialog.eso_limit_spin.setValue(0.4)
    assert window.handle_eso_report_frame(make_eso_report())
    assert abs(window.experiment_dialog.eso_limit_spin.value() - 0.4) < 1.0e-9

    window.eso_status = {}
    window._serial_buffer = make_eso_report()
    window.parse_servo_tracking_data()
    assert window.eso_status["update_count"] == 400

    assert window.apply_eso_config()
    assert serial_port.writes[-1][:4] == b"\xA5\x5A\x05\x1B"
    assert len(serial_port.writes[-1]) == 20
    assert abs(struct.unpack("<f", serial_port.writes[-1][13:17])[0] - 0.4) < 1.0e-6

    window.append_servo_telemetry(10.0, 0.0, 1.5, 0.0)
    assert window.experiment_mode_data[-1] == 3
    assert abs(window.iq_eso_raw_data[-1] - 0.4) < 1.0e-6
    assert abs(window.iq_eso_data[-1] - 0.08) < 1.0e-6
    assert abs(window.eso_saturation_ratio_data[-1] - 0.1) < 1.0e-6

    window.is_connected = False
    window.serial_connection = None
    window.close()
    application.processEvents()
    print("upper-host ESO tests passed")


if __name__ == "__main__":
    main()
