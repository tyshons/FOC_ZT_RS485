import importlib.util
import os
import struct
import time
import csv
import tempfile

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PyQt5.QtWidgets import QApplication, QFileDialog


SOURCE = os.path.join(os.path.dirname(__file__), "turntable_control.py")
SPEC = importlib.util.spec_from_file_location("turntable_control_lff_test", SOURCE)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def append_checksum_and_tail(frame):
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\r\n")
    return bytes(frame)


def make_lff_report():
    frame = bytearray([
        0xA5, 0x5A, 0x05, 0x1D,
        4, 1, 1, 1, 1, 5,
    ])
    frame.extend(struct.pack("<H", 360))
    frame.extend(struct.pack("<IIII", 6, 6, 2, 0))
    frame.extend(struct.pack("<fffff", 0.998, 0.25, 0.05, 0.12, 0.03))
    frame.extend(struct.pack(
        "<ffffff", 0.80, 0.20, -0.17, 1.0e-6, 0.04, 0.05
    ))
    frame.extend(struct.pack("<I", 0x13579BDF))
    frame.append(0x01)
    return append_checksum_and_tail(frame)


def make_lff_order_report(order=4):
    frame = bytearray([
        0xA5, 0x5A, 0x05, 0x1E, order, 1, 1, 0,
    ])
    frame.extend(struct.pack("<fffff", 0.9, 0.1, -0.2, 0.03, -0.04))
    frame.extend(struct.pack("<I", 2))
    return append_checksum_and_tail(frame)


def make_lff_table_report(start_bin=0):
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1F])
    frame.extend(struct.pack("<H", start_bin))
    frame.extend(bytes([16, 1]))
    frame.extend(struct.pack("<f", 0.2))
    frame.extend(struct.pack("<" + "f" * 16, *[0.001 * i for i in range(16)]))
    return append_checksum_and_tail(frame)


class FakeSerial:
    def __init__(self):
        self.is_open = True
        self.writes = []

    def write(self, data):
        self.writes.append(bytes(data))


def main():
    query = MODULE.build_lff_query_frame()
    assert query.hex().upper() == "A55A051D220D0A"

    status = MODULE.parse_lff_report_frame(make_lff_report())
    assert status["active_mode"] == 4
    assert status["learning_active"]
    assert status["learning_requested"]
    assert status["learning_mode"] == 1
    assert status["selected_order_count"] == 5
    assert status["current_bin"] == 360
    assert status["revolution_count"] == 6
    assert status["covered_revolution_count"] == 6
    assert status["update_count"] == 2
    assert status["dropped_revolution_count"] == 0
    assert abs(status["table_peak_current_a"] - 0.12) < 1.0e-6
    assert abs(status["global_rho"] - 0.8) < 1.0e-6
    assert abs(status["iq_learning_dc_a"] - 0.2) < 1.0e-6
    assert status["training_noise_enabled"]
    assert status["training_noise_seed"] == 0x13579BDF

    config = MODULE.build_experiment_config_frame(
        5, 0x11, 1, 1, 40, 0.05, 0x13579BDF
    )
    assert len(config) == 20
    assert config[5] == 0x11
    assert struct.unpack("<I", config[13:17])[0] == 0x13579BDF
    assert MODULE.build_lff_order_query_frame(0)[:5] == b"\xA5\x5A\x05\x1E\x00"
    order_result = MODULE.parse_lff_order_report_frame(make_lff_order_report())
    assert order_result["order"] == 4
    assert order_result["selected"]
    assert abs(order_result["learned_sin_current_a"] + 0.04) < 1.0e-6
    table_result = MODULE.parse_lff_table_report_frame(make_lff_table_report())
    assert table_result["count"] == 16
    assert abs(table_result["dc_current_a"] - 0.2) < 1.0e-6
    assert abs(table_result["ac_current_a"][15] - 0.015) < 1.0e-6

    application = QApplication.instance() or QApplication([])
    window = MODULE.MainWindow()
    serial_port = FakeSerial()
    window.serial_connection = serial_port
    window.is_connected = True
    window.open_experiment_control()

    assert window.handle_lff_report_frame(make_lff_report())
    assert window.experiment_dialog.learning_status_labels["state"].text() == "学习中"
    assert "6 / 6" in window.experiment_dialog.learning_status_labels[
        "revolutions"
    ].text()
    assert "0.1200 A" in window.experiment_dialog.learning_status_labels[
        "table"
    ].text()
    assert "0.2000 A" in window.experiment_dialog.learning_status_labels[
        "dc"
    ].text()

    window.lff_status = {}
    window._serial_buffer = make_lff_report()
    window.parse_servo_tracking_data()
    assert window.lff_status["update_count"] == 2

    mode_index = window.experiment_dialog.mode_combo.findData(4)
    window.experiment_dialog.mode_combo.setCurrentIndex(mode_index)
    window.experiment_status = {"active_mode": 4, "learning_active": False}
    window.az_power_state = 2
    window.last_foc_fault_code = 0
    now = time.monotonic()
    window._recent_speed_samples = [
        (now - 2.0 + 0.05 * index, 5.0) for index in range(41)
    ]
    window.start_learning_feedforward()
    start_frame = serial_port.writes[-1]
    assert start_frame[:4] == b"\xA5\x5A\x05\x15"
    assert start_frame[4] == 4
    assert start_frame[5] == 0x01
    assert start_frame[6] == 1

    window.pause_learning_feedforward()
    assert serial_port.writes[-1][5] == 0x00
    window.clear_learning_table()
    assert serial_port.writes[-1][5] == 0x02

    window.lff_status = status
    window.append_servo_telemetry(10.0, 0.0, 1.5, 0.0)
    assert window.lff_learning_active_data[-1] == 1
    assert window.lff_update_count_data[-1] == 2
    assert abs(window.lff_table_peak_current_data[-1] - 0.12) < 1.0e-6
    assert abs(window.lff_learning_dc_current_data[-1] - 0.2) < 1.0e-6
    assert window.lff_training_noise_enabled_data[-1] == 1

    assert window.handle_lff_order_report_frame(make_lff_order_report())
    assert 4 in window.lff_order_results[2]
    assert window.handle_lff_table_report_frame(make_lff_table_report())
    assert abs(window.lff_table_values[15] - 0.015) < 1.0e-6

    # 遥测CSV新增字段后，表头和每一行仍必须严格等长。
    original_get_save_file_name = QFileDialog.getSaveFileName
    with tempfile.TemporaryDirectory() as temporary_directory:
        output_path = os.path.join(temporary_directory, "telemetry.csv")
        QFileDialog.getSaveFileName = staticmethod(
            lambda *args, **kwargs: (output_path, "CSV 表格 (*.csv)")
        )
        try:
            window.export_data()
        finally:
            QFileDialog.getSaveFileName = original_get_save_file_name
        with open(output_path, "r", encoding="utf-8-sig", newline="") as file:
            rows = list(csv.reader(file))
        assert len(rows) == 2
        assert len(rows[0]) == len(rows[1])

    window.is_connected = False
    window.serial_connection = None
    window.close()
    application.processEvents()
    print("upper-host learning feedforward tests passed")


if __name__ == "__main__":
    main()
