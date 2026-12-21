"""Offscreen GUI, no physical serial endpoint."""
import io
import os
import time

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
from turntable_control import MainWindow, QApplication, build_electrical_calibration_query_frame
from test_stream import extension
from serial_evidence import summarize


class FakeSerial:
    is_open = True
    port = 'fake'

    def __init__(self):
        self.tx = []

    def write(self, data):
        self.tx.append(bytes(data))
        return len(data)

    def close(self):
        self.is_open = False


def main():
    app = QApplication.instance() or QApplication([])
    win = MainWindow()
    port = FakeSerial()
    win.serial_connection = port
    win.is_connected = True
    win._capture = io.StringIO()
    win._last_health_time = time.monotonic()
    assert win.send_heartbeat()
    assert port.tx[-1] == build_electrical_calibration_query_frame() * 2
    win._last_health_time -= 2
    assert not win.send_heartbeat()
    assert [frame[2:4] for frame in port.tx[-2:]] == [bytes((0, 0)), bytes((0, 1))]
    assert not win._send_axis_power_command(0, True)
    win._stop_pending = {0: 0, 1: 0}
    health = bytearray(extension(0x18, 57))
    health[4] = 4
    health[-3] = sum(health[2:-3]) & 255
    win._serial_buffer = extension(0x12, 33) + health
    win.parse_servo_tracking_data()
    assert win.az_power_state == -2 and win.el_power_state == 0
    assert not win._send_axis_power_command(0, True)
    win._serial_buffer = extension(0x12, 33) + extension(0x18, 57)
    win.parse_servo_tracking_data()
    assert win.az_power_state == 0 and not win._stop_pending
    assert not win._link_stale and len(port.tx) == 3
    win._capture.seek(0)
    assert summarize(win._capture)['tx_bytes'] == 28
    assert win.disconnect_serial()
    assert not port.is_open
    win.is_connected = False
    win.close()
    app.processEvents()
    print('PASS: heartbeat, stale link, stop readback, raw capture, disconnect')


if __name__ == '__main__':
    main()
