"""Exercise the Phase 2 video panel against loopback MJPEG and UDP only."""
import os
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
os.environ["no_proxy"] = "127.0.0.1"

import cv2
import numpy as np
from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtTest import QTest
from turntable_control import QApplication, MainWindow
from widgets import VideoStreamWorker


def wait_until(condition, seconds=4):
    deadline = time.monotonic() + seconds
    while not condition():
        if time.monotonic() >= deadline:
            raise AssertionError("Timed out waiting for video state")
        QTest.qWait(10)


def main():
    app = QApplication.instance() or QApplication([])
    frame = np.zeros((360, 640, 3), np.uint8)
    frame[:, :] = (12, 30, 80)
    jpeg = cv2.imencode(".jpg", frame)[1].tobytes()
    interrupt = threading.Event()
    requests = []

    class Stream(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            requests.append(self.path)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while not interrupt.wait(0.035):
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpeg + b"\r\n")
            except OSError:
                pass

    worker = VideoStreamWorker("http://127.0.0.1/stream.mjpg")
    notifications = []
    worker.frame_ready.connect(lambda: notifications.append(True))
    worker._publish_frame(frame)
    worker._publish_frame(frame + 10)
    assert len(notifications) == 1
    assert worker.take_latest_frame().pixelColor(0, 0).red() == 90

    with ThreadingHTTPServer(("127.0.0.1", 0), Stream) as http, socket.socket(
            socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind(("127.0.0.1", 0))
        udp.settimeout(0.5)
        threading.Thread(target=http.serve_forever, daemon=True).start()

        def expect(command):
            for _ in range(2):
                assert udp.recv(128) == command, command

        win = MainWindow()
        win.setAttribute(Qt.WA_DontShowOnScreen)
        win.show()
        try:
            win.input_video_ip.setText("invalid ip")
            win.btn_video_conn.click()
            assert win.video_worker is None and not win.btn_video_track.isEnabled()
            win.input_video_ip.setText("127.0.0.1")
            win.spin_video_port.setValue(http.server_port)
            win.spin_ctrl_port.setValue(udp.getsockname()[1])
            win.btn_mode_track.click()
            wait_until(lambda: win.latest_video_image is not None)
            assert requests == ["/stream.mjpg"] and not win.spin_ctrl_port.isEnabled()
            wait_until(lambda: win.video_fps_label.text() != "— FPS")
            assert float(win.video_fps_label.text().split()[0]) > 0
            canvas = win.video_canvas
            assert canvas._image.width() == 640 and canvas._image.height() == 360
            dr = canvas._display_rect
            # Ignore clicks in the letterbox, and normalize a reverse drag.
            if dr.left() > 1:
                QTest.mousePress(canvas, Qt.LeftButton, pos=QPoint(1, dr.center().y()))
                QTest.mouseRelease(canvas, Qt.LeftButton, pos=dr.center())
                assert not win.btn_video_track.isEnabled()
            p1 = QPoint(*canvas._widget_point((480, 270)))
            p2 = QPoint(*canvas._widget_point((160, 90)))
            x1, y1 = canvas._image_point(p1)
            x2, y2 = canvas._image_point(p2)
            QTest.mousePress(canvas, Qt.LeftButton, pos=p1)
            QTest.mouseMove(canvas, p2)
            QTest.mouseRelease(canvas, Qt.LeftButton, pos=p2)
            values = [round(10000 * n / d) for n, d in
                      ((x2, 640), (y2, 360), (x1-x2, 640), (y1-y2, 360))]
            assert all(abs(a-b) < 65 for a, b in zip(values, (2500, 2500, 5000, 5000)))
            expect(("ROI_N,%d,%d,%d,%d" % tuple(values)).encode("ascii"))
            for btn, cmd in ((win.btn_video_track, b"TRACK"), (win.btn_video_zoom_in, b"ZOOM_IN"),
                             (win.btn_video_zoom_out, b"ZOOM_OUT"), (win.btn_video_zoom_stop, b"ZOOM_STOP"),
                             (win.btn_clear_roi, b"CLEAR")):
                assert btn.isEnabled()
                btn.click()
                expect(cmd)
            assert not win.btn_video_track.isEnabled()
            interrupt.set()
            wait_until(lambda: win.latest_video_image is None)
            assert win.video_fps_label.text() == "— FPS"
            interrupt.clear()
            wait_until(lambda: win.latest_video_image is not None)
            assert not win.btn_video_track.isEnabled()
            win.btn_video_conn.click()
            wait_until(lambda: win.video_worker is None)
            assert win.video_board_ip is None and win.spin_ctrl_port.isEnabled()
            assert win.latest_video_image is None and not win.btn_video_zoom_in.isEnabled()
            win.input_video_ip.setText(f"http://127.0.0.1:{http.server_port}/other.mjpeg")
            win.btn_video_conn.click()
            wait_until(lambda: win.latest_video_image is not None)
            assert requests[-1] == "/other.mjpeg"
        finally:
            win.close()
            interrupt.set()
            wait_until(lambda: win.video_worker is None and not win.isVisible())
            http.shutdown()
            app.processEvents()
    print("PASS: MJPEG, latest frame, FPS, scaled ROI, UDP controls, reconnect and close")


if __name__ == "__main__":
    main()
