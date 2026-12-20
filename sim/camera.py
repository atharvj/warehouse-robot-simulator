"""Serve only the latest frame from Gazebo's fixed RGB sensor."""
import io
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import sys
import threading
import time

from PIL import Image
import rclpy
from sensor_msgs.msg import Image as Frame

latest = None


def receive(msg):
    global latest
    if msg.encoding != 'rgb8':
        raise ValueError(msg.encoding)
    image = Image.frombytes('RGB', (msg.width, msg.height), bytes(msg.data))
    if overlay:
        overlay.draw(image)
    buf = io.BytesIO()
    image.save(buf, 'JPEG', quality=92)
    latest = buf.getvalue()
    if recording:
        recording.write(latest)
    if Path('/captures').is_dir():
        tmp = Path('/captures/frame.tmp')
        tmp.write_bytes(latest)
        tmp.replace(f'/captures/{sys.argv[1]}.jpg')


class Stream(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.end_headers()
        previous = None
        while rclpy.ok():
            frame = latest
            if frame is not previous:
                try:
                    self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n\r\n'
                                     + frame + b'\r\n')
                except OSError:
                    break
                previous = frame
            time.sleep(.1)


rclpy.init()
node = rclpy.create_node('warehouse_camera')
overlay = None
if sys.argv[1] == 'route':
    from overlay import Overlay
    overlay = Overlay(node)
if sys.argv[1] == 'survey':
    from overlay import SurveyView
    overlay = SurveyView(node)
name = 'survey' if sys.argv[1] == 'survey' else 'delivery'
recording = open(f'/captures/{name}.mjpeg', 'wb', buffering=0) if '--record' in sys.argv else None
node.create_subscription(Frame, '/view', receive, 1)
server = ThreadingHTTPServer(('', 8080), Stream)
threading.Thread(target=server.serve_forever, daemon=True).start()
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
