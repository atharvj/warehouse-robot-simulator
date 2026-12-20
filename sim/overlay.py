"""Project ROS map coordinates onto the fixed top-down Gazebo image."""
import math

from nav_msgs.msg import Path
from PIL import ImageDraw, ImageFont
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

HEIGHT = 12.5
FOV = 1.35


class Overlay:
    def __init__(self, node):
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.plan = []
        self.trail = []
        self.text = 'Localizing'
        self.font = ImageFont.truetype('DejaVuSans-Bold.ttf', 19)
        node.create_subscription(Path, '/plan', self.route, 1)
        node.create_subscription(String, '/delivery_status', self.status, 1)

    def route(self, message):
        self.plan = [(p.pose.position.x, p.pose.position.y) for p in message.poses]

    def status(self, message):
        self.text = message.data

    def draw(self, image):
        draw = ImageDraw.Draw(image)
        scale = image.width / (2 * math.tan(FOV/2) * HEIGHT)

        def pixel(x, y):
            return round(image.width/2 + scale*x), round(image.height/2 - scale*y)

        if self.tf.can_transform('map', 'base_link', Time()):
            p = self.tf.lookup_transform('map', 'base_link', Time()).transform.translation
            self.trail.append(pixel(p.x, p.y))
        for points, color in [([pixel(*p) for p in self.plan], '#55e7ff'),
                              (self.trail, '#ffca40')]:
            if len(points) > 1:
                draw.line(points, fill='#0e2033', width=8, joint='curve')
                draw.line(points, fill=color, width=4, joint='curve')
        if self.plan:
            x, y = pixel(*self.plan[-1])
            draw.ellipse((x-13, y-13, x+13, y+13), outline='white', width=3)
        if self.trail:
            x, y = self.trail[-1]
            draw.ellipse((x-27, y-27, x+27, y+27), outline='#ffca40', width=2)
        draw.rectangle((0, 0, image.width, 50), fill='#0e2033')
        for x, text, color in [(22, 'WAREHOUSE   /   01', 'white'), (300, self.text, 'white'),
                               (831, '━━  Nav2 plan', '#55e7ff'), (991, '━━  Traveled', '#ffca40')]:
            draw.text((x, 13), text, fill=color, font=self.font)
