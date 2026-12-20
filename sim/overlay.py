"""Project ROS map coordinates onto the fixed top-down Gazebo image."""
import math

from nav_msgs.msg import Path
from PIL import ImageDraw, ImageFont
from rclpy.time import Time
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener

HEIGHT = 12.5
FOV = 1.35


class Overlay:
    def __init__(self, node):
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.event = ''
        self.valid = self.moving = False
        node.create_subscription(String, '/fault_event', self.fault, 10)
        node.create_subscription(Bool, '/scan_valid', self.health, 1)
        node.create_subscription(Twist, '/drive', self.motion, 1)
        self.plan = []
        self.trail = []
        self.text = 'Localizing'
        self.font = ImageFont.truetype('DejaVuSans-Bold.ttf', 19)
        node.create_subscription(Path, '/plan', self.route, 1)
        node.create_subscription(String, '/delivery_status', self.status, 1)

    def fault(self, msg):
        phase, mode, _ = msg.data.split()
        if mode != 'control':
            self.event = 'LiDAR restored' if phase == 'end' else 'LiDAR fault'

    def health(self, msg):
        self.valid = msg.data

    def motion(self, msg):
        self.moving = abs(msg.linear.x) + abs(msg.angular.z) > .001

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

        if self.event:
            state = 'Driving' if self.moving else ('Ready' if self.valid else 'Guard stop')
            color = '#64f4c2' if self.valid else '#ffb16c'
            draw.rounded_rectangle((370, 633, 782, 692), radius=8, fill='#0e2033')
            draw.text((576, 662), self.event + '   /   ' + state, anchor='mm',
                      fill=color, font=self.font)


class SurveyView:
    """Two live views, using the same world scale on both sides."""
    def __init__(self, node):
        from nav_msgs.msg import OccupancyGrid
        self.grid = None
        self.font = ImageFont.truetype('DejaVuSans-Bold.ttf', 22)
        node.create_subscription(OccupancyGrid, '/map', self.update, 1)

    def update(self, msg):
        from PIL import Image
        info = msg.info
        pixels = bytes(95 if v < 0 else 232 if v == 0 else 12 for v in msg.data)
        patch = Image.frombytes('L', (info.width, info.height), pixels)
        view = Image.new('L', (340, 300), 95)
        origin = info.origin.position
        view.paste(patch.transpose(Image.Transpose.FLIP_TOP_BOTTOM),
                   (round((origin.x-4+8.5)*20), round((7.5-origin.y)*20)-info.height))
        self.grid = view.resize((544, 480), Image.Resampling.NEAREST)

    def draw(self, image):
        from PIL import Image
        scale = image.width / (2 * math.tan(FOV/2) * 16)
        w, h = round(8.5*scale), round(7.5*scale)
        live = image.crop((576-w, 360-h, 576+w, 360+h)).resize((544, 480))
        draw = ImageDraw.Draw(image)
        draw.rectangle((0, 0, 1152, 720), fill='#0e2033')
        image.paste(live, (22, 112))
        if self.grid:
            image.paste(self.grid, (586, 112))
        for x, text, color in [(22, 'GAZEBO   /   Survey', 'white'),
                               (586, 'SLAM TOOLBOX   /   Live map', '#55e7ff')]:
            draw.text((x, 57), text, fill=color, font=self.font)
        for x, color, label in [(586, 232, 'Free'), (750, 12, 'Occupied'), (948, 95, 'Unknown')]:
            draw.rectangle((x, 633, x+22, 655), fill=(color,)*3)
            draw.text((x+32, 630), label, fill='white', font=self.font)
