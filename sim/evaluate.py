"""Read-only scoring. World poses never enter the action or localization code."""
import json
import math
from pathlib import Path

from nav_msgs.msg import Odometry
from rclpy.time import Time
from shapely.geometry import Polygon, box
from shapely.ops import unary_union


class Evaluation:
    def __init__(self, node, fault=None):
        self.fault = None
        if fault:
            from fault_score import FaultScore
            self.fault = FaultScore(node, fault)
        bounds = json.loads(Path('/tmp/geometry.json').read_text())
        self.obstacles = unary_union([box(*b) for b in bounds])
        self.samples = []
        node.create_subscription(Odometry, '/truth', self.record, 100)

    def record(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.samples.append((Time.from_msg(msg.header.stamp).nanoseconds*1e-9, p.x, p.y, yaw))

    def score(self, robot, task, xy, outcome, duration, blocked):
        # Score the entire motion and 1.5 s settling interval. These are
        # the chassis and two wheel projections from courier.xacro.
        clearance, distance, contacts, touching = math.inf, 0., 0, False
        if not self.samples or robot.now()-self.samples[-1][0] > .15:
            raise RuntimeError('missing or stale world pose at end of test')
        if self.samples[-1][0]-self.samples[0][0] < duration+1.2:
            raise RuntimeError('world pose history does not cover the motion and settling period')
        previous = self.samples[0]
        gap = 0.
        for sample in self.samples:
            t, x, y, a = sample
            if not all(map(math.isfinite, sample)) or t < previous[0]:
                raise RuntimeError('invalid or out-of-order world pose')
            gap = max(gap, t-previous[0])
            distance += math.dist(previous[1:3], (x, y))
            previous = sample
            c, s = math.cos(a), math.sin(a)
            outline = [(.37,.245),(.1,.245),(.1,.32),(-.1,.32),(-.1,.245),(-.37,.245),
                       (-.37,-.245),(-.1,-.245),(-.1,-.32),(.1,-.32),(.1,-.245),(.37,-.245)]
            body = Polygon([(x+c*u-s*v, y+s*u+c*v) for u, v in outline])
            d = self.obstacles.distance(body)
            clearance = min(clearance, d)
            contacts += int(d == 0 and not touching)
            touching = d == 0
        end = previous[1:3]
        hold = [m for m in self.samples if m[0] >= previous[0]-1]
        drift = max(math.dist(end, m[1:3]) for m in hold)
        estimate = robot.tf.lookup_transform('map', 'base_link', Time()).transform.translation
        localization = math.dist((estimate.x, estimate.y), end)
        error = math.dist(end, xy)
        excursion = max(abs(m[2]) for m in self.samples)
        expected = {'cancel': 'canceled', 'unreachable': 'failed'}.get(task, 'arrived')
        if self.fault and self.fault.mode == 'permanent':
            expected = 'timeout'
        passed = (outcome == expected and gap < .15 and len(hold) >= 20 and drift < .01
                  and clearance > .02 and localization < .18
                  and (expected != 'arrived' or error < .20)
                  and (task != 'unreachable' or distance < .05)
                  and (task != 'cancel' or .15 < distance < 3)
                  and (expected != 'arrived' or task != 'deliver' or excursion > (2.8 if blocked else .8)))
        values = dict(task=task, blocked=blocked, result=outcome, passed=passed, seconds=duration,
                      distance_m=distance, error_m=error, clearance_m=clearance, collisions=contacts,
                      localization_m=localization, recovery_actions=robot.recoveries,
                      drift_m=drift, lateral_m=excursion, max_gap_s=gap)
        if self.fault:
            ok, metrics = self.fault.measure(self.samples)
            passed &= ok
            passed &= robot.restarts == int(self.fault.mode not in ('permanent', 'control'))
            values.update(metrics, fault=self.fault.mode, restarts=robot.restarts, passed=passed)
        print('RESULT', json.dumps({k: round(v, 6) if isinstance(v, float) else v
                                    for k, v in values.items()}), flush=True)
        return passed
