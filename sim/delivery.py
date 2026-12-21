"""NavigateToPose client. Only Nav2 feedback and simulation time drive decisions."""
import argparse
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String, Bool
from tf2_ros import Buffer, TransformListener

PADS = {'deliver': (5.7, 0.), 'pickup': (-4., 0.), 'intermediate': (-2., 0.),
        'unreachable': (0., 0.), 'cancel': (5.7, 0.)}


class Courier:
    def __init__(self, node):
        self.node = node
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
        self.status = node.create_publisher(String, 'delivery_status', 1)
        self.handle = None
        self.valid = False
        self.health_at = 0.
        node.create_subscription(Bool, '/scan_valid', self.health, 1)

    def health(self, msg):
        self.valid = msg.data
        self.health_at = time.monotonic()

    def healthy(self):
        return self.valid and time.monotonic() - self.health_at < 1.5

    def ready(self):
        return self.healthy() and self.now() > .1 and self.tf.can_transform(
            'map', 'base_link', self.node.get_clock().now()-rclpy.duration.Duration(seconds=.1))

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def wait(self, ready, seconds=60):
        end = time.monotonic() + seconds
        while not ready():
            if time.monotonic() > end:
                raise TimeoutError('Nav2 response timeout')
            rclpy.spin_once(self.node, timeout_sec=.05)

    def pause(self, seconds):
        end = self.now() + seconds
        self.wait(lambda: self.now() >= end)

    def report(self, message):
        print(message, flush=True)
        self.status.publish(String(data=message))

    def feedback(self, update):
        fb = update.feedback
        self.recoveries = max(self.recoveries, fb.number_of_recoveries)
        if self.now() >= self.next_update:
            self.report(f'{self.label}   {fb.distance_remaining:.1f} m remaining')
            self.next_update = self.now() + 1

    def cancel(self):
        if self.handle:
            request = self.handle.cancel_goal_async()
            self.wait(request.done, 10)

    def travel(self, label, xy, timeout):
        self.label = label
        self.recoveries = self.next_update = 0
        start = self.now()
        deadline = time.monotonic() + 3*timeout
        self.restarts = 0
        while True:
            outcome = self.attempt(xy, start, timeout, deadline)
            if outcome != 'sensor hold':
                break
            self.report('Waiting for LiDAR and localization')
            if self.restarts:
                outcome = 'failed'
                break
            while not self.ready():
                if self.now()-start >= timeout or time.monotonic() >= deadline:
                    outcome = 'timeout'
                    break
                rclpy.spin_once(self.node, timeout_sec=.05)
            if self.now()-start >= timeout or time.monotonic() >= deadline:
                outcome = 'timeout'
            if outcome == 'timeout':
                break
            self.restarts += 1
        self.report(f'{label}   {outcome}')
        return outcome, self.now()-start

    def attempt(self, xy, start, timeout, deadline):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = xy
        goal.pose.pose.orientation.w = 1.
        self.report(f'{self.label}   goal {xy}')
        request = self.client.send_goal_async(goal, feedback_callback=self.feedback)
        self.wait(request.done)
        self.handle = request.result()
        if not self.handle.accepted:
            raise RuntimeError('Nav2 rejected goal')
        result = self.handle.get_result_async()
        reason = None
        while not result.done():
            rclpy.spin_once(self.node, timeout_sec=.05)
            elapsed = self.now() - start
            if elapsed >= timeout or time.monotonic() > deadline:
                reason = 'timeout'
            elif not self.healthy():
                reason = 'sensor hold'
            elif self.label == 'cancel' and elapsed >= 2:
                reason = 'cancel'
            if reason:
                self.cancel()
                self.wait(result.done, 10)
                break
        self.handle = None
        status = result.result().status
        outcome = {GoalStatus.STATUS_SUCCEEDED: 'arrived', GoalStatus.STATUS_ABORTED: 'failed',
                   GoalStatus.STATUS_CANCELED: 'canceled'}.get(status, 'unknown')
        if reason == 'timeout':
            outcome = 'timeout'
        if reason == 'sensor hold' and outcome == 'canceled':
            return reason
        return outcome


def run():
    parser = argparse.ArgumentParser()
    parser.add_argument('tasks', nargs='+', choices=list(PADS)+['custom'])
    parser.add_argument('--fault')
    parser.add_argument('--evaluate', action='store_true')
    parser.add_argument('--blocked', action='store_true')
    parser.add_argument('--goal', type=float, nargs=2)
    parser.add_argument('--timeout', type=float, default=100.)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('timeout must be positive and finite')
    if 'custom' in args.tasks and not args.goal:
        parser.error('custom requires --goal X Y')
    # Keep ROS alive long enough to cancel an active action on Ctrl-C.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('delivery', parameter_overrides=[Parameter('use_sim_time', value=True)])
    robot = Courier(node)
    if args.evaluate:
        from evaluate import Evaluation
        scoring = Evaluation(node, args.fault)
    try:
        robot.wait(lambda: robot.client.server_is_ready() and
                   robot.ready())
        robot.pause(2.)
        for task in args.tasks:
            xy = tuple(args.goal) if task == 'custom' else PADS[task]
            if args.evaluate:
                scoring.samples.clear()
            outcome, duration = robot.travel(task, xy, args.timeout)
            print('duration', duration, 'recoveries', robot.recoveries)
            robot.pause(1.5)
            if args.evaluate and not scoring.score(robot, task, xy, outcome, duration, args.blocked):
                return 1
            if args.fault == 'permanent' and outcome == 'timeout':
                continue
            if outcome != {'unreachable': 'failed', 'cancel': 'canceled'}.get(task, 'arrived'):
                return 1
        return 0
    except KeyboardInterrupt:
        robot.cancel()
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(run())
