"""Score fault intervals with the guard state and independent world samples."""
import math

from std_msgs.msg import Bool, String


class FaultScore:
    def __init__(self, node, mode):
        self.mode = mode
        self.events = {}
        self.health = []
        self.node = node
        node.create_subscription(String, '/fault_event', self.event, 10)
        node.create_subscription(Bool, '/scan_valid', self.state, 10)

    def event(self, msg):
        name, mode, stamp = msg.data.split()
        self.events[name] = float(stamp)

    def state(self, msg):
        self.health.append((self.node.get_clock().now().nanoseconds*1e-9, msg.data))

    def measure(self, samples):
        if 'start' not in self.events:
            raise RuntimeError('fault did not trigger while moving')
        start = self.events['start']
        end = self.events.get('end', samples[-1][0])
        window = [(t, good) for t, good in self.health if start <= t < end]
        times = [start] + [t for t, _ in window] + [end]
        if len(window) < 10 or any(b-a > .25 for a, b in zip(times, times[1:])):
            raise RuntimeError('missing guard telemetry')
        if self.mode != 'permanent' and not 2.99 <= end-start <= 3.2:
            raise RuntimeError('temporary fault window did not last three simulated seconds')
        if self.mode == 'permanent' and end-start < 5:
            raise RuntimeError('permanent loss was not observed long enough')
        before = [s for s in samples if start-.5 <= s[0] < start]
        if len(before) < 2 or math.dist(before[0][1:3], before[-1][1:3]) < .05:
            raise RuntimeError('robot was not moving before injection')
        consumers = {e.node_name for e in self.node.get_subscriptions_info_by_topic('/checked_scan')}
        if not {'amcl', 'global_costmap', 'local_costmap'} <= consumers:
            raise RuntimeError(f'Nav2 scan connections missing: {consumers}')
        raw = {e.node_name for e in self.node.get_subscriptions_info_by_topic('/raw_scan')}
        if raw != {'lidar_fault'}:
            raise RuntimeError(f'unexpected raw scan subscribers: {raw}')
        trips = [t for t, good in window if not good]
        if self.mode == 'control':
            if 'end' not in self.events:
                raise RuntimeError('control did not complete')
            return not trips, dict(false_stops=len(trips))
        if not trips:
            raise RuntimeError('no guard inhibition observed')
        # First of at least 0.30 s of consecutive world speeds below 1 cm/s.
        motion = [s for s in samples if start <= s[0] < end]
        distance = 0.
        stop = None
        for a, b in zip(motion, motion[1:]):
            step = math.dist(a[1:3], b[1:3])
            distance += step
            if step > .01*(b[0]-a[0]):
                stop = None
            elif stop is None:
                stop = a[0]
        if stop is None or motion[-1][0]-stop < .30:
            raise RuntimeError('no sustained stop before restoration')
        enabled = [t for t, good in self.health if good and t >= end]
        ok = (trips[0]-start < .5 and stop-start < .7 and distance < .35
              and not any(good and trips[0] < t < end-.05 for t, good in window))
        if self.mode == 'permanent':
            ok &= 'end' not in self.events and not enabled
        else:
            ok &= 'end' in self.events and bool(enabled) and enabled[0]-end < .5
        return ok, dict(detection_s=trips[0]-start, stop_s=stop-start,
                        fault_travel_m=distance, restored=bool(enabled))
