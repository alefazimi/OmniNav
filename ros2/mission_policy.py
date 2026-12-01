"""Mission decisions on estimated data. No ROS, simulator, or implicit clock."""
import math
from dataclasses import dataclass

from path_tracker import compute_tracking_sample


STALE = 'waiting/stopped: stale odometry, depth, map or SLAM'
ARRIVED = 'goal reached'


def stop_reason(now, started, saving, done, have_inputs, odom, depth, slam, grid):
    if saving:
        return 'saving map: execution stopped'
    if done:
        return ARRIVED
    if now - started > 1800:
        return 'task timeout'
    if not have_inputs or now-odom > .5 or now-depth > .7 or now-slam > 3 or now-grid > 5:
        return STALE
    return None


def at_target(x, y, target):
    return math.hypot(x-target[0], y-target[1]) < .30


@dataclass
class Progress:
    """Detect localization jumps and stalls from estimated map-frame positions."""
    last_pose: tuple = None
    anchor: tuple = None
    moved_at: float = 0.0

    def jumped(self, pose):
        previous, self.last_pose = self.last_pose, pose
        return previous is not None and math.dist(previous, pose) > .4

    def stalled(self, now, pose, following):
        if self.anchor is None or math.dist(pose, self.anchor) > .2:
            self.anchor, self.moved_at = pose, now
        elif following and now-self.moved_at > 12:
            self.moved_at = now
            return True
        return False


@dataclass
class PlanCycle:
    """Only the outstanding request may complete or release the planner slot."""
    generation: int = 0
    pending: bool = False
    requested: float = 0.0
    received: float = 0.0

    def invalidate(self):
        self.generation += 1
        self.pending = False
        self.received = 0.0

    def begin(self, now):
        self.generation += 1
        self.pending = True
        self.requested = now
        return self.generation

    def owns(self, token):
        return self.pending and self.generation == token

    def finish(self, token):
        if not self.owns(token):
            return False
        self.pending = False
        return True

    def expired(self, now):
        return self.pending and now-self.requested > 5

    def action(self, now, has_path, planner_ready):
        if not self.pending and now-self.received > 1.5 and now-self.requested > 1 and planner_ready:
            return 'request'
        if self.pending or not has_path or now-self.received > 2.5:
            return 'wait'
        return 'track'


def tracking_decision(points, x, y, yaw, speed, traversable):
    sample = compute_tracking_sample(points, x, y, yaw, speed)
    if not sample.valid:
        return None, 'stopped: invalid tracking inputs'
    c, s = math.cos(yaw), math.sin(yaw)
    vx, vy, _ = sample.velocity
    if not traversable([(x, y), (x+(c*vx-s*vy)*2, y+(s*vx+c*vy)*2)]):
        return None, 'stopped: lookahead crosses unknown or inflated obstacle'
    return sample, 'following known-free global path'