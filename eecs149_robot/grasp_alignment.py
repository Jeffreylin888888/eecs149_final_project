"""Simulation-only cube-face alignment for a lift/tilt/gripper arm without wrist yaw.

Consumes a calibrated planar cube pose, not an image-space rectangle angle. It
returns bounded differential-drive commands and a readiness flag, never servo
commands. Assumes an obstacle-free staging area; checks clearance from the target
cube only. Physical robot dimensions and arm reach must be measured before use.
"""
from dataclasses import dataclass
import math

from .model import Pose, Twist
from .motion import wrap


@dataclass(frozen=True)
class CubeObservation:
    color: str
    x: float
    y: float
    yaw: float  # floor-plane edge direction, radians; a square is equivalent modulo pi/2
    side_m: float
    observed_at: float


@dataclass(frozen=True)
class AlignmentConfig:
    grasp_reach_m: float  # turning-center to cube-center at the measured grasp pose
    base_radius_m: float  # conservative circular footprint
    staging_extra_m: float = 0.18
    clearance_m: float = 0.015
    position_tolerance_m: float = 0.008
    heading_tolerance_rad: float = math.radians(1.5)
    max_linear_m_s: float = 0.06
    max_angular_rad_s: float = 0.6
    observation_timeout_s: float = 0.25
    settle_s: float = 0.30

    def __post_init__(self):
        if any(not math.isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('All alignment dimensions, limits and times must be positive and finite')


@dataclass(frozen=True)
class AlignmentStep:
    command: Twist
    phase: str
    ready: bool = False
    reason: str = ''


def segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 == 0 else max(0., min(1.,
        ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length2))
    return math.hypot(point[0] - start[0] - t * dx, point[1] - start[1] - t * dy)


class FaceAligner:
    """Move to a staging point, face the cube, approach straight, then stop and settle."""

    def __init__(self, color: str, config: AlignmentConfig):
        self.color, self.cfg = color, config
        self.reset()

    def reset(self):
        self.phase = 'WAITING'
        self.goal = self.staging = self.cube = None
        self.settled_since = None
        self.last_time = None

    def stop(self, reason):
        self.reset()
        return AlignmentStep(Twist(0., 0.), 'WAITING', reason=reason)

    def turn(self, error):
        limit = self.cfg.max_angular_rad_s
        return max(-limit, min(limit, 2.5 * error))

    def plan(self, pose, cube):
        c = self.cfg
        radius = cube.side_m / math.sqrt(2) + c.base_radius_m + c.clearance_m
        if c.grasp_reach_m - c.position_tolerance_m <= radius:
            return False
        candidates = []
        for i in range(4):
            # Each cube edge also defines a possible inward face normal after a quarter-turn.
            heading = wrap(cube.yaw + i * math.pi / 2)
            nx, ny = math.cos(heading), math.sin(heading)
            reach = c.grasp_reach_m
            goal = Pose(cube.x - reach * nx, cube.y - reach * ny, heading)
            stage = Pose(cube.x - (reach + c.staging_extra_m) * nx,
                         cube.y - (reach + c.staging_extra_m) * ny, heading)
            if segment_distance((cube.x, cube.y), (pose.x, pose.y), (stage.x, stage.y)) <= radius:
                continue
            cost = math.hypot(stage.x - pose.x, stage.y - pose.y)
            candidates.append((cost, goal, stage))
        if not candidates:
            return False
        _, self.goal, self.staging = min(candidates, key=lambda item: item[0])
        self.cube, self.phase = cube, 'STAGING'
        return True

    def update(self, pose: Pose, cube: CubeObservation | None, now: float) -> AlignmentStep:
        c = self.cfg
        if not all(math.isfinite(v) for v in (pose.x, pose.y, pose.theta, now)):
            return self.stop('Invalid robot pose or time')
        if self.last_time is not None and now < self.last_time:
            return self.stop('Clock moved backwards')
        self.last_time = now
        if cube is None or cube.color != self.color:
            return self.stop('Requested brick is not visible')
        if (not all(math.isfinite(v) for v in (cube.x, cube.y, cube.yaw, cube.side_m, cube.observed_at))
                or cube.side_m <= 0 or not 0 <= now - cube.observed_at <= c.observation_timeout_s):
            return self.stop('Invalid or stale brick observation')
        if self.cube:
            yaw_change = abs((cube.yaw - self.cube.yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4)
            if (math.hypot(cube.x - self.cube.x, cube.y - self.cube.y) > .015
                    or yaw_change > math.radians(3) or abs(cube.side_m - self.cube.side_m) > .003):
                return self.stop('Brick moved; stop before replanning')
        if self.goal is None and not self.plan(pose, cube):
            return self.stop('No clear approach, or grasp reach conflicts with base footprint')
        radius = cube.side_m / math.sqrt(2) + c.base_radius_m + c.clearance_m
        if math.hypot(pose.x - cube.x, pose.y - cube.y) <= radius:
            return self.stop('Base is too close to the cube')

        if self.phase == 'STAGING':
            dx, dy = self.staging.x - pose.x, self.staging.y - pose.y
            distance = math.hypot(dx, dy)
            if distance > c.position_tolerance_m / 2:
                if segment_distance((cube.x, cube.y), (pose.x, pose.y),
                                    (self.staging.x, self.staging.y)) <= radius:
                    return self.stop('Staging path no longer clears the cube')
                error = wrap(math.atan2(dy, dx) - pose.theta)
                speed = min(c.max_linear_m_s, distance * .8) if abs(error) < .08 else 0.
                return AlignmentStep(Twist(speed, self.turn(error)), 'STAGING')
            self.phase = 'FACE'

        error = wrap(self.goal.theta - pose.theta)
        if self.phase == 'FACE':
            if abs(error) > c.heading_tolerance_rad / 3:
                return AlignmentStep(Twist(0., self.turn(error)), 'FACE')
            self.phase = 'APPROACH'

        dx, dy = self.goal.x - pose.x, self.goal.y - pose.y
        nx, ny = math.cos(self.goal.theta), math.sin(self.goal.theta)
        forward, lateral = dx * nx + dy * ny, -dx * ny + dy * nx
        if abs(lateral) > c.position_tolerance_m:
            return self.stop('Lateral alignment lost; reposition before pickup')
        if forward < -c.position_tolerance_m:
            return self.stop('Passed the grasp position')
        if abs(error) > c.heading_tolerance_rad:
            self.phase, self.settled_since = 'FACE', None
            return AlignmentStep(Twist(0., self.turn(error)), 'FACE')
        if math.hypot(dx, dy) > c.position_tolerance_m:
            self.phase, self.settled_since = 'APPROACH', None
            return AlignmentStep(Twist(min(c.max_linear_m_s / 2, max(0., forward * .8)),
                                       self.turn(error)), 'APPROACH')
        self.phase = 'SETTLING'
        if self.settled_since is None:
            self.settled_since = now
        ready = now - self.settled_since >= c.settle_s
        if ready:
            self.phase = 'READY'
        return AlignmentStep(Twist(0., 0.), self.phase, ready=ready)
