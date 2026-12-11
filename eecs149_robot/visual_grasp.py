"""Local visual base alignment and simulation-only pickup sequencing.

Lift/tilt/gripper provide no wrist yaw. The base aligns the parallel jaws.
No hardware I/O; calibrated cube observations and fresh base odometry required.
Only a clear local approach is handled, not obstacle avoidance/navigation.
"""
from dataclasses import dataclass
import math
from .model import Pose, Twist
from .motion import wrap
from .grasp_alignment import AlignmentConfig, AlignmentStep, segment_distance


def face_error(a,b):
    return (a-b+math.pi/4)%(math.pi/2)-math.pi/4


def grasp_errors(pose,cube,reach):
    dx=cube.x-pose.x-reach*math.cos(pose.theta)
    dy=cube.y-pose.y-reach*math.sin(pose.theta)
    return math.hypot(dx,dy),abs(face_error(pose.theta,cube.yaw))


class VisualGraspAligner:
    """Feedback to a face-normal pregrasp pose using differential-drive motion."""
    def __init__(self,color,config,directed=False):
        self.color,self.cfg=color,config
        self.directed=directed
        self.anchor=None
        self.heading=None
        self.settled=None
        self.last_time=None

    def stop(self,reason):
        self.anchor=self.heading=self.settled=None
        return AlignmentStep(Twist(0,0),'WAITING',False,reason)

    def update(self,pose,cube,now):
        c=self.cfg
        if not all(math.isfinite(v) for v in (pose.x,pose.y,pose.theta,now)):
            return self.stop('Invalid pose or time')
        if self.last_time is not None and now<self.last_time:
            self.last_time=now
            return self.stop('Clock moved backwards')
        self.last_time=now
        if cube is None or cube.color!=self.color:
            return self.stop('Requested cube is not visible')
        if (not all(math.isfinite(v) for v in vars(cube).values() if isinstance(v,(int,float)))
                or cube.side_m<=0 or not 0<=now-cube.observed_at<=c.observation_timeout_s):
            return self.stop('Invalid or stale cube observation')
        radius=cube.side_m/math.sqrt(2)+c.base_radius_m+c.clearance_m
        if c.grasp_reach_m-c.position_tolerance_m<=radius:
            return self.stop('Arm reach conflicts with base footprint')
        if math.hypot(pose.x-cube.x,pose.y-cube.y)<=radius:
            return self.stop('Base too close to cube')
        if self.anchor is None:
            self.anchor=cube
            self.heading=cube.yaw if self.directed else min((wrap(cube.yaw+i*math.pi/2) for i in range(4)),
                             key=lambda h:abs(wrap(h-math.atan2(cube.y-pose.y,cube.x-pose.x))))
        elif (math.hypot(cube.x-self.anchor.x,cube.y-self.anchor.y)>.015
              or abs(wrap(cube.yaw-self.anchor.yaw) if self.directed else face_error(cube.yaw,self.anchor.yaw))>math.radians(4)
              or abs(cube.side_m-self.anchor.side_m)>.003):
            return self.stop('Cube moved; re-acquire before approaching')
        # Recompute the goal from current visual feedback, maintaining the chosen face.
        heading=cube.yaw if self.directed else self.heading+face_error(cube.yaw,self.heading)
        gx=cube.x-c.grasp_reach_m*math.cos(heading)
        gy=cube.y-c.grasp_reach_m*math.sin(heading)
        dx,dy=gx-pose.x,gy-pose.y
        rho=math.hypot(dx,dy)
        point_error,angle_error=grasp_errors(pose,cube,c.grasp_reach_m)
        if self.directed:angle_error=abs(wrap(pose.theta-cube.yaw))
        if point_error<=c.position_tolerance_m and angle_error<=c.heading_tolerance_rad:
            if self.settled is None:self.settled=now
            ready=now-self.settled>=c.settle_s
            return AlignmentStep(Twist(0,0),'READY' if ready else 'SETTLING',ready)
        self.settled=None
        if rho<c.position_tolerance_m:
            v=0
            omega=2.5*wrap(heading-pose.theta)
            phase='SQUARE_JAWS'
        else:
            if segment_distance((cube.x,cube.y),(pose.x,pose.y),(gx,gy))<=radius:
                return self.stop('No clear local approach')
            bearing=math.atan2(dy,dx)
            alpha=wrap(bearing-pose.theta)
            if abs(alpha)>math.pi/2:
                # A small overshoot is corrected in reverse, still facing the cube.
                alpha=wrap(alpha+math.pi)
                direction=-1
                beta=wrap(heading-bearing-math.pi)
            else:
                direction=1
                beta=wrap(heading-bearing)
            v=direction*min(c.max_linear_m_s,.8*rho)*max(0,math.cos(alpha))
            omega=3*alpha-beta
            phase='ALIGN_BASE'
        return AlignmentStep(Twist(v,max(-c.max_angular_rad_s,min(c.max_angular_rad_s,omega))),phase)


@dataclass(frozen=True)
class PickupStep:
    phase:str
    lift_m:float
    jaw_gap_m:float
    attached:bool=False


class SimulatedPickup:
    """Kinematic arm sequence; not a servo driver or physical grasp model.

Fresh stable alignment gates lowering and closing. Vision is required until
closure finishes. Once attached, lifting no longer expects an unobstructed cube.
"""
    def __init__(self,side_m):
        self.side=side_m
        self.phase='WAIT_ALIGNMENT'
        self.started=0.

    def update(self,alignment,now):
        if self.phase not in ('LIFT','DONE'):
            if not alignment.ready or alignment.command!=Twist(0,0):
                self.phase='WAIT_ALIGNMENT'
                return PickupStep(self.phase,.08,.08)
        if self.phase=='WAIT_ALIGNMENT':
            self.phase,self.started='LOWER',now
        elapsed=now-self.started
        if self.phase=='LOWER':
            if elapsed<.6:return PickupStep(self.phase,.08*(1-elapsed/.6),.08)
            self.phase,self.started='CLOSE',now
            elapsed=0
        if self.phase=='CLOSE':
            if elapsed<.5:return PickupStep(self.phase,0,.08-(.08-self.side)*elapsed/.5)
            self.phase,self.started='LIFT',now
            elapsed=0
        if self.phase=='LIFT':
            if elapsed<.8:return PickupStep(self.phase,.08*elapsed/.8,self.side,True)
            self.phase='DONE'
        return PickupStep('DONE',.08,self.side,True)
