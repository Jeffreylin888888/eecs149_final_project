"""Random recipient stations and camera-based, face-on placement in square zones.

Marker IDs are read from rendered pixels. The controller receives a zone pose
estimated from that marker, never the renderer's ground-truth station pose.
"""
from dataclasses import dataclass, asdict, replace
import math
import secrets
import cv2
import numpy as np
from .model import Pose, Twist
from .motion import wrap, integrate_odometry, wheels_from_twist
from .grasp_alignment import AlignmentConfig, CubeObservation
from .visual_grasp import VisualGraspAligner

@dataclass(frozen=True)
class RecipientStation:
    tag_id:int
    name:str
    cell:tuple
    x:float
    y:float
    yaw:float  # outward normal of upright marker
    tag_side_m:float=.15
    tag_center_height_m:float=.09
    zone_side_m:float=.10
    zone_offset_m:float=.14

    def zone_center(self):
        return np.array([self.x,self.y])+self.zone_offset_m*np.array([math.cos(self.yaw),math.sin(self.yaw)])


def random_stations(world,seed=None):
    seed=secrets.randbits(32) if seed is None else seed
    rng=np.random.default_rng(seed)
    free=[(x,y) for y in range(world.height) for x in range(world.width)
          if world.free((x,y)) and (x,y) not in {world.base,*world.objects.values()}]
    if len(free)<4:raise ValueError('Four free recipient cells are required')
    cells=[free[int(i)] for i in rng.choice(len(free),4,replace=False)]
    stations=[RecipientStation(i,name,cell,cell[0]*1.5+float(rng.uniform(-.08,.08)),
        cell[1]*1.5+float(rng.uniform(-.08,.08)),float(rng.uniform(-math.pi,math.pi)))
        for i,(name,cell) in enumerate(zip(('alice','bob','eve','dana'),cells))]
    return seed,stations,replace(world,recipients={s.name:s.cell for s in stations})


def project(points,pose,camera):
    c,s=math.cos(pose.theta),math.sin(pose.theta)
    R=np.array([[c,s,0],[-s,c,0],[0,0,1.]])
    base=(np.asarray(points)-[pose.x,pose.y,0])@R.T
    cam=(base-camera.origin_base_m)@camera.camera_to_base
    if np.any(cam[:,2]<=.01):return None
    pixels=cam@camera.K.T
    return (pixels[:,:2]/pixels[:,2,None]).astype(np.float32)


def zone_corners(station):
    n=np.array([math.cos(station.yaw),math.sin(station.yaw)])
    t=np.array([-n[1],n[0]])
    return np.array([station.zone_center()+station.zone_side_m/2*(a*n+b*t)
                     for a,b in [(-1,-1),(1,-1),(1,1),(-1,1)]])


def render_stations(pose,stations,camera):
    canvas=np.full((480,640,3),155,np.uint8)
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for station in stations:
        if np.dot([pose.x-station.x,pose.y-station.y],[math.cos(station.yaw),math.sin(station.yaw)])<=0:
            continue  # rear of an opaque single-sided board
        zone=zone_corners(station)
        pixels=project(np.column_stack([zone,np.full(4,.001)]),pose,camera)
        if pixels is not None:
            cv2.fillConvexPoly(canvas,pixels.round().astype(np.int32),(170,185,170))
            cv2.polylines(canvas,[pixels.round().astype(np.int32)],True,(70,110,70),2)
        size=240;margin=24
        marker=cv2.aruco.generateImageMarker(dictionary,station.tag_id,size)
        card=cv2.copyMakeBorder(marker,margin,margin,margin,margin,cv2.BORDER_CONSTANT,value=255)
        right=np.array([-math.sin(station.yaw),math.cos(station.yaw),0.])
        center=np.array([station.x,station.y,station.tag_center_height_m])
        half=station.tag_side_m*(size+2*margin)/size/2
        corners=np.array([center+half*(a*right+[0,0,b]) for a,b in [(-1,1),(1,1),(1,-1),(-1,-1)]])
        dest=project(corners,pose,camera)
        if dest is None:continue
        source=np.float32([[0,0],[287,0],[287,287],[0,287]])
        H=cv2.getPerspectiveTransform(source,dest)
        warped=cv2.warpPerspective(card,H,(640,480),flags=cv2.INTER_LINEAR,borderValue=155)
        mask=cv2.warpPerspective(np.full_like(card,255),H,(640,480),flags=cv2.INTER_NEAREST)
        canvas[mask>0]=cv2.cvtColor(warped,cv2.COLOR_GRAY2BGR)[mask>0]
    return cv2.GaussianBlur(canvas,(3,3),.6)  # subpixel/sensor filtering of the rendered card


def observed_zone(detections,station,camera,pose,now):
    from perception import tag_pose
    matches=[corners for tag_id,corners in detections if tag_id==station.tag_id]
    if len(matches)!=1:return None
    corners=matches[0]
    solution=tag_pose(corners,station.tag_side_m*100,camera.K,camera.distortion,
                      camera.camera_to_base.T@np.array([0,0,1.]))
    if solution is None:return None
    R,t=solution
    base=camera.camera_to_base@(t/100)+camera.origin_base_m
    normal=camera.camera_to_base@R[:,2]
    up=camera.camera_to_base@R[:,1]
    if abs(base[2]-station.tag_center_height_m)>.025 or up[2]<.9 or abs(normal[2])>.2:return None
    normal=normal[:2]/np.linalg.norm(normal[:2])
    center=base[:2]+station.zone_offset_m*normal
    c,s=math.cos(pose.theta),math.sin(pose.theta)
    world=np.array([[c,-s],[s,c]])@center+[pose.x,pose.y]
    heading=wrap(math.atan2(-normal[1],-normal[0])+pose.theta)
    return CubeObservation(str(station.tag_id),float(world[0]),float(world[1]),heading,.045,now)


def footprint_inside(center,yaw,side,station,margin=.005):
    # All four brick corners must lie inside the square, with a safety margin.
    c,s=math.cos(yaw),math.sin(yaw)
    square=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])*side/2
    points=square@np.array([[c,s],[-s,c]])+center
    c,s=math.cos(station.yaw),math.sin(station.yaw)
    local=(points-station.zone_center())@np.array([[c,-s],[s,c]])
    return bool(np.max(np.abs(local))<=station.zone_side_m/2-margin)


def run_delivery(station,stations,color='red',capture=None,occlude=False,wrong_id=False):
    from .vision_simulation import simulated_camera,render_camera
    from perception import TagFinder
    camera=simulated_camera();finder=TagFinder()
    n=np.array([math.cos(station.yaw),math.sin(station.yaw)]);t=np.array([-n[1],n[0]])
    heading=wrap(station.yaw+math.pi)
    start=station.zone_center()+.30*n+.025*t
    pose=Pose(*start,heading+math.radians(10))
    cfg=AlignmentConfig(.20,.06,position_tolerance_m=.005,heading_tolerance_rad=math.radians(1.5),settle_s=.4)
    ctl=VisualGraspAligner(str(station.tag_id),cfg,directed=True)
    trace=[];phase='ALIGN_DROP';started=0.;release=None;previous='';seen=set();placed=None
    visible_stations=[replace(s,tag_id=(s.tag_id+1)%4) if s.tag_id==station.tag_id and wrong_id else s for s in stations]
    for tick in range(1600):
        now=tick*.04
        frame=render_stations(pose,visible_stations,camera)
        if occlude and now>=.4:frame[:]=155
        detections=finder.detect(cv2.GaussianBlur(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY),(3,3),1))
        seen.update(i for i,_ in detections)
        observation=observed_zone(detections,station,camera,pose,now)
        step=ctl.update(pose,observation,now)
        if release is None:
            if not step.ready:
                phase='ALIGN_DROP';started=now
            elif phase=='ALIGN_DROP':phase='LOWER';started=now
            elif phase=='LOWER' and now-started>=.6:
                # The release gate uses current measured geometry, ID and fresh alignment.
                est=replace(station,x=observation.x-station.zone_offset_m*math.cos(observation.yaw+math.pi),
                    y=observation.y-station.zone_offset_m*math.sin(observation.yaw+math.pi),yaw=wrap(observation.yaw+math.pi))
                tip=np.array([pose.x,pose.y])+.20*np.array([math.cos(pose.theta),math.sin(pose.theta)])
                if footprint_inside(tip,pose.theta,.045,est) and abs(wrap(pose.theta-observation.yaw))<=cfg.heading_tolerance_rad:
                    # Independent ground truth assertion, not controller input.
                    facing=abs(wrap(pose.theta-heading))
                    if not footprint_inside(tip,pose.theta,.045,station) or facing>math.radians(3) or step.command!=Twist(0,0):
                        raise AssertionError('Release outside permitted zone or not facing recipient')
                    release={'time_s':now,'tag_id':station.tag_id,'center_error_mm':float(np.linalg.norm(tip-station.zone_center())*1000),
                        'facing_error_deg':math.degrees(facing),'footprint_inside':True,'base_stopped':True}
                    placed=tip.copy();phase='RELEASE';started=now
        elif now-started>.6:phase='DONE'
        command=Twist(0,0) if release else step.command
        lift=.08 if phase=='ALIGN_DROP' else (.08*max(0,1-(now-started)/.6) if phase=='LOWER' else 0)
        gap=.045 if release is None else .08
        for tag_id,corners in detections:
            cv2.polylines(frame,[corners.round().astype(np.int32)],True,(0,255,255),2)
            cv2.putText(frame,f'Person {tag_id+1} / ID {tag_id}',tuple(corners[0].astype(int)+[0,-8]),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,200,255),2)
        # Draw the placed cube only after release; the carried arm does not occlude the sensor in this fixture.
        if placed is not None:
            brick=CubeObservation(color,*placed,pose.theta,.045,now)
            frame=render_camera(pose,[brick],camera,background=frame)
        tip=np.array([pose.x,pose.y])+.20*np.array([math.cos(pose.theta),math.sin(pose.theta)])
        row={'time_s':now,'phase':phase,'pose':asdict(pose),'seen_ids':[i for i,_ in detections],
            'command':asdict(command),'ready':step.ready,'gripper_center':tip.tolist(),'lift_m':lift,'jaw_gap_m':gap}
        trace.append(row)
        if capture and (tick%5==0 or phase!=previous or phase=='DONE'):capture(pose,station,frame,row,color)
        previous=phase
        if phase=='DONE':break
        if (occlude or wrong_id) and now>1:
            assert release is None and command==Twist(0,0)
            break
        left,right=wheels_from_twist(command,.14)
        pose=integrate_odometry(pose,left*.04,right*.04,.14)
    if not (occlude or wrong_id) and phase!='DONE':raise AssertionError(f'Delivery failed: ID {station.tag_id}, {trace[-1]}')
    return {'recipient':station.name,'tag_id':station.tag_id,'success':phase=='DONE',
            'release':release,'seen_ids':sorted(seen),'trace':trace}
