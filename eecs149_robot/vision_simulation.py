"""Pixel-camera pickup extension for the existing RobotSimulator.

Run: python -m eecs149_robot vision-demo --output work/vision-pickup
The existing planner owns grid navigation; each PICK runs continuous visual
alignment and a kinematic arm sequence before allowing the simulator to pick.
Synthetic calibration, ideal odometry, no contact dynamics or hardware I/O.
"""
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import tempfile
import cv2
import numpy as np

# These are the same source modules used by the laptop camera demo.
PERCEPTION = Path(__file__).resolve().parents[1] / 'perception'
if str(PERCEPTION) not in sys.path: sys.path.insert(0,str(PERCEPTION))
from brick_colors import BrickColorModel
from cube_faces import find_cube_faces, draw_cube_faces
from calibrated_cube import CameraCalibration
from .grasp_alignment import AlignmentConfig, CubeObservation
from .model import Pose, Request, Twist
from .motion import integrate_odometry, wheels_from_twist
from .simulator import RobotSimulator, sample_world
from .visual_grasp import VisualGraspAligner, SimulatedPickup, grasp_errors

COLORS={'red':(35,40,225),'green':(40,190,40),'blue':(225,65,30)}


def simulated_camera():
    tilt=math.radians(40)
    # Camera x=right, y=down, z=forward; robot x=forward,y=left,z=up.
    R=np.array([[0,-math.sin(tilt),math.cos(tilt)],[-1,0,0],[0,-math.cos(tilt),-math.sin(tilt)]])
    return CameraCalibration(np.array([[400,0,320],[0,400,240],[0,0,1.]]),np.zeros(5),R,np.array([.02,0,.28]))


def cube_vertices(cube,lift=0):
    local=np.array([[-1,-1,0],[1,-1,0],[1,1,0],[-1,1,0],[-1,-1,2],[1,-1,2],[1,1,2],[-1,1,2]],float)*cube.side_m/2
    c,s=math.cos(cube.yaw),math.sin(cube.yaw)
    local[:,:2]=local[:,:2]@np.array([[c,s],[-s,c]])
    return local+np.array([cube.x,cube.y,lift])


def scene_cubes(target):
    n=np.array([-math.sin(target.yaw),math.cos(target.yaw)])
    others=[c for c in COLORS if c!=target.color]
    return [target]+[CubeObservation(color,target.x+side*.095*n[0],target.y+side*.095*n[1],
        target.yaw+math.radians(side*12),target.side_m,0) for color,side in zip(others,(-1,1))]


def render_camera(pose,cubes,camera,lifts=None,noise=0,background=None):
    canvas=background.copy() if background is not None else np.full((480,640,3),(155,155,155),np.uint8)
    c,s=math.cos(pose.theta),math.sin(pose.theta)
    world_to_base=np.array([[c,s,0],[-s,c,0],[0,0,1.]])
    surfaces=[]
    for cube in cubes:
        pts=(cube_vertices(cube,(lifts or {}).get(cube.color,0))-np.array([pose.x,pose.y,0]))@world_to_base.T
        cam=(pts-camera.origin_base_m)@camera.camera_to_base
        if np.any(cam[:,2]<=.01):continue
        pixels=(cam@camera.K.T);pixels=pixels[:,:2]/pixels[:,2,None]
        for indices,shade in [([0,1,5,4],.35),([1,2,6,5],.45),([2,3,7,6],.40),([3,0,4,7],.3),([4,5,6,7],1.)]:
            surfaces.append((cam[indices,2].mean(),pixels[indices],np.array(COLORS[cube.color])*shade))
    for _,p,color in sorted(surfaces,key=lambda x:-x[0]):
        cv2.fillConvexPoly(canvas,p.round().astype(np.int32),tuple(int(v) for v in color),cv2.LINE_AA)
    if noise:
        canvas=np.clip(canvas.astype(float)+np.random.default_rng(42).normal(0,noise,canvas.shape),0,255).astype(np.uint8)
    return canvas


def run_pickup(color='red',yaw_deg=25,lateral=.035,heading_error_deg=18,noise=0,capture=None,occlude=False):
    cfg=AlignmentConfig(grasp_reach_m=.20,base_radius_m=.06,
        position_tolerance_m=.004,heading_tolerance_rad=math.radians(1),settle_s=.4)
    cube=CubeObservation(color,.38,0,math.radians(yaw_deg),.045,0)
    # Begin a local approach with both lateral and angular error.
    heading=cube.yaw
    pose=Pose(cube.x-.38*math.cos(heading)-lateral*math.sin(heading),
              cube.y-.38*math.sin(heading)+lateral*math.cos(heading),heading+math.radians(heading_error_deg))
    camera=simulated_camera()
    ctl=VisualGraspAligner(color,cfg)
    arm=SimulatedPickup(cube.side_m)
    trace=[];last_phase=None;initial=grasp_errors(pose,cube,cfg.grasp_reach_m)
    attached=False;lift=0.;closed_at=None;loss_seen=False
    with tempfile.TemporaryDirectory() as data:
        model=BrickColorModel(str(Path(data)/'colors.json'))
        for tick in range(1800):
            now=tick*.04
            frame=render_camera(pose,scene_cubes(cube),camera,{color:lift},noise)
            if occlude and now>=.4:frame[:]=155
            faces=find_cube_faces(frame,model)
            candidates=[f for f in faces if f['color']==color]
            observation=None
            if len(candidates)==1:
                try:observation=camera.observation(candidates[0],pose,cube.side_m,now)
                except ValueError:pass
            if not attached:
                alignment=ctl.update(pose,observation,now)
                if observation is None:loss_seen=True
            pickup=arm.update(alignment,now)
            # Independent truth checks judge the controller; truth is never its observation.
            error,angle=grasp_errors(pose,cube,cfg.grasp_reach_m)
            if pickup.phase=='CLOSE' and closed_at is None:
                closed_at={'time_s':now,'center_error_mm':error*1000,'face_error_deg':math.degrees(angle),
                           'base_stopped':alignment.command==Twist(0,0)}
                if error>.006 or angle>math.radians(2) or alignment.command!=Twist(0,0):
                    raise AssertionError('Independent geometry gate: premature jaw closure')
            if pickup.attached:attached=True
            lift=pickup.lift_m if attached else 0.
            phase=pickup.phase if pickup.phase!='WAIT_ALIGNMENT' else alignment.phase
            row={'time_s':round(now,3),'pose':asdict(pose),'alignment':asdict(alignment),
                 'pickup':asdict(pickup),'visible':observation is not None,
                 'center_error_mm':error*1000,'face_error_deg':math.degrees(angle)}
            trace.append(row)
            if capture and (tick%5==0 or phase!=last_phase or phase=='DONE'):
                capture(pose,cube,alignment,pickup,draw_cube_faces(frame.copy(),faces),row,cfg)
            last_phase=phase
            if phase=='DONE':break
            if occlude and now>1:
                assert not attached and closed_at is None and alignment.command==Twist(0,0)
                break
            left,right=wheels_from_twist(alignment.command,.14)
            pose=integrate_odometry(pose,left*.04,right*.04,.14)
        success=arm.phase=='DONE'
        if not occlude and not success:
            raise AssertionError(f'{color} alignment failed: {trace[-1]}')
        return {'color':color,'success':success,'occlusion_test':occlude,'vision_loss_seen':loss_seen,
            'initial_error_mm':initial[0]*1000,'initial_angle_deg':math.degrees(initial[1]),
            'closure':closed_at,'final_lift_mm':lift*1000,'trace':trace,
            'assumptions':{'cube_side_m':cube.side_m,'camera_height_m':.28,'camera_tilt_deg':40,
                           'reach_m':.2,'base_radius_m':.06,'ideal_odometry':True,'contact_physics':False}}


def main(output,seed=None):
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    from .tag_delivery import random_stations, run_delivery, zone_corners
    seed,stations,world=random_stations(sample_world(),seed)
    sim=RobotSimulator(world)
    deliveries=[]
    reports=[];frames=[]
    mapping={'medicine':('red',25),'food':('green',-20),'water':('blue',40)}
    def draw(pose,cube,alignment,pickup,camera,row,cfg):
        canvas=np.full((700,1200,3),(24,30,38),np.uint8)
        def text(s,x,y,size=.55,col=(230,235,240)):
            cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,col,1,cv2.LINE_AA)
        text('EE149 REPOSITORY SIMULATOR | VISION-GATED PICK',24,32,.8)
        text('Existing planner + wheel odometry + real color/face detector + mock arm',24,60)
        text(f'Target: {cube.color.upper()}  |  {pickup.phase if pickup.phase!="WAIT_ALIGNMENT" else alignment.phase}',24,100,.7)
        canvas[130:610,550:1190]=camera
        text('Simulated onboard camera / measured face corners',550,120,.5)
        def px(x,y):return (int(100+x*650),int(330-y*650))
        for x in np.arange(-.1,.51,.1):cv2.line(canvas,px(x,-.24),px(x,.25),(50,58,65),1)
        for y in np.arange(-.2,.26,.1):cv2.line(canvas,px(-.1,y),px(.5,y),(50,58,65),1)
        for item in scene_cubes(cube):
            vertices=cube_vertices(item)[4:,:2]
            cv2.fillConvexPoly(canvas,np.array([px(*p) for p in vertices]),COLORS[item.color])
        center=px(pose.x,pose.y);cv2.circle(canvas,center,39,(210,170,70),2)
        f=np.array([math.cos(pose.theta),math.sin(pose.theta)]);n=np.array([-f[1],f[0]])
        grasp=np.array([pose.x,pose.y])+.2*f
        cv2.arrowedLine(canvas,center,px(*grasp),(230,200,100),2)
        for side in (-1,1):
            jaw=grasp+n*side*pickup.jaw_gap_m/2
            cv2.line(canvas,px(*(jaw-.032*f)),px(*(jaw+.032*f)),(100,240,240),4)
        text('Top view: base supplies position and yaw',24,148,.5)
        text(f'Gripper center error: {row["center_error_mm"]:.1f} mm',24,530)
        text(f'Jaw / cube face error: {row["face_error_deg"]:.2f} deg',24,557)
        text(f'Jaw gap: {pickup.jaw_gap_m*1000:.0f} mm | lift: {pickup.lift_m*1000:.0f} mm',24,584)
        text('PICK BLOCKED' if not alignment.ready else 'ALIGNED + STOPPED',24,618,.7,
             (80,160,255) if not alignment.ready else (130,230,100))
        text(f'Planner cell: {sim.position} | completed deliveries: {len(sim.completed)} | sim time {row["time_s"]:.1f}s',24,651,.5)
        text('Synthetic calibration. Kinematic pickup only; no friction/contact or real arm calibration.',24,680,.5)
        frames.append(canvas)
    def overview():
        canvas=np.full((700,1200,3),(24,30,38),np.uint8)
        def text(s,x,y,size=.6):
            cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,(235,235,235),1,cv2.LINE_AA)
        text('FOUR RANDOM RECIPIENTS | TAG-GATED DELIVERY',24,38,.8)
        text(f'Layout seed: {seed} | completed: {len(sim.completed)}/4',24,76)
        for y in range(world.height):
            for x in range(world.width):
                a=(35+x*80,110+y*80);b=(a[0]+74,a[1]+74)
                cv2.rectangle(canvas,a,b,(65,65,65) if (x,y) in world.blocked else (50,65,50),-1)
        for item,cell in world.objects.items():
            x,y=cell;cv2.circle(canvas,(72+x*80,147+y*80),12,COLORS[mapping[item][0]],-1)
        text('BASE',40,155,.45)
        for station in stations:
            x,y=station.cell;pos=(72+x*80,147+y*80)
            cv2.circle(canvas,pos,24,(0,210,240),2)
            text(str(station.tag_id),pos[0]-6,pos[1]+6,.7)
            n=np.array([math.cos(station.yaw),math.sin(station.yaw)])
            cv2.arrowedLine(canvas,pos,tuple((np.array(pos)+n*30).astype(int)),(0,210,240),1)
            text(f'ID {station.tag_id}: Person {station.tag_id+1} ({station.name})',655,145+station.tag_id*85)
            text(f'Cell {station.cell} | 10 cm square drop zone',655,175+station.tag_id*85,.5)
        text('Random free cells, no overlap with base, cube stations or obstacles.',24,625,.55)
        text('Grid navigation is discrete. Pickup and tag-facing drop use camera feedback.',24,661,.55)
        return canvas
    def draw_drop(pose,station,camera,row,color):
        canvas=np.full((700,1200,3),(24,30,38),np.uint8)
        def text(s,x,y,size=.55,col=(235,235,235)):
            cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,size,col,1,cv2.LINE_AA)
        text(f'DELIVER {color.upper()} | PERSON {station.tag_id+1} / ARUCO ID {station.tag_id}',24,34,.8)
        text(f'Phase: {row["phase"]} | actual detected IDs: {row["seen_ids"]}',24,72,.6)
        n=np.array([math.cos(station.yaw),math.sin(station.yaw)]);t=np.array([-n[1],n[0]])
        def px(p):
            d=np.array(p)-station.zone_center()
            return tuple(np.round([270+650*(d@t),275+650*(d@n)]).astype(int))
        zone=np.array([px(q) for q in zone_corners(station)])
        cv2.fillConvexPoly(canvas,zone,(60,85,60));cv2.polylines(canvas,[zone],True,(90,240,90),2)
        board=np.array([station.x,station.y]);cv2.line(canvas,px(board-t*.09),px(board+t*.09),(0,220,240),4)
        text(f'TAG {station.tag_id}',220,150)
        text('10 cm allowed zone',180,225,.5)
        center=px([pose.x,pose.y]);cv2.circle(canvas,center,39,(210,170,70),2)
        f=np.array([math.cos(pose.theta),math.sin(pose.theta)]);left=np.array([-f[1],f[0]])
        tip=np.array(row['gripper_center'])
        cv2.arrowedLine(canvas,center,px(tip),(230,200,100),2)
        for sign in (-1,1):
            jaw=tip+left*sign*row['jaw_gap_m']/2
            cv2.line(canvas,px(jaw-.032*f),px(jaw+.032*f),(100,240,240),4)
        square=np.array([tip+a*.0225*f+b*.0225*left for a,b in [(-1,-1),(1,-1),(1,1),(-1,1)]])
        cv2.fillConvexPoly(canvas,np.array([px(q) for q in square]),COLORS[color])
        canvas[115:595,550:1190]=camera
        text('Simulated camera: actual ArUco decoding + pose estimation',550,104,.46)
        text(f'Lift: {row["lift_m"]*1000:.0f} mm | jaw gap: {row["jaw_gap_m"]*1000:.0f} mm',24,551)
        text('RELEASE AUTHORIZED' if row['phase'] in ('RELEASE','DONE') else 'RELEASE BLOCKED',24,590,.65,
             (100,240,100) if row['phase'] in ('RELEASE','DONE') else (70,160,250))
        text('Required: correct ID + face tag + stop + whole brick inside square',24,633,.55)
        text(f'Seed {seed} | synthetic calibration and mock placement; no contact physics',24,672,.5)
        frames.append(canvas)
    layout=overview()
    cv2.imwrite(str(output/'layout.png'),layout)
    frames.extend([layout]*15)
    def before_pick(item):
        color,yaw=mapping[item]
        result=run_pickup(color,yaw,capture=draw)
        reports.append(result)
        return result['success']
    def before_drop(item,recipient):
        station=next(s for s in stations if s.name==recipient)
        result=run_delivery(station,stations,mapping[item][0],capture=draw_drop)
        deliveries.append(result)
        return result['success']
    sim.before_pick=before_pick
    sim.before_drop=before_drop
    for item,recipient in [('medicine','alice'),('food','bob'),('water','eve'),('medicine','dana')]:
        sim.execute(Request(item+'-'+recipient,item,recipient,1))
        frames.extend([overview()]*10)
    report={'simulation_only':True,'uses_existing_RobotSimulator':True,'camera_pixels_used':True,
            'completed':sim.completed,'planner_events':sim.trace.events,'runs':reports,
            'seed':seed,'stations':[asdict(s) for s in stations],'deliveries':deliveries}
    (output/'results.json').write_text(json.dumps(report,indent=2))
    cv2.imwrite(str(output/'final.png'),frames[-1])
    # GIF is an optional presentation dependency; PNG + JSON always work.
    try:
        from PIL import Image
        images=[Image.fromarray(cv2.cvtColor(f,cv2.COLOR_BGR2RGB)) for f in frames]
        images[0].save(output/'alignment-pickup.gif',save_all=True,append_images=images[1:],duration=70,loop=0)
    except ImportError:
        for i,f in enumerate(frames):cv2.imwrite(str(output/f'frame-{i:04d}.png'),f)
    print(json.dumps({'completed':sim.completed,'seed':seed,'closure_checks':[r['closure'] for r in reports],
                      'release_checks':[r['release'] for r in deliveries]},indent=2))
