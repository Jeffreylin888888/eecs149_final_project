"""Render the three-DOF arm's simulated base alignment; no hardware connections.

python -m eecs149_robot.alignment_demo --output work/grasp-alignment
Requires the optional vision dependencies for PNG rendering only.
"""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path

from .grasp_alignment import AlignmentConfig, CubeObservation, FaceAligner
from .model import Pose
from .motion import integrate_odometry, wheels_from_twist


def main():
    import cv2
    import numpy as np
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('work/grasp-alignment'))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    cfg = AlignmentConfig(grasp_reach_m=.20, base_radius_m=.06)
    ctl = FaceAligner('red', cfg)
    cube = CubeObservation('red', .8, .3, math.radians(35), .045, 0.)
    pose, trace, pictures = Pose(0., 0., .8), [], []

    def pixel(x, y):
        return round(110 + x * 700), round(490 - y * 700)

    def draw(step):
        canvas = np.full((650, 960, 3), (244, 246, 247), np.uint8)
        def text(value, position, scale=.6, color=(45, 35, 25)):
            cv2.putText(canvas, value, position, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)
        text('EE149 | THREE-DOF ARM: BASE ALIGNMENT SIMULATION', (24, 32), .7)
        text('Known simulated cube pose; no camera or robot hardware connected', (24, 61), .5)
        text('Phase: ' + step.phase, (24, 98), .7)
        for x in np.arange(-.1, 1.11, .1):
            cv2.line(canvas, pixel(x, -.1), pixel(x, .5), (220, 223, 225), 1)
        for y in np.arange(-.1, .51, .1):
            cv2.line(canvas, pixel(-.1, y), pixel(1.1, y), (220, 223, 225), 1)
        path = np.array([pixel(t['pose']['x'], t['pose']['y']) for t in trace], np.int32)
        if len(path) > 1:
            cv2.polylines(canvas, [path], False, (205, 145, 60), 2)
        for goal, label in [(ctl.staging, 'staging'), (ctl.goal, 'base stop')]:
            if goal:
                p = pixel(goal.x, goal.y)
                cv2.circle(canvas, p, 7, (80, 140, 70), 2)
                text(label, (p[0] - 30, p[1] + 24), .45)
        if ctl.goal:
            cv2.line(canvas, pixel(ctl.staging.x, ctl.staging.y), pixel(cube.x, cube.y), (180, 190, 180), 2)
        corners = []
        for dx, dy in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
            a, b = dx * cube.side_m / 2, dy * cube.side_m / 2
            corners.append(pixel(cube.x + a * math.cos(cube.yaw) - b * math.sin(cube.yaw),
                                 cube.y + a * math.sin(cube.yaw) + b * math.cos(cube.yaw)))
        cv2.fillConvexPoly(canvas, np.array(corners, np.int32), (55, 50, 205))
        text('red cube: 35 deg', (pixel(cube.x, cube.y)[0] - 45, pixel(cube.x, cube.y)[1] - 35), .5)
        center = pixel(pose.x, pose.y)
        cv2.circle(canvas, center, round(cfg.base_radius_m * 700), (170, 105, 40), 3)
        reach = (pose.x + cfg.grasp_reach_m * math.cos(pose.theta),
                 pose.y + cfg.grasp_reach_m * math.sin(pose.theta))
        tip = pixel(*reach)
        cv2.arrowedLine(canvas, center, tip, (100, 75, 30), 3, tipLength=.12)
        # Open parallel jaws, with no wrist-yaw actuator. They rotate with the base.
        forward = np.array([math.cos(pose.theta), math.sin(pose.theta)])
        left = np.array([-forward[1], forward[0]])
        for side in (-1, 1):
            jaw = np.array(reach) + left * side * .032
            cv2.line(canvas, pixel(*(jaw - forward * .03)), pixel(*(jaw + forward * .015)), (60, 70, 45), 3)
        text('base', (center[0] - 15, center[1] + 60), .5)
        gap_mm = math.hypot(reach[0] - cube.x, reach[1] - cube.y) * 1000
        face_err = abs((pose.theta - cube.yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4)
        text(f'Grasp-point error: {gap_mm:.1f} mm | face angle error: {math.degrees(face_err):.2f} deg', (24, 586))
        text('READY: base stopped; arm pickup may be simulated next' if step.ready else
             'Base positions the arm; lift / tilt / gripper do not provide wrist yaw.', (24, 620), .55)
        return canvas

    previous = ''
    for tick in range(4000):
        now = tick * .025
        observation = CubeObservation(cube.color, cube.x, cube.y, cube.yaw, cube.side_m, now)
        step = ctl.update(pose, observation, now)
        trace.append({'time_s': now, 'pose': asdict(pose), 'step': asdict(step)})
        if tick % 32 == 0 or step.phase != previous or step.ready:
            filename = f'frame-{len(pictures):03d}.png'
            if not cv2.imwrite(str(args.output / filename), draw(step)):
                raise RuntimeError('Failed to write demo frame')
            pictures.append(filename)
        previous = step.phase
        if step.ready:
            break
        if step.phase == 'WAITING':
            raise RuntimeError(step.reason)
        left_speed, right_speed = wheels_from_twist(step.command, .14)
        pose = integrate_odometry(pose, left_speed * .025, right_speed * .025, .14)
    if not step.ready:
        raise RuntimeError('Simulated alignment did not converge')
    grasp_x = pose.x + cfg.grasp_reach_m * math.cos(pose.theta)
    grasp_y = pose.y + cfg.grasp_reach_m * math.sin(pose.theta)
    error = math.hypot(grasp_x - cube.x, grasp_y - cube.y)
    face_error = abs((pose.theta - cube.yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4)
    if error > .012 or face_error > cfg.heading_tolerance_rad:
        raise RuntimeError('Independent final grasp geometry check failed')
    report = {'simulation_only': True, 'camera_detection_used': False,
              'arm_dof': ['lift', 'tilt', 'gripper'], 'config': asdict(cfg),
              'cube': asdict(cube), 'ready': step.ready, 'final_pose': asdict(pose),
              'grasp_point_error_mm': error * 1000,
              'face_angle_error_deg': math.degrees(face_error),
              'phases': list(dict.fromkeys(t['step']['phase'] for t in trace)),
              'frames': pictures, 'trace': trace}
    (args.output / 'results.json').write_text(json.dumps(report, indent=2) + '\n')
    print(f'PASS: face aligned; grasp-point error {error * 1000:.2f} mm; '
          f'angle error {math.degrees(face_error):.3f} deg; wheels commanded stopped.')
    print('SIMULATION ONLY: assumed 20 cm reach and 6 cm base radius; no arm motion or physical grasp tested.')
    print(f'Frames and trace: {args.output.resolve()}')


if __name__ == '__main__':
    main()
