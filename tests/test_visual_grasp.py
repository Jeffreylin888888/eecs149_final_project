import math
import unittest
from eecs149_robot.visual_grasp import VisualGraspAligner, SimulatedPickup
from eecs149_robot.grasp_alignment import AlignmentConfig, AlignmentStep, CubeObservation
from eecs149_robot.model import Pose,Twist,Request
from eecs149_robot.simulator import RobotSimulator, sample_world, SafetyError

class VisualGraspGuards(unittest.TestCase):
    def setUp(self):
        self.cfg=AlignmentConfig(.2,.06)
        self.ctl=VisualGraspAligner('red',self.cfg)
        self.pose=Pose(0,0,0)
    def test_bad_observations_stop(self):
        for cube in (None,CubeObservation('blue',.4,0,0,.045,1),
                     CubeObservation('red',.4,0,0,.045,0),
                     CubeObservation('red',float('nan'),0,0,.045,1)):
            step=self.ctl.update(self.pose,cube,1)
            self.assertFalse(step.ready);self.assertEqual(step.command,Twist(0,0))
    def test_moved_cube_stops(self):
        self.ctl.update(self.pose,CubeObservation('red',.4,0,0,.045,0),0)
        step=self.ctl.update(self.pose,CubeObservation('red',.45,0,0,.045,.1),.1)
        self.assertEqual(step.command,Twist(0,0));self.assertFalse(step.ready)
    def test_pick_requires_stable_alignment_and_stopped_base(self):
        arm=SimulatedPickup(.045)
        for step in (AlignmentStep(Twist(0,0),'SETTLING'),AlignmentStep(Twist(.01,0),'READY',True)):
            self.assertEqual(arm.update(step,0).phase,'WAIT_ALIGNMENT')
        ready=AlignmentStep(Twist(0,0),'READY',True)
        self.assertEqual(arm.update(ready,1).phase,'LOWER')
        self.assertEqual(arm.update(ready,1.7).phase,'CLOSE')
        lost=AlignmentStep(Twist(0,0),'WAITING')
        self.assertEqual(arm.update(lost,1.8).phase,'WAIT_ALIGNMENT')
        self.assertEqual(arm.update(lost,2).jaw_gap_m,.08)
    def test_existing_simulator_blocks_unauthorized_pick(self):
        sim=RobotSimulator(sample_world(),before_pick=lambda item:False)
        with self.assertRaises(SafetyError):sim.execute(Request('r','medicine','alice',1))
        self.assertIsNone(sim.held)
        self.assertEqual(sim.arm.driver.history,[])

    def test_existing_simulator_blocks_unverified_drop(self):
        sim=RobotSimulator(sample_world(),before_drop=lambda item,recipient:False)
        with self.assertRaises(SafetyError):sim.execute(Request('r','medicine','alice',1))
        self.assertEqual(sim.held,'medicine')
        self.assertEqual(sim.completed,[])
        self.assertEqual(len(sim.arm.driver.history),3)

if __name__=='__main__':unittest.main()
