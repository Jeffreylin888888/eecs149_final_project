"""Camera pixels -> face detection -> calibrated pose -> motion -> gated pickup."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
import unittest
from eecs149_robot.vision_simulation import run_pickup, simulated_camera, render_camera
from eecs149_robot.model import Pose

class VisionPickup(unittest.TestCase):
    def test_rgb_and_offset_cases(self):
        for color,yaw,offset,heading in [('red',25,.035,18),('green',-20,.035,18),
            ('blue',40,.035,18),('red',0,-.025,-12),('green',15,.02,5)]:
            with self.subTest(color=color,yaw=yaw,offset=offset):
                report=run_pickup(color,yaw,offset,heading,noise=1)
                self.assertTrue(report['success'])
                self.assertLess(report['closure']['center_error_mm'],6)
                self.assertLess(report['closure']['face_error_deg'],2)
                self.assertTrue(report['closure']['base_stopped'])
                phases=[r['pickup']['phase'] for r in report['trace']]
                self.assertLess(phases.index('LOWER'),phases.index('CLOSE'))
                self.assertLess(phases.index('CLOSE'),phases.index('LIFT'))
                self.assertEqual(report['final_lift_mm'],80)
    def test_camera_occlusion_prevents_pick(self):
        report=run_pickup(occlude=True)
        self.assertFalse(report['success'])
        self.assertTrue(report['vision_loss_seen'])
        self.assertIsNone(report['closure'])
    def test_uncalibrated_face_rejected(self):
        camera=simulated_camera()
        face={'color':'red','edge_support':[1]*4,'face_corners_px':[[10,10],[600,10],[600,450],[10,450]]}
        with self.assertRaises(ValueError):camera.observation(face,Pose(0,0,0),.045,0)

if __name__=='__main__':unittest.main()
