import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
import math
import unittest
import numpy as np
from eecs149_robot.vision_simulation import sample_world
from eecs149_robot.tag_delivery import random_stations,run_delivery,footprint_inside

class TaggedDelivery(unittest.TestCase):
    def test_reproducible_collision_free_random_layout(self):
        seed,stations,world=random_stations(sample_world(),149)
        self.assertEqual(stations,random_stations(sample_world(),149)[1])
        self.assertNotEqual(stations,random_stations(sample_world(),23)[1])
        self.assertEqual([s.tag_id for s in stations],[0,1,2,3])
        self.assertEqual(len({s.cell for s in stations}),4)
        for s in stations:
            self.assertTrue(world.free(s.cell))
            self.assertNotIn(s.cell,[world.base,*world.objects.values()])
            self.assertEqual(world.recipients[s.name],s.cell)
    def test_each_id_aligns_and_releases_inside_zone(self):
        _,stations,_=random_stations(sample_world(),149)
        for s in stations:
            with self.subTest(tag=s.tag_id):
                result=run_delivery(s,stations)
                self.assertTrue(result['success'])
                self.assertIn(s.tag_id,result['seen_ids'])
                self.assertTrue(result['release']['footprint_inside'])
                self.assertTrue(result['release']['base_stopped'])
                self.assertLess(result['release']['facing_error_deg'],3)
    def test_second_random_layout_delivery(self):
        _,stations,_=random_stations(sample_world(),23)
        result=run_delivery(stations[3],stations)
        self.assertTrue(result['success'])
        self.assertTrue(result['release']['footprint_inside'])

    def test_wrong_id_and_lost_tag_block_release(self):
        _,stations,_=random_stations(sample_world(),23)
        for flag in ('occlude','wrong_id'):
            result=run_delivery(stations[0],stations,**{flag:True})
            self.assertFalse(result['success'])
            self.assertIsNone(result['release'])
            self.assertEqual(result['trace'][-1]['command'],{'linear_m_s':0,'angular_rad_s':0})
    def test_whole_footprint_not_just_center(self):
        _,stations,_=random_stations(sample_world(),149);s=stations[0]
        self.assertTrue(footprint_inside(s.zone_center(),s.yaw,.045,s))
        n=np.array([math.cos(s.yaw),math.sin(s.yaw)])
        self.assertFalse(footprint_inside(s.zone_center()+.035*n,s.yaw,.045,s))
        self.assertFalse(footprint_inside(s.zone_center(),s.yaw, .11,s))

if __name__=='__main__':unittest.main()
