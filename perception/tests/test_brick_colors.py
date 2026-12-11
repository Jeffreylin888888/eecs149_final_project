import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import tempfile
import unittest
import cv2
import numpy as np
from brick_colors import BrickColorModel, teaching_pixels
from perception import find_bricks

class BrickFilters(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.model = BrickColorModel(str(Path(self.tmp.name) / 'colors.json'))
    def tearDown(self):
        self.tmp.cleanup()
    def detect(self, image):
        return find_bricks(image, self.model, 100)[0]
    def test_rgb_rotated_bricks(self):
        for angle in (0, 20, 45, 70):
            image = np.full((480,640,3), 180, np.uint8)
            for x, bgr in [(100,(20,20,220)),(300,(20,180,20)),(500,(220,40,20))]:
                points = cv2.boxPoints(((x,240),(65,55),angle)).astype(np.int32)
                cv2.fillConvexPoly(image, points, bgr)
            self.assertEqual(sorted(b['color'] for b in self.detect(image)), ['blue','green','red'])
    def test_neutral_skin_and_brown(self):
        for bgr in ((180,190,210),(120,150,190),(70,110,150),(220,220,220),(20,20,20)):
            image=np.full((480,640,3),bgr,np.uint8)
            self.assertEqual(self.detect(image), [])
    def test_non_brick_shapes(self):
        image=np.full((480,640,3),180,np.uint8)
        cv2.circle(image,(100,150),40,(20,20,220),-1)
        cv2.rectangle(image,(250,100),(400,112),(20,180,20),-1)
        cv2.rectangle(image,(0,250),(100,350),(220,20,20),-1)
        self.assertEqual(self.detect(image), [])
    def test_teaching_rejects_background_and_wrong_color(self):
        for bgr in ((180,190,210),(120,150,190),(20,180,20)):
            with self.assertRaises(ValueError):
                teaching_pixels(np.full((80,80,3),bgr,np.uint8),'red')
        mixed=np.full((80,80,3),(20,20,220),np.uint8)
        mixed[:30]=180
        with self.assertRaises(ValueError): teaching_pixels(mixed,'red')
    def test_teaching_retains_all_three_colors(self):
        for name,bgr in [('red',(20,20,220)),('green',(20,180,20)),('blue',(220,40,20))]:
            self.model.add(name, teaching_pixels(np.full((80,80,3),bgr,np.uint8),name),replace=True)
        self.test_rgb_rotated_bricks()

class CubeGeometry(BrickFilters):
    def test_face_corners_and_angle(self):
        from cube_faces import find_cube_faces
        for angle in (-30, 0, 20, 40):
            image=np.full((480,640,3),180,np.uint8)
            corners=cv2.boxPoints(((320,240),(90,90),angle))
            cv2.fillConvexPoly(image,corners.astype(np.int32),(20,20,220))
            found=find_cube_faces(image,self.model)
            self.assertEqual(len(found),1)
            actual=np.array(found[0]['face_corners_px'])
            self.assertLess(max(min(np.linalg.norm(p-actual,axis=1)) for p in corners),4)
            difference=(found[0]['angle_deg']-angle+45)%90-45
            self.assertLess(abs(difference),2)
            self.assertFalse(found[0]['robot_pose_valid'])
    def test_geometry_rejects_circle_and_clipped_face(self):
        from cube_faces import find_cube_faces
        image=np.full((480,640,3),180,np.uint8)
        cv2.circle(image,(200,200),50,(20,20,220),-1)
        cv2.rectangle(image,(0,300),(100,400),(20,180,20),-1)
        self.assertEqual(find_cube_faces(image,self.model),[])

if __name__ == '__main__': unittest.main()
