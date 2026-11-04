"""Image-only regressions for generated-layout identity and blank rejection."""
import unittest
import cv2
import numpy as np
from charuco_reference_detection import detect_measured_board


class LayoutTests(unittest.TestCase):
    def generated(self,size,rotate=False):
        ar=cv2.aruco;square=.167/7
        board=ar.CharucoBoard(size,square,square*.7,ar.getPredefinedDictionary(ar.DICT_4X4_1000))
        image=board.generateImage((size[0]*50,size[1]*50),marginSize=0,borderBits=1)
        if rotate:image=cv2.rotate(image,cv2.ROTATE_90_CLOCKWISE)
        canvas=np.full((480,640),255,np.uint8);h,w=image.shape
        canvas[50:50+h,100:100+w]=image
        points,grid,info=detect_measured_board(canvas,square)
        self.assertTrue(info['passed']);self.assertEqual(info['generated_board_squares'],list(size))
        self.assertGreaterEqual(len(points),20)
        # Independently known raster boundary coordinates, not detector output.
        expected=grid*50+[99.5,49.5]
        self.assertLess(float(np.max(np.linalg.norm(points-expected,axis=1))),.25)
        self.assertFalse(info['manual_pixel_seed'])

    def test_generated_landscape_rotated_to_portrait(self):self.generated((7,5),True)
    def test_generated_portrait_identity(self):self.generated((5,7))
    def test_uniform_image_rejected(self):
        points,grid,info=detect_measured_board(np.full((480,640),128,np.uint8),.167/7)
        self.assertIsNone(points);self.assertIsNone(grid);self.assertFalse(info['passed'])


if __name__=='__main__':unittest.main(verbosity=2)
