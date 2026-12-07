"""Different FOV cameras need intrinsics, not image-size scaling."""
import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from sitl_depth_distance import map_pixel


class ProjectionTest(unittest.TestCase):
    def test_colocated_cameras_preserve_ray(self):
        rgb = [1397.22359,0,960,0,1397.22353,540,0,0,1]
        dep = [432.49604,0,320,0,432.49604,240,0,0,1]
        self.assertEqual(map_pixel(960,540,rgb,dep),(320,240))
        u,v = map_pixel(1500,800,rgb,dep)
        self.assertAlmostEqual((u-320)/dep[0],(1500-960)/rgb[0])
        self.assertAlmostEqual((v-240)/dep[4],(800-540)/rgb[4])
        self.assertGreater(abs(u-1500/3),10)


if __name__=='__main__':
    unittest.main()
