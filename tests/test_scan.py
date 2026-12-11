from test_planner import unittest
import math
from lidar_processing import local_hits,to_world,ScanMap
from occupancy_grid import Grid
from safety import clearance,unsafe

class ScanTests(unittest.TestCase):
    def test_offsets_invalid_self(self):
        hits=local_hits([(1,0,0),(math.inf,0,0),(math.nan,0,0),(.1,0,0)])
        self.assertEqual(len(hits),1)
        self.assertAlmostEqual(hits[0][0],.928)
        x,y=to_world(hits[0],(3,2,math.pi/2));self.assertAlmostEqual(x,3);self.assertAlmostEqual(y,2.928)

    def test_confirmation_ttl(self):
        grid=Grid(); layer=ScanMap(grid);pose=(-3,0,0)
        layer.observe(1,[(1,0,0)],pose);self.assertFalse(grid.dynamic)
        layer.observe(1.128,[(1,0,0)],pose);self.assertTrue(grid.dynamic)
        layer.observe(18,[],pose);self.assertEqual(grid.blocked,grid.static)

    def test_stop_margin_and_side(self):
        hits=[(.43,.01),(0,1)]
        self.assertTrue(unsafe(hits,clearance(hits),.25,0))
        self.assertFalse(unsafe([(1,1)],math.inf,.25,0))
        self.assertTrue(unsafe([(0,.39)],math.inf,0,.7))
