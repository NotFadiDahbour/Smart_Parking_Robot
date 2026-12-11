import math
import unittest
from test_planner import Grid
from config import LAYOUT
from navigation import Mission
from odometry import Odometry
from safety import unsafe
from lidar_processing import ScanMap


class MissionChecks(unittest.TestCase):
    def test_lost_scan_cuts_motors(self):
        mission=Mission(LAYOUT['start'])
        for tick in range(80):
            speeds=mission.step(tick*.016,.016,[0.,0.])
        self.assertEqual((mission.state,mission.reason,speeds),('FAILED','STALE_LIDAR',(0.,0.)))

    def test_invalid_encoder(self):
        mission=Mission(LAYOUT['start'])
        self.assertEqual(mission.step(1,.016,[math.nan,0]),(0,0))
        self.assertEqual(mission.reason,'ENCODER_FAULT')

    def test_unavailable_bay_stays_stopped(self):
        mission=Mission(LAYOUT['start'],'P02')
        self.assertEqual(mission.step(.6,.016,[0,0],[]),(0,0))
        self.assertEqual(mission.reason,'TARGET_UNAVAILABLE')

    def test_static_never_erased(self):
        grid=Grid()
        mapper=ScanMap(grid)
        floorplan=grid.static.copy()
        for t in (1.,1.128,1.256,18.):
            mapper.observe(t,[],(-4.68,0,0))
        self.assertEqual(grid.blocked,floorplan)
        self.assertNotIn(grid.cell((5.2,0)),grid.dynamic)
        self.assertFalse(grid.free(grid.cell((5.2,0))))

    def test_pivot_uses_side_returns_beyond_front_sector(self):
        self.assertTrue(unsafe([(0,.32)],math.inf,0,.5))

    def test_known_initial_yaw(self):
        o=Odometry((2,3,math.pi/2));o.update((4,4),.1)
        x,y,_=o.update((5,5),.1)
        self.assertAlmostEqual(x,2);self.assertAlmostEqual(y,3.095)
