from test_planner import unittest
import math
from config import RADIUS,TRACK
from odometry import Odometry,wrap
from path_follower import wheels
from navigation import Mission

class Motion(unittest.TestCase):
    def test_encoder_initialization_reset_straight(self):
        for offset in (0,37):
            o=Odometry((1,2,0))
            self.assertEqual(o.update((offset,offset),.1),(1,2,0))
            p=o.update((offset+1,offset+1),.1)
            self.assertAlmostEqual(p[0],1+RADIUS)
            self.assertEqual(p[1:],(2,0))

    def test_spin_arc_wrap(self):
        o=Odometry((0,0,0));o.update((0,0),.1)
        x,y,a=o.update((-1,1),.1)
        self.assertEqual((x,y),(0,0));self.assertAlmostEqual(a,2*RADIUS/TRACK)
        o=Odometry((0,0,0));o.update((0,0),.1)
        x,y,a=o.update((0,1),.1)
        self.assertAlmostEqual(y,RADIUS/2*math.sin(a/2))
        self.assertAlmostEqual(wrap(2*math.pi+.2),.2)

    def test_motors(self):
        self.assertEqual(wheels(.095,0),(1,1))
        l,r=wheels(.1,.3);self.assertGreater(r,l)
        self.assertLessEqual(max(map(abs,wheels(3,9))),8)

    def test_normal_motion(self):
        m=Mission((-4.68,0,0))
        l=r=0.
        for tick in range(6800):
            t=tick*.016
            vl,vr=m.step(t,.016,(l,r),[] if tick%8==0 else None)
            l+=vl*.016;r+=vr*.016
            if m.state=='PARKED': break
        self.assertEqual(m.state,'PARKED')
        self.assertLess(math.dist(m.odom.pose[:2],(1,2.24)),.05)
