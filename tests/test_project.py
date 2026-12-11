"""Detect drift between the authored world and its navigation map."""
from pathlib import Path
import re
import unittest
from test_planner import LAYOUT
from navigation import Mission
from config import ROOT, TRACK, RADIUS


class ProjectChecks(unittest.TestCase):
    def test_bay_data_matches_world(self):
        world=(ROOT/'worlds/smart_parking.wbt').read_text()
        cars=re.findall(r'ParkedCar \{\s+translation ([^\n]+).*?name "car (P\d\d)"',world,re.S)
        self.assertEqual(len(cars),5)
        self.assertEqual({n for _,n in cars},{n for n,b in LAYOUT['bays'].items() if b['occupied']})
        for xyz,name in cars:
            x,y,_=map(float,xyz.split())
            obstacle=next(o for o in LAYOUT['obstacles'] if o['name']=='car '+name)
            self.assertEqual((x,y),(obstacle['x'],obstacle['y']))

    def test_calibration_matches_joints(self):
        robot=(ROOT/'protos/ParkingRobot.proto').read_text()
        anchors=re.findall(r'HingeJointParameters \{ axis 0 1 0 anchor 0 ([-.\d]+) ([.\d]+)',robot)
        self.assertEqual([(float(y),float(z)) for y,z in anchors],[(TRACK/2,RADIUS),(-TRACK/2,RADIUS)])
        self.assertIn('field SFFloat treadContactWidth 0.010',robot)

    def test_all_model_links_resolve(self):
        files=[*ROOT.glob('worlds/*.wbt'),*ROOT.glob('protos/*.proto')]
        for path in files:
            text=path.read_text()
            self.assertTrue(text.startswith('#VRML_SIM R2027a utf8'))
            for link in re.findall(r'(?:EXTERNPROTO\s+|url\s*\[\s*)"([^"]+)"',text):
                self.assertTrue((path.parent/link).is_file(),link)

    def test_fresh_controller_repeats_initial_pose(self):
        for _ in range(2):
            mission=Mission(LAYOUT['start'])
            mission.step(.016,.016,(7.,8.),[])
            self.assertEqual(mission.odom.pose,tuple(LAYOUT['start']))
            self.assertEqual(mission.replans,0)
