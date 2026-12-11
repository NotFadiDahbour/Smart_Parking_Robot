import sys, unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'controllers/parking_controller'))
from occupancy_grid import Grid
from astar import search
from parking_manager import select
from config import LAYOUT

class Planner(unittest.TestCase):
    def setUp(self):
        self.g=Grid(dict(origin=[0,0],size=[7,7],resolution=1,obstacles=[]),padding=-1)

    def test_empty(self):
        self.assertEqual(len(search(self.g,(0,0),(6,6))),7)

    def test_wall_detour(self):
        self.g.blocked={(3,y) for y in range(6)}
        self.assertIn((3,6),search(self.g,(1,1),(5,1)))

    def test_no_path(self):
        self.g.blocked={(3,y) for y in range(7)}
        self.assertFalse(search(self.g,(1,1),(5,1)))

    def test_blocked_goal_and_bounds(self):
        self.g.blocked.add((5,5))
        for g in [(5,5),(-1,1),(7,4)]:
            self.assertFalse(search(self.g,(1,1),g))

    def test_corner(self):
        self.g.blocked={(1,0),(0,1)}
        self.assertFalse(search(self.g,(0,0),(1,1)))
        self.assertFalse(self.g.clear((.5,.5),(1.5,1.5)))

    def test_world_grid(self):
        for c in [(0,0),(3,5),(6,6)]: self.assertEqual(self.g.cell(self.g.world(c)),c)

    def test_real_map_and_update(self):
        g=Grid(); start=LAYOUT['start'][:2]
        for name in ['P03','P05','P07']:
            selected,path=select(g,start,name)
            self.assertEqual(selected,name)
            self.assertTrue(g.valid_path(path))
        _,path=select(g,start,'P03',shortcut=True)
        cell=g.cell((-.8,.55)); g.update([cell])
        self.assertFalse(g.free((cell[0]+3,cell[1])))
        self.assertFalse(g.valid_path(path))
        _,new=select(g,start,'P03',shortcut=True)
        self.assertTrue(g.valid_path(new))
        g.update([]); self.assertEqual(g.blocked,g.static)

    def test_occupied(self):
        g=Grid()
        self.assertIsNone(select(g,(-4.68,0),'P01')[0])
        self.assertIn(select(g,(-4.68,0),'P01',True)[0],['P03','P05','P07'])
