import copy
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from make_small_square_world import build_small_square
from make_validation_worlds import avoidance_geometry,render_world
from score_sitl import World,clearance_samples


class SmallSquareWorldTest(unittest.TestCase):
    def test_fixed_small_square_preserves_physical_profiles_and_has_obstructed_feasible_legs(self):
        template=yaml.safe_load((ROOT/'sim/worlds/forest_hex20_dense.yaml').read_text())
        original=copy.deepcopy(template)
        world=build_small_square(template)
        self.assertEqual(template,original)
        self.assertEqual(len(world['pillars']),18)
        self.assertEqual(world['mission']['corners'],[[6.,0.,2.],[6.,6.,2.],[0.,6.,2.],[0.,0.,2.]])
        for source,pillar in zip(template['pillars'],world['pillars']):
            self.assertEqual(source['segments'],pillar['segments'])
            self.assertEqual(source['yaw_deg'],pillar['yaw_deg'])
        geometry=avoidance_geometry(world,dense_clearance=.35)
        self.assertTrue(geometry['route_connected'])
        self.assertEqual(geometry['local_disconnected_legs'],[])
        with tempfile.TemporaryDirectory() as temp:
            path=Path(temp)/'world.yaml';path.write_text(render_world(world))
            physical=World.load(str(path))
            blocked=np.array([[3,0,2],[6,3,2],[3,6,2],[0,3,2]])
            trunk,_=clearance_samples(blocked,physical,.225)
            self.assertTrue(np.all(trunk<0),'each nominal direct leg must meet a real pillar')
            corners=np.array(world['mission']['corners'])
            trunk,walls=clearance_samples(corners,physical,.225)
            self.assertTrue(np.all(np.minimum(trunk,walls)>.5))


if __name__=='__main__':unittest.main()
