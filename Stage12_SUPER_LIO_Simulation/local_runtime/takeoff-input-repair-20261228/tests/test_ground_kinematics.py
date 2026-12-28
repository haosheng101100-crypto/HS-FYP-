from pathlib import Path
import sys
import unittest
import shutil

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from check_ground_kinematics import liftoff_consistency
from check_sitl_ground_contact import check


class LiftoffKinematics(unittest.TestCase):
    def samples(self,clamp):
        rows=[];z=.1;v=0.;dt=1/1200
        for i in range(1800):
            if i>200:
                v+=2*dt;z+=v*dt
                if clamp and z<=.101:z=.1
            rows.append(dict(t_us=i*dt*1e6,pd=-z,vd=-v))
        return rows

    def test_detects_old_one_millimetre_clamp_stiction(self):
        result=liftoff_consistency(self.samples(True))
        self.assertFalse(result['ok']);self.assertGreater(result['hidden_upward_travel_m'],.2)

    def test_consistent_liftoff_has_no_hidden_rise(self):
        result=liftoff_consistency(self.samples(False))
        self.assertTrue(result['ok']);self.assertEqual(result['clamped_rising_samples'],0)


@unittest.skipUnless((Path(__file__).resolve().parents[1]/'.build/ardupilot/.git').exists()
                     and shutil.which('g++'), 'needs pinned SITL checkout and native C++ compiler')
class ProductionContactPredicate(unittest.TestCase):
    def test_old_actual_contact_code_fails_liftoff_and_boundary_checks(self):
        result=check(Path(__file__).resolve().parents[1]/'.build/ardupilot',False)
        self.assertEqual(result.returncode,1,result.stdout+result.stderr)
        self.assertIn('checks=45 failures=27',result.stdout)

    def test_patched_actual_contact_code_passes_contact_and_no_movement_checks(self):
        result=check(Path(__file__).resolve().parents[1]/'.build/ardupilot',True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertIn('checks=45 failures=0',result.stdout)


if __name__=='__main__':unittest.main()
