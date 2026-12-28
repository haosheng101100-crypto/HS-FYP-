import subprocess
from pathlib import Path
import unittest

ROOT=Path(__file__).resolve().parents[1]


class GuidedProfilePairing(unittest.TestCase):
    def profile(self,name):
        return subprocess.run(['bash','-c','source "$1"; stage12_guided_profile "$2"',
                               'test',str(ROOT/'scripts/guided_profile.sh'),name],capture_output=True,text=True)

    def test_original_and_repair_profiles_keep_their_fcu_speed_limits(self):
        for kind in ['sitl','repair']:
            for speed,expected in [(2,'guided_limits_pva_2ms_pos22.parm'),(4,'guided_limits_pva_4ms_pos26_yaw150.parm')]:
                with self.subTest(kind=kind,speed=speed):
                    result=self.profile(f'/config/super_planner_{kind}_{speed}ms.yaml')
                    self.assertEqual(result.returncode,0,result.stderr)
                    self.assertEqual(result.stdout.strip(),expected)

    def test_unrecognized_profile_requires_explicit_fcu_parameters(self):
        result=self.profile('unknown.yaml')
        self.assertNotEqual(result.returncode,0)
        self.assertEqual(result.stdout,'')


if __name__=='__main__':unittest.main()
