"""Check termination persistence without starting ROS or a flight."""
import json
import pathlib
import subprocess
import sys
import tempfile
import unittest


class CampaignStopTest(unittest.TestCase):
    def test_sigterm_persists_stopped_state(self):
        code = '''
import os,signal,sys
from pathlib import Path
sys.dont_write_bytecode=True
sys.path.insert(0,'/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
import stage12_campaign as campaign
campaign.WORK=Path(sys.argv[1])
campaign.prepare_map=lambda: None
def interrupted_case(*args,**kwargs):
    os.kill(os.getpid(),signal.SIGTERM)
campaign.run_case=interrupted_case
sys.argv=['stage12_campaign.py']
raise SystemExit(campaign.main())
'''
        with tempfile.TemporaryDirectory() as directory:
            run = subprocess.run([sys.executable, '-c', code, directory],
                                 capture_output=True, text=True, timeout=10)
            progress = list(pathlib.Path(directory).glob('stage12_campaigns/*/progress.json'))
            self.assertEqual(run.returncode, 1, run.stdout + run.stderr)
            self.assertEqual(len(progress), 1)
            state = json.loads(progress[0].read_text())['state']
            self.assertTrue(state.startswith('停止：'), state)
            self.assertIn('SIGTERM', state)


if __name__ == '__main__':
    unittest.main()
