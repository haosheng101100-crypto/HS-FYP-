import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'sim/src'));sys.path.insert(0,str(ROOT/'bridge_nodes'))
import lidar_imu as sim


class SensorPublicationModeTest(unittest.TestCase):
    def test_explicit_sensor_mode_reaches_ros_environment_and_invalid_mode_is_rejected(self):
        with patch.dict(os.environ,{'STAGE12_SENSOR_PUBLICATION_MODE':'ASYNCHRONOUS',
                                     'RMW_FASTRTPS_PUBLICATION_MODE':'SYNCHRONOUS'}):
            sim.configure_publication_mode()
            self.assertEqual(os.environ['RMW_FASTRTPS_PUBLICATION_MODE'],'ASYNCHRONOUS')
            os.environ['STAGE12_SENSOR_PUBLICATION_MODE']='invalid'
            with self.assertRaises(ValueError):sim.configure_publication_mode()

    def test_default_sensor_mode_overrides_inherited_sync_in_sensor_process(self):
        with patch.dict(os.environ,{'RMW_FASTRTPS_PUBLICATION_MODE':'SYNCHRONOUS'}):
            os.environ.pop('STAGE12_SENSOR_PUBLICATION_MODE',None)
            sim.configure_publication_mode()
            self.assertEqual(os.environ['RMW_FASTRTPS_PUBLICATION_MODE'],'ASYNCHRONOUS')


if __name__=='__main__':unittest.main()
