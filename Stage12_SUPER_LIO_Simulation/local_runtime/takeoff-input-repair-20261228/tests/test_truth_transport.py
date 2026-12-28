"""Truth ROS transport cannot inherit the sensor's independent mode switch."""
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'sim/src'))


class TruthTransportTest(unittest.TestCase):
    def module(self):
        import truth_transport
        return truth_transport

    def test_default_truth_only_uses_loopback_async_before_ros_init(self):
        module=self.module()
        initial=dict(STAGE12_SENSOR_TRANSPORT='builtin',ROS_LOCALHOST_ONLY='1',KEEP_ME='value')
        with patch.dict(os.environ,initial,clear=True):
            config=module.configure_truth_transport()
            self.assertEqual(config['mode'],'udp_loopback')
            self.assertEqual(os.environ['STAGE12_SENSOR_TRANSPORT'],'builtin')
            self.assertEqual(os.environ['RMW_FASTRTPS_PUBLICATION_MODE'],'ASYNCHRONOUS')
            self.assertEqual(os.environ['ROS_LOCALHOST_ONLY'],'0')
            self.assertEqual(os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'],'SYSTEM_DEFAULT')
            self.assertEqual(os.environ['KEEP_ME'],'value')
            self.assertTrue(Path(config['profile_path']).is_file())

    def test_builtin_rollback_preserves_entire_inherited_environment(self):
        module=self.module()
        initial=dict(STAGE12_TRUTH_TRANSPORT='builtin',ROS_LOCALHOST_ONLY='1',ROS_STATIC_PEERS='192.0.2.1')
        with patch.dict(os.environ,initial,clear=True):
            self.assertEqual(module.configure_truth_transport()['mode'],'builtin')
            self.assertEqual(dict(os.environ),initial)

    def test_invalid_mode_or_publication_mode_is_rejected_before_mutation(self):
        module=self.module()
        for extra in [dict(STAGE12_TRUTH_TRANSPORT='bad'),dict(STAGE12_TRUTH_PUBLICATION_MODE='bad'),dict(ROS_STATIC_PEERS='192.0.2.1')]:
            initial=dict(ROS_LOCALHOST_ONLY='1',**extra)
            with self.subTest(extra=extra),patch.dict(os.environ,initial,clear=True):
                with self.assertRaises(ValueError):module.configure_truth_transport()
                self.assertEqual(dict(os.environ),initial)

    def test_runtime_inspection_labels_truth_mode_even_when_sensor_mode_differs(self):
        module=self.module()
        with patch.dict(os.environ,dict(STAGE12_TRUTH_TRANSPORT='builtin',STAGE12_SENSOR_TRANSPORT='udp_loopback'),clear=True):
            evidence=module.inspect_truth_transport()
        self.assertEqual(evidence['mode'],'builtin')


if __name__=='__main__':unittest.main()
