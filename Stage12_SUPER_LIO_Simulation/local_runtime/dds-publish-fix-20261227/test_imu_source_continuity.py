from pathlib import Path
import sys
import unittest

ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'sim/src'))
from imu_delivery import ImuDeliveryStats


class SourceContinuityTest(unittest.TestCase):
    def test_missing_source_window_is_detected_even_if_callbacks_are_fast(self):
        stats=ImuDeliveryStats()
        for stamp in [100000,105000,120000,125000]:stats.observe(stamp)
        data=stats.summary()
        self.assertEqual(data['max_source_gap_us'],15000)
        self.assertEqual(data['source_gaps_over_10ms'],1)
        self.assertEqual(data['source_gaps_over_50ms'],0)

    def test_regular_and_backward_source_stamps_do_not_create_missing_window(self):
        stats=ImuDeliveryStats()
        for stamp in [100000,105000,104000,109000]:stats.observe(stamp)
        data=stats.summary()
        self.assertEqual(data['max_source_gap_us'],5000)
        self.assertEqual(data['source_gaps_over_10ms'],0)
        self.assertEqual(data['non_monotonic_source_stamps'],1)


if __name__=='__main__':unittest.main()
