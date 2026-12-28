"""Recovery contracts exercise real adapter/policy code without a ROS graph."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bridge_nodes"))
from common.frames import Calib
from planner.cmd_stream import TRAJECTROY_STATUS_ABORT, TRAJECTORY_STATUS_READY, TourPacer
from thin.planner_source_super import apply_super_reference
from thin.recovery_watchdog import RecoveryWatchdog


class NativeRecoveryContract(unittest.TestCase):
    def test_native_abort_cannot_be_wrapped_as_a_ready_mission_sample(self):
        msg = NS(header=NS(stamp=None), trajectory_flag=TRAJECTORY_STATUS_READY, yaw=0.0)
        vector = lambda: NS(x=1.0, y=2.0, z=3.0)
        ref = NS(header=NS(stamp=NS(sec=1, nanosec=0)), position=vector(),
                 velocity=vector(), acceleration=vector(), yaw=0.0,
                 trajectory_flag=TRAJECTROY_STATUS_ABORT)
        result = apply_super_reference(msg, ref, Calib(np.eye(3), np.zeros(3)))
        self.assertEqual(result.trajectory_flag, TRAJECTROY_STATUS_ABORT)


class RecoveryLiveness(unittest.TestCase):
    def test_real_pacer_intentional_fifteen_second_dwell_does_not_abort(self):
        pacer = TourPacer(np.array([[0.,0.,2.],[2.,0.,2.]]),15.,.3,.3,0.,60.,0.,
                          arm_above_m=-float('inf'),entry_hold_s=15.)
        guard = RecoveryWatchdog()
        for now in range(18):
            pacer.step(np.array([0.,0.,2.]),0.,float(now))
            self.assertIsNone(guard.observe(pacer.i_leg,[0.,0.,2.],float(now),dwelling=pacer.dwelling))
        self.assertEqual(pacer.i_leg,1)
        self.assertIsNone(guard.observe(1,[0.,0.,2.],27.9))
        self.assertIsNotNone(guard.observe(1,[0.,0.,2.],28.))

    def test_unsafe_status_aborts_and_cannot_be_cleared_by_later_tracking(self):
        guard = RecoveryWatchdog()
        self.assertIsNotNone(guard.update_status("UNSAFE_STOP"), "unsafe recovery must terminate the mission")
        self.assertIn("UNSAFE_STOP", guard.update_status("TRACKING"))

    def test_fresh_stationary_references_do_not_reset_progress_deadline(self):
        guard = RecoveryWatchdog()
        self.assertIsNone(guard.observe(2, [1.0, 0.0, 2.0], 10.0))
        for i in range(1, 120):
            self.assertIsNone(guard.observe(2, [1.01, 0.0, 2.0], 10.0 + i / 10.0))
        failure = guard.observe(2, [1.01, 0.0, 2.0], 22.0)
        self.assertIsNotNone(failure, "stationary endpoint samples must not refresh progress")
        self.assertIn("no measured progress", failure)

    def test_one_failed_plan_with_safe_incumbent_does_not_abort(self):
        guard = RecoveryWatchdog()
        guard.update_status("TRACKING")
        self.assertIsNone(guard.observe(2, [0.0, 0.0, 2.0], 1.0))
        self.assertIsNone(guard.observe(2, [0.4, 0.0, 2.0], 2.0))
        guard.update_status("HOLDING_REPLAN")
        self.assertIsNone(guard.observe(2, [0.4, 0.0, 2.0], 3.0))
        guard.update_status("TRACKING")
        self.assertIsNone(guard.observe(2, [0.8, 0.0, 2.0], 4.0))

    def test_new_leg_starts_a_fresh_progress_window(self):
        guard = RecoveryWatchdog()
        guard.observe(2, [0.0, 0.0, 2.0], 1.0)
        self.assertIsNone(guard.observe(3, [0.0, 0.0, 2.0], 12.9))
        self.assertIsNone(guard.observe(3, [0.1, 0.0, 2.0], 24.0))


if __name__ == "__main__":
    unittest.main()
