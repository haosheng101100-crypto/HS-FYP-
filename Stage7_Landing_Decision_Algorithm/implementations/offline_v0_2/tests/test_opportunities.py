from pathlib import Path
import unittest

from landing.receding_landing import FlightState
from stage7.opportunities import build_planner, compare
from stage7.scenarios import forecast_case, temporary_speed_disagreement


class OpportunityTests(unittest.TestCase):
    def setUp(self):
        self.planner, self.design, self.geometry = build_planner(Path.cwd())
        self.packet, self.nominal, self.state = forecast_case(self.planner, self.geometry)

    def compare(self, waits=(0.0, 0.15), descents=(0.8,), packet=None, state=None):
        return compare(self.planner, self.design, self.geometry, self.packet if packet is None else packet,
                       self.nominal, self.state if state is None else state, waits, descents)

    def test_preparation_end_state_is_the_descent_start(self):
        result = self.compare()
        immediate, delayed = result["candidates"]
        self.assertEqual(immediate["state_at_descent"]["stamp"], self.state.stamp)
        self.assertAlmostEqual(delayed["state_at_descent"]["stamp"], self.state.stamp + .15)
        self.assertAlmostEqual(delayed["state_at_descent"]["position"][0],
                               self.state.position[0] + .15 * self.state.velocity[0])
        for actual, expected in zip(delayed["state_at_descent"]["velocity"], self.state.velocity):
            self.assertAlmostEqual(actual, expected)
        self.assertAlmostEqual(delayed["contact_at_s"], self.state.stamp + .95)
        self.assertTrue(delayed["nominal_join_pva_matches"])

    def test_missing_prediction_branch_cannot_enter_ranking(self):
        self.packet["models"][0]["trajectories"].pop()
        result = self.compare()
        self.assertIsNone(result["selected"])
        self.assertEqual({item["status"] for item in result["candidates"]}, {"FORECAST_INCOMPLETE"})

    def test_late_candidate_cannot_renew_the_original_forecast(self):
        result = self.compare(waits=(1.5,), descents=(.65,))
        self.assertIsNone(result["selected"])
        self.assertEqual(result["candidates"][0]["status"], "FORECAST_WINDOW_EXCEEDED")

    def test_level_preparation_requires_compatible_initial_state(self):
        state = FlightState(self.state.stamp, self.state.position, self.state.velocity, (0., 0., .02))
        result = self.compare(waits=(.15,), state=state)
        self.assertEqual(result["candidates"][0]["status"], "PREPARATION_ENTRY_UNSUPPORTED")

    def test_one_incompatible_branch_rejects_the_common_reference(self):
        case = self.compare(waits=(0.,))["candidates"][0]
        self.assertTrue(case["nominal_audit_passed"])
        path = self.packet["models"][-1]["trajectories"][-1]
        for row in path["states"]:
            row[1] += .5
        result = self.compare(waits=(0.,))
        candidate = result["candidates"][0]
        self.assertTrue(candidate["nominal_audit_passed"])
        self.assertEqual(candidate["status"], "SAMPLED_CONTACT_REJECTED")
        self.assertEqual(candidate["audit"]["sample_count"], 48)
        self.assertIn("footprint", candidate["audit"]["failures"])
        self.assertIsNone(result["selected"])

    def test_wait_is_selected_when_an_early_branch_exceeds_speed_limit(self):
        temporary_speed_disagreement(self.packet)
        result = self.compare(descents=(.85,))
        immediate, delayed = result["candidates"]
        self.assertIn("tangential_speed", immediate["audit"]["failures"])
        self.assertEqual(delayed["status"], "SCREENED_FEASIBLE")
        self.assertEqual(result["recommendation"], "PREPARE_THEN_DESCEND")
        self.assertFalse(result["runtime_authorized"])

    def test_old_packet_with_same_elapsed_grid_does_not_extend_validity(self):
        self.packet["latest_observation_stamp"] -= .12
        result = self.compare()
        self.assertEqual({item["status"] for item in result["candidates"]}, {"FORECAST_STALE"})

    def test_unknown_forecast_timestamp_rejected(self):
        self.packet["models"][0]["state_time"] += .01
        result = self.compare()
        self.assertIsNone(result["selected"])
        self.assertEqual(result["candidates"][0]["status"], "FORECAST_CLOCK_MISMATCH")


if __name__ == "__main__":
    unittest.main()
