from pathlib import Path
import unittest

from stage7.opportunities import build_planner, compare
from stage7.scenarios import forecast_case, temporary_speed_disagreement


class RefinementTests(unittest.TestCase):
    def setUp(self):
        self.planner, self.design, self.geometry = build_planner(Path.cwd())
        self.packet, self.nominal, self.state = forecast_case(self.planner, self.geometry)

    def compare(self, *, refine):
        return compare(self.planner, self.design, self.geometry, self.packet,
                       self.nominal, self.state, (0.,), (.85,), refine=refine)

    def test_common_contact_velocity_can_rescue_early_candidate(self):
        temporary_speed_disagreement(self.packet)
        original = self.compare(refine=False)["candidates"][0]
        self.assertIn("tangential_speed", original["audit"]["failures"])
        result = self.compare(refine=True)
        selected = result["selected"]
        self.assertIsNotNone(selected, result["candidates"][0].get("refinement"))
        self.assertEqual(selected["status"], "SCREENED_FEASIBLE")
        self.assertEqual(selected["audit"]["sample_count"], 48)
        self.assertGreater(selected["refinement"]["terminal_velocity_world_m_s"][0], .25)
        self.assertFalse(result["runtime_authorized"])

    def test_nonoverlapping_deck_footprints_remain_rejected(self):
        branch = self.packet["models"][-1]["trajectories"][-1]
        for row in branch["states"]:
            row[1] += .5
        result = self.compare(refine=True)
        self.assertIsNone(result["selected"])
        row = result["candidates"][0]
        self.assertNotIn("score", row)
        self.assertEqual(row["refinement"]["status"], "CONSTRAINED_PLAN_INFEASIBLE")


if __name__ == "__main__":
    unittest.main()
