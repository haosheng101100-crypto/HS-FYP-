from pathlib import Path
from dataclasses import replace
import unittest
import numpy as np

from landing.receding_landing import FlightState
from stage7.opportunities import SearchConfig, build_planner, coast, compare, read_paths
from stage7.scenarios import forecast_case


class PreparationTests(unittest.TestCase):
    def setUp(self):
        self.planner, self.design, self.geometry = build_planner(Path.cwd())

    def test_horizontal_acceleration_preparation_preserves_pva(self):
        state = FlightState(10., (0., 0., 2.), (.2, .1, 0.), (.1, -.03, 0.))
        plan = coast(state, .3, self.planner)
        self.assertIsNotNone(plan)
        for elapsed in (0., .15, .3):
            row = plan.at(elapsed)
            np.testing.assert_allclose(row["position"], np.array(state.position)
                                       + elapsed*np.array(state.velocity)
                                       + .5*elapsed**2*np.array(state.acceleration), atol=1e-11)
            np.testing.assert_allclose(row["velocity"], np.array(state.velocity)
                                       + elapsed*np.array(state.acceleration), atol=1e-11)
            np.testing.assert_allclose(row["acceleration"], state.acceleration, atol=1e-10)

    def test_preparation_rejects_speed_limit_crossing(self):
        cap = self.planner.limits.speed
        state = FlightState(10., (0., 0., 2.), (cap-.01, 0., 0.), (.1, 0., 0.))
        self.assertIsNone(coast(state, .3, self.planner))

    def test_preparation_rejects_acceleration_limit(self):
        state = FlightState(10., (0., 0., 2.), (.2, 0., 0.),
                            (self.planner.limits.acceleration+.01, 0., 0.))
        self.assertIsNone(coast(state, .3, self.planner))

    def test_horizontal_acceleration_is_propagated_to_descent_solver(self):
        packet, nominal, state = forecast_case(self.planner, self.geometry)
        state = FlightState(state.stamp, state.position, state.velocity, (.02, 0., 0.))
        row = compare(self.planner, self.design, self.geometry, packet, nominal,
                      state, (.15,), (.8,))["candidates"][0]
        self.assertNotEqual(row["status"], "PREPARATION_ENTRY_UNSUPPORTED")
        self.assertAlmostEqual(row["state_at_descent"]["velocity"][0], state.velocity[0]+.003)
        np.testing.assert_allclose(row["state_at_descent"]["acceleration"], [.02, 0., 0.])

    def test_deck_cache_respects_height_and_dimensions(self):
        packet, nominal, state = forecast_case(self.planner, self.geometry)
        paths, error = read_paths(packet, state.stamp, self.geometry, SearchConfig())
        self.assertIsNone(error)
        first = list(paths.decks(state.stamp+.5, nominal))
        self.assertEqual(first, list(paths.decks(state.stamp+.5, nominal)))
        changed = replace(nominal, position=(*nominal.position[:2], nominal.position[2]+.1),
                          half_extents=(.5, .6))
        second = list(paths.decks(state.stamp+.5, changed))
        self.assertAlmostEqual(second[0][1].motion.pose.position_world_m[2], nominal.position[2]+.1)
        self.assertEqual(second[0][1].half_extents_m, (.5, .6))

    def test_new_packet_has_independent_deck_cache(self):
        packet, nominal, state = forecast_case(self.planner, self.geometry)
        original, _ = read_paths(packet, state.stamp, self.geometry, SearchConfig())
        first = dict(original.decks(state.stamp+.5, nominal))
        for row in packet["models"][0]["trajectories"][0]["states"]:
            row[1] += .02
        updated, _ = read_paths(packet, state.stamp, self.geometry, SearchConfig())
        second = dict(updated.decks(state.stamp+.5, nominal))
        self.assertAlmostEqual(second["CV:0"].motion.pose.position_world_m[1]
                               - first["CV:0"].motion.pose.position_world_m[1], .02)


if __name__ == "__main__":
    unittest.main()
