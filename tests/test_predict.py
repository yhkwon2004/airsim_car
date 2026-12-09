import unittest
from math import inf

import numpy as np

from car_lab.predict import Predictor
from car_lab.route import Route
from car_lab.sim import State


class PredictTest(unittest.TestCase):
    def setUp(self):
        self.route = Route()
        self.state = State(30.0, -0.55, -0.58, 0.0, 6.0, 0)
        self.s, _ = self.route.locate(self.state)
        self.predictor = Predictor()

    def obstacle(self, x, ys):
        return np.array([(x, y) for y in ys for _ in range(3)])

    def decide(self):
        return self.predictor.choose(self.route, self.state, self.s, 8.2, 8.2)

    def test_clear_route_keeps_cruise(self):
        self.assertEqual(self.decide().mode, "track")
        self.assertEqual(self.decide().ttc, inf)

    def test_stationary_obstacle_prompts_offset(self):
        self.predictor.observe(self.obstacle(42, [-0.55]), 10**9)
        decision = self.decide()
        self.assertIn(decision.mode, ("avoid_left", "avoid_right"))
        self.assertEqual(decision.moving, 0)
        self.assertLess(decision.ttc, 2)

    def test_blocked_corridor_triggers_full_brake(self):
        self.predictor.observe(self.obstacle(36, np.arange(-3.75, 3.75, 0.5)), 10**9)
        self.assertEqual(self.decide().mode, "emergency_brake")
        self.assertEqual(self.decide().speed, 0)

    def test_closing_obstacle_shortens_predicted_collision_time(self):
        self.predictor.observe(self.obstacle(46.25, [-0.55]), 10**9)
        self.predictor.observe(self.obstacle(44.25, [-0.55]), 1_200_000_000)
        self.predictor.observe(self.obstacle(42.25, [-0.55]), 1_400_000_000)
        moving = self.decide()
        self.predictor.observe(self.obstacle(42.25, [-0.55]), 2_000_000_000)
        static = self.decide()
        self.assertEqual(moving.moving, 1)
        self.assertLess(moving.ttc, static.ttc)

    def test_occluded_static_cells_stay_through_the_pass(self):
        self.predictor.observe(self.obstacle(38.25, [-0.55]), 10**9, self.state)
        self.predictor.observe(np.empty((0, 2)), 1_200_000_000, self.state)
        self.assertLess(self.decide().ttc, inf)
        self.predictor.observe(np.empty((0, 2)), 2_800_000_000, self.state)
        self.assertEqual(self.decide().ttc, inf)


if __name__ == "__main__":
    unittest.main()
