import sys
from pathlib import Path
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from planner import prescribed_map, apply_obstacle, astar, bfs, validate_route, route_cost
from coordinates import CoordinateConfig, grid_to_world, route_to_waypoints, clearance_radius, validate_flight_route
from surface_classifier import MedianFilter, SurfaceClassifier


class PlannerTests(unittest.TestCase):
    def setUp(self):
        self.original = prescribed_map()
        self.start = (14, 1)
        self.goal = (14, 14)

    def test_original_cost_and_bfs_optimality(self):
        found, path, reason = astar(self.original, self.start, self.goal)
        bf, bp = bfs(self.original, self.start, self.goal)
        self.assertTrue(found)
        self.assertTrue(bf)
        self.assertEqual(route_cost(path), 25)
        self.assertEqual(route_cost(path), route_cost(bp))

    def test_scenarios_are_independent_and_costs(self):
        for name, expected in (("B2", 39), ("B3", 33)):
            grid = apply_obstacle(self.original, name)
            found, path, reason = astar(grid, self.start, self.goal)
            bf, bp = bfs(grid, self.start, self.goal)
            self.assertTrue(found, reason)
            self.assertEqual(route_cost(path), expected)
            self.assertEqual(route_cost(path), route_cost(bp))
            ok, reason = validate_route(grid, path, self.start, self.goal)
            self.assertTrue(ok, reason)

    def test_obstacles_do_not_accumulate(self):
        b2 = apply_obstacle(self.original, "B2")
        b3 = apply_obstacle(self.original, "B3")
        self.assertEqual(np.count_nonzero(b2 == 1), np.count_nonzero(self.original == 1) + 4)
        self.assertEqual(np.count_nonzero(b3 == 1), np.count_nonzero(self.original == 1) + 4)

    def test_invalid_route_rejection_and_unreachable(self):
        blocked_goal = self.original.copy(); blocked_goal[14, 14] = 1
        found, path, reason = astar(blocked_goal, self.start, self.goal)
        self.assertFalse(found); self.assertEqual(path, [])
        self.assertFalse(validate_route(self.original, [(14, 1), (13, 1), (13, 2)], self.start, self.goal)[0])

    def test_zero_based_python_indexing(self):
        found, path, reason = astar(self.original, (14, 1), (14, 14))
        self.assertTrue(found)
        self.assertEqual(path[0], (14, 1)); self.assertEqual(path[-1], (14, 14))


class CoordinateTests(unittest.TestCase):
    def test_rotation_and_world_mapping(self):
        cfg = CoordinateConfig(0.1, (1.0, 2.0), 90.0, 0.0, 0.5,
                               (-1, 3), (-1, 4), (0.4, 0.6), 0.08, 0.02, 0.02)
        x, y, z = grid_to_world(14, 1, cfg)
        self.assertAlmostEqual(x, 0.85)
        self.assertAlmostEqual(y, 2.15)
        self.assertEqual(z, 0.5)

    def test_clearance_rejection(self):
        cfg = CoordinateConfig(0.01, (0, 0), 0, 0, 0.5,
                               (-1, 1), (-1, 1), (0.4, 0.6), 0.1, 0.1, 0.1)
        grid = prescribed_map()
        _, path, _ = astar(grid, (14, 1), (14, 14))
        ok, reason = validate_flight_route(grid, path, cfg)
        self.assertFalse(ok)


class SurfaceTests(unittest.TestCase):
    def test_median_filter(self):
        f = MedianFilter(5)
        self.assertEqual(f.update(10), 10)
        f.update(20); f.update(30); f.update(40); f.update(50)
        self.assertEqual(f.update(100), 40)

    def test_dark_higher_hysteresis(self):
        c = SurfaceClassifier(True, 75, 65)
        self.assertEqual(c.update(80, 20), "DARK")
        self.assertEqual(c.update(70, 20), "DARK")
        self.assertEqual(c.update(60, 20), "LIGHT")

    def test_dark_lower_hysteresis(self):
        c = SurfaceClassifier(False, 25, 35)
        self.assertEqual(c.update(20, 20), "DARK")
        self.assertEqual(c.update(30, 20), "DARK")
        self.assertEqual(c.update(40, 20), "LIGHT")

    def test_unknown_on_missing_or_squal(self):
        c = SurfaceClassifier(True, 75, 65)
        self.assertEqual(c.update(None, 20), "UNKNOWN")
        self.assertEqual(c.update(80, 2), "UNKNOWN")

    def test_actual_calibration_measurements(self):
        import csv
        data_dir = Path(__file__).resolve().parents[1] / "data" / "calibration"
        with open(data_dir / "light_20261120_144935_204199.csv", newline="", encoding="utf-8-sig") as handle:
            light = [int(row["shutter"]) for row in csv.DictReader(handle)]
        with open(data_dir / "dark_20261120_145031_658054.csv", newline="", encoding="utf-8-sig") as handle:
            dark = [int(row["shutter"]) for row in csv.DictReader(handle)]

        conservative = SurfaceClassifier(True, 5000, 4000, min_squal=10,
                                         accept_saturated_dark=False)
        conservative_light = [conservative.update(value, 100) for value in light]
        conservative = SurfaceClassifier(True, 5000, 4000, min_squal=10,
                                         accept_saturated_dark=False)
        conservative_dark = [conservative.update(value, 100) for value in dark]

        accepted = SurfaceClassifier(True, 5000, 4000, min_squal=10,
                                     accept_saturated_dark=True)
        accepted_light = [accepted.update(value, 100) for value in light]
        accepted = SurfaceClassifier(True, 5000, 4000, min_squal=10,
                                     accept_saturated_dark=True)
        accepted_dark = [accepted.update(value, 100) for value in dark]

        self.assertEqual(len(light), 149)
        self.assertEqual(len(dark), 149)
        self.assertEqual(set(conservative_light), {"LIGHT"})
        self.assertEqual(conservative_dark.count("UNKNOWN"), 105)
        self.assertEqual(set(accepted_light), {"LIGHT"})
        self.assertEqual(accepted_dark.count("DARK"), 149)
        self.assertEqual(accepted_dark.count("UNKNOWN"), 0)

    def test_candidate_hysteresis_and_saturation(self):
        conservative = SurfaceClassifier(True, 5000, 4000, accept_saturated_dark=False)
        self.assertEqual(conservative.update(8191, 100), "UNKNOWN")

        accepted = SurfaceClassifier(True, 5000, 4000, accept_saturated_dark=True)
        self.assertEqual(accepted.update(8191, 100), "DARK")
        self.assertTrue(accepted.last_valid)
        self.assertTrue(accepted.last_saturated)

        accepted = SurfaceClassifier(True, 5000, 4000, accept_saturated_dark=True)
        self.assertEqual(accepted.update(6000, 100), "DARK")
        self.assertEqual(accepted.update(4500, 100), "DARK")
        self.assertEqual(accepted.update(3500, 100), "LIGHT")
        self.assertEqual(accepted.update(None, 100), "UNKNOWN")


if __name__ == "__main__":
    unittest.main()
