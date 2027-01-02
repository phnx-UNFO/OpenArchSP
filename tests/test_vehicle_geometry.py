import math
import unittest

from openarchsp.standard_profiles import standard_vehicle_geometries
from openarchsp.vehicle_kinematics import CombinationGeometry, simulate_combination, simulate_route


class StandardVehicleGeometryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.profiles = standard_vehicle_geometries()

    def test_catalogue_dimensions_and_steer_axles_are_valid(self):
        expected_lengths = {
            "passenger-vehicle-5-2": 5.2,
            "service-vehicle-8-8": 8.8,
            "single-unit-truck-bus-12-5": 12.5,
            "long-rigid-bus-14-5": 14.5,
            "passenger-vehicle-towing-trailer-17-6": 17.6,
            "prime-mover-semi-trailer-19": 19.0,
            "prime-mover-long-semi-trailer-25": 25.0,
            "b-double-25": 25.0,
            "b-double-26": 26.0,
            "b-triple-35-4": 35.4,
            "a-double-36-2": 36.2,
            "a-triple-53-4": 53.4,
        }
        self.assertEqual(set(expected_lengths), set(self.profiles))
        for key, expected_length in expected_lengths.items():
            with self.subTest(vehicle=key):
                geometry = self.profiles[key]
                geometry.validate()
                self.assertAlmostEqual(geometry.overall_length_m, expected_length, places=1)
                self.assertTrue(
                    any(
                        math.isclose(offset, geometry.steer_axle_m, abs_tol=1e-6)
                        for offset in geometry.units[0].axle_offsets_m
                    )
                )

    def test_turn_envelope_bridges_outer_front_corners_without_filling_inside_turn(self):
        from shapely.geometry import Point

        geometry = self.profiles["passenger-vehicle-5-2"]
        result = simulate_combination([(0, 0), (40, 0), (40, 40)], geometry,
                                      corner_radius_m=12, spacing_m=0.5, envelope_pose_stride=8)
        trajectory = result.units[0]
        body = geometry.units[0]
        poses = list(zip(trajectory.reference_points, trajectory.headings_rad))
        corners = []
        for (x, y), heading in poses[::8]:
            c, s = math.cos(heading), math.sin(heading)
            corners.append((x + body.front_extent_m*c + body.width_m*s/2,
                            y + body.front_extent_m*s - body.width_m*c/2))
        for a, b in zip(corners, corners[1:]):
            midpoint = Point((a[0] + b[0])/2, (a[1] + b[1])/2)
            self.assertLess(result.envelope.distance(midpoint), 1e-3)
        self.assertFalse(result.envelope.covers(Point(20, 20)))

    def test_dry_steering_turns_the_wheels_smoothly(self):
        geometry = self.profiles["passenger-vehicle-5-2"]
        for route in ([(0, 0), (25, 0), (25, 25)], [(0, 0), (14, 0), (20, 9), (38, 9), (44, 0)]):
            for reverse in (False, True):
                with self.subTest(route=route, reverse=reverse):
                    result = simulate_combination(route, geometry, corner_radius_m=8,
                                                  dry_steering=True, reverse=reverse)
                    self.assertTrue(result.path_complete)
                    angles = result.steering_angles_deg
                    steps = [b - a for a, b in zip(angles, angles[1:])]
                    self.assertLess(max(map(abs, steps)), 1.0)
                    reversals = sum(a * b < 0 and min(abs(a), abs(b)) > 0.05 for a, b in zip(steps, steps[1:]))
                    self.assertLessEqual(reversals, 1)
                    if not reverse:
                        self.assertLess(result.maximum_path_error_m, 0.05)

    def test_wheels_turn_gradually_reversing_through_close_waypoints(self) -> None:
        geometry = standard_vehicle_geometries()["passenger-vehicle-5-2"]
        result = simulate_route(
            [(0, 0), (4, 0), (8, 2), (11, 5), (11, 10)], geometry, corner_radius_m=4.356,
            reverse=True, dry_steering=True,
        )
        self.assertTrue(result.path_complete)
        self.assertLess(math.dist(result.steer_axle_path[-1], (11, 10)), 0.05)
        angles, rear = result.steering_angles_deg, result.units[0].reference_points
        for before, after, a, b in zip(angles, angles[1:], rear, rear[1:]):
            self.assertLessEqual(abs(after - before), 50.5 * math.dist(a, b) + 0.01)

    def test_vehicle_that_misses_its_stop_ends_there(self) -> None:
        geometry = standard_vehicle_geometries()["passenger-vehicle-5-2"]
        result = simulate_route(
            [(0, 0), (14, 0), (20, 4), (32, 4)], geometry, corner_radius_m=12.5,
            stop_indices=[1, 2], stop_steer_deg={1: -35, 2: -35},
        )
        self.assertFalse(result.path_complete)
        self.assertLess(result.path_length_m, 35)

    def test_vehicle_stops_on_its_waypoints(self):
        geometry = self.profiles["passenger-vehicle-5-2"]
        route = [(0, 0), (20, 0), (20, 16), (6, 16)]
        for dry in (False, True):
            for reverse in (False, True):
                with self.subTest(dry=dry, reverse=reverse):
                    result = simulate_route(route, geometry, corner_radius_m=8, dry_steering=dry, reverse=reverse,
                                            stop_indices=[2] if not reverse else [])
                    self.assertTrue(result.path_complete)
                    self.assertLess(math.dist(result.steer_axle_path[-1], route[-1]), 0.3 if reverse and not dry else 0.05)
                    self.assertFalse(dry and result.steering_rate_saturated)

    def test_swept_area_hardly_depends_on_the_step(self):
        geometry = self.profiles["passenger-vehicle-5-2"]
        areas = [
            simulate_combination([(0, 0), (25, 0), (25, 25)], geometry, corner_radius_m=8,
                                 spacing_m=spacing, integration_step_s=step, dry_steering=True).envelope.area
            for spacing, step in ((0.5, 0.15), (0.25, 0.05), (0.25, 0.01))
        ]
        self.assertLess(max(areas) - min(areas), 0.005 * areas[-1])

    def test_b_triple_tracks_left_and_right_15m_turns(self):
        geometry = self.profiles["b-triple-35-4"]
        for route in (
            [(0, 0), (0, 60), (60, 60)],
            [(0, 0), (0, -60), (60, -60)],
        ):
            with self.subTest(route=route):
                result = simulate_combination(
                    route, geometry, corner_radius_m=15.0, spacing_m=0.5
                )
                self.assertTrue(result.path_complete)
                self.assertFalse(result.steering_rate_saturated)
                self.assertLess(result.maximum_articulation_deg, geometry.max_articulation_deg)
                self.assertLess(result.maximum_path_error_m, 1.0)
                self.assertGreater(max(result.offtracking_by_axle_m.values()), 0.0)
                self.assertEqual(len(result.units), 4)
                self.assertEqual(sum(map(len, (unit.axle_traces for unit in result.units))), 12)
                lead_steer_trace = result.units[0].axle_traces["Prime mover axle 1"]
                self.assertEqual(len(lead_steer_trace), len(result.steer_axle_path))
                self.assertLess(
                    max(math.dist(a, b) for a, b in zip(lead_steer_trace, result.steer_axle_path)),
                    1e-6,
                )

    def test_all_profiles_complete_a_30m_turn(self):
        route = [(0, 0), (0, 80), (80, 80)]
        for key, geometry in self.profiles.items():
            with self.subTest(vehicle=key):
                result = simulate_combination(
                    route, geometry, corner_radius_m=30.0, spacing_m=0.75
                )
                self.assertTrue(result.path_complete)
                self.assertLess(result.maximum_articulation_deg, geometry.max_articulation_deg)
                self.assertGreaterEqual(len(result.offtracking_by_axle_m), len(geometry.units))
                self.assertFalse(result.envelope.is_empty)

    def test_saved_geometry_accepts_dataclass_tuple_units(self):
        geometry = self.profiles["b-triple-35-4"]
        restored = CombinationGeometry.from_dict(geometry.to_dict())
        self.assertEqual(restored, geometry)


if __name__ == "__main__":
    unittest.main()
