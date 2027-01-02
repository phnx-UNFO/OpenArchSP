import json
import math
import unittest
import zipfile

from PySide6.QtCore import QPoint, QPointF, Qt
from PySide6.QtTest import QTest

from openarchsp.project import PARKING_CHECK, PASSAGE_CHECK, PathPose, load_project
from openarchsp.standard_profiles import standard_vehicle_geometries
from openarchsp.vehicle_kinematics import simulate_manoeuvre
from tests.test_vehicle_placement import PlacementEditorTests as _Editor

CAR = standard_vehicle_geometries()["passenger-vehicle-5-2"]


def axle(result, pose, reverse):
    return result.units[0].reference_points[pose] if reverse else result.steer_axle_path[pose]


class ManoeuvreTests(unittest.TestCase):
    def drive(self, route, gears, **options):
        options.setdefault("dry_steering", True)
        return simulate_manoeuvre(route, CAR, reverse_segments=gears, **options)

    def test_tight_reverse_then_forward_reaches_every_waypoint(self):
        """A real manoeuvre: back past a bay, swing the tail in, then drive out to the left."""
        route = [(0, 0), (-6.53, 0.1), (-10.17, 2.65), (-18.71, -4.3), (-30.13, -4.91)]
        for gears in ([True, True, False, False], [True] * 4):
            with self.subTest(gears=gears):
                result = self.drive(route, gears, stop_indices=[1, 2], waypoint_steer_deg={2: -35.0},
                                    start_heading_rad=0.0)
                self.assertTrue(result.path_complete, result.note)
                self.assertEqual(len(result.waypoint_poses), 5)
                for point, pose, reverse in zip(route[1:], result.waypoint_poses[1:], gears):
                    self.assertLess(math.dist(axle(result, pose, reverse), point), 0.1)
                self.assertLessEqual(max(map(abs, result.steering_angles_deg)), 35.001)
                # It sets off from the stop with the wheels chosen there.
                self.assertAlmostEqual(result.steering_angles_deg[result.waypoint_poses[2] + 1], -35.0, places=3)

    def test_wheels_go_from_one_chosen_angle_to_the_next(self):
        result = self.drive([(0, 0), (6, 1), (13, 2)], [False, False], start_steer_deg=10,
                            waypoint_steer_deg={1: -5.0}, end_steer_deg=12.0)
        angles = [result.steering_angles_deg[pose] for pose in result.waypoint_poses]
        for angle, chosen in zip(angles, (10.0, -5.0, 12.0)):
            self.assertAlmostEqual(angle, chosen, delta=1.5)
        self.assertTrue(result.path_complete)
        steps = [abs(b - a) for a, b in zip(result.steering_angles_deg, result.steering_angles_deg[1:])]
        self.assertLess(max(steps), 6)

    def test_slow_steering_keeps_to_its_rate(self):
        result = self.drive([(0, 0), (9, 3)], [False], dry_steering=False)
        self.assertTrue(result.path_complete)
        self.assertLessEqual(result.max_steering_rate_deg_s, result.allowed_steering_rate_deg_s * 1.05)

    def test_waypoint_out_of_reach_is_named(self):
        beside = self.drive([(0, 0), (8, 0), (8, 3.2)], [False, False], stop_indices=[1])
        self.assertFalse(beside.path_complete)
        self.assertIn("waypoint 3", beside.note)
        self.assertLess(beside.path_length_m, 14)
        with self.assertRaisesRegex(ValueError, "too close"):
            self.drive([(0, 0), (-1.5, 0)], [True], start_heading_rad=0.0)
        with self.assertRaisesRegex(ValueError, "Change the gear"):
            self.drive([(0, 0), (9, 0)], [True], start_heading_rad=0.0)

    def test_trailers_follow(self):
        semi = standard_vehicle_geometries()["prime-mover-semi-trailer-19"]
        result = simulate_manoeuvre([(0, 0), (20, 4), (40, 4)], semi, reverse_segments=[False, False])
        self.assertTrue(result.path_complete)
        self.assertGreater(len(result.units), 1)


class PathEditingTests(_Editor):
    """Runs on the placement tests' window."""

    def path(self, points=((0, 0), (12, 0), (20, 4), (30, 4)), check=PARKING_CHECK):
        w = self.window
        self.check.return_value = check
        self.place(point=points[0], toward=(points[0][0] + 10, points[0][1]))
        w._set_check(check)
        for point in points[1:]:
            w.add_route_point(*point)
        w.finish_route()
        return w

    def test_choice_is_asked_and_kept_with_the_path(self):
        w = self.window
        self.check.return_value = PARKING_CHECK
        w.place_vehicle_action.trigger()
        self.check.assert_called_once()
        w._placement_clicked(0.0, 0.0)
        w._placement_moved(10.0, 0.0)
        w._placement_clicked(10.0, 0.0)
        self.assertEqual(w._path_check(), PARKING_CHECK)
        self.assertTrue(w.check_actions[PARKING_CHECK].isChecked())
        self.assertFalse(w.corner_radius_spin.isEnabled())
        w.add_route_point(8, 1)
        w.finish_route()
        target = self.folder / "check.oasp"
        self.assertTrue(w._write_project(target))
        saved = load_project(target, self.folder / "copy.dxf")
        self.assertEqual(saved.paths[0].settings.check, PARKING_CHECK)
        w.check_actions[PASSAGE_CHECK].trigger()
        self.assertEqual(w.active_path.settings.check, PASSAGE_CHECK)
        w.undo_action.trigger()
        self.assertEqual(w._path_check(), PARKING_CHECK)
        # Closing the question leaves everything as it was.
        self.check.return_value = None
        w.place_vehicle_action.trigger()
        self.assertEqual(w.view.placement_stage, "")
        self.assertFalse(w.place_vehicle_action.isChecked())

    def test_gear_at_a_waypoint_driven_through_makes_it_a_stop(self):
        w = self.path()
        w._set_waypoint_focus(1)
        w._waypoint_steering_changed(12.0, False)
        self.assertEqual(w.active_path.pass_steer, {1: 12.0})
        w.steering_panel.reverse_button.click()
        self.assertEqual(w.active_path.reverse_segments, [False, True, True])
        self.assertEqual(w.active_path.full_stops, {1: 12.0})
        self.assertEqual(w.active_path.pass_steer, {})
        self.assertTrue(w.steering_panel.full_stop_button.isChecked())
        w.undo_action.trigger()
        self.assertEqual(w.active_path.reverse_segments, [False, False, False])
        self.assertEqual(PathPose.of(w.active_path).pass_steer, ((1, 12.0),))

    def test_paths_saved_before_the_checks_keep_their_results(self):
        w = self.path(check=PASSAGE_CHECK)
        w._set_waypoint_focus(1)
        w.steering_panel.reverse_button.click()
        w.active_path.clearance_summary = {"kept": True}
        target, older = self.folder / "new.oasp", self.folder / "older.oasp"
        self.assertTrue(w._write_project(target))
        with zipfile.ZipFile(target) as source, zipfile.ZipFile(older, "w") as copy:
            for name in source.namelist():
                data = source.read(name)
                if name.endswith(".json"):
                    manifest = json.loads(data)
                    for entry in manifest.get("paths", []):
                        del entry["settings"]["check"], entry["pass_steer"]
                    data = json.dumps(manifest)
                copy.writestr(name, data)
        path = load_project(older, self.folder / "copy.dxf").paths[0]
        self.assertTrue(path.full_stops)
        self.assertEqual(path.settings.check, PASSAGE_CHECK)
        self.assertEqual(path.clearance_summary, {"kept": True})
        w._set_check(PARKING_CHECK)
        self.assertIn("rear axle", w.status.currentMessage())

    def line_click(self, where, *, double=False):
        view = self.window.view
        at = view.mapFromScene(QPointF(where[0], -where[1]))
        QTest.mouseClick(view.viewport(), Qt.MouseButton.LeftButton, pos=at)
        self.app.processEvents()

    def drag(self, where, pixels):
        view = self.window.view
        start = view.mapFromScene(QPointF(where[0], -where[1]))
        QTest.mousePress(view.viewport(), Qt.MouseButton.LeftButton, pos=start)
        for share in (0.5, 1.0):
            QTest.mouseMove(view.viewport(), start + QPoint(*pixels) * share)
        QTest.mouseRelease(view.viewport(), Qt.MouseButton.LeftButton, pos=start + QPoint(*pixels))
        self.app.processEvents()

    def test_second_click_selects_a_segment_and_drags_follow_the_selection(self):
        w = self.path()
        w.resize(1200, 800)
        w.show()
        w.view.scene.clearSelection()
        w.view.fitInView(-5, -25, 45, 40, Qt.AspectRatioMode.KeepAspectRatio)
        self.app.processEvents()
        before = list(w.route_points)
        self.drag((6, 0), (40, 0))      # not selected yet, so nothing moves
        self.assertEqual(w.route_points, before)
        w.view.scene.clearSelection()
        self.line_click((6, 0))
        self.assertTrue(w.route_line_item.isSelected())
        self.assertIsNone(w._selected_leg)
        self.drag((6, 0), (40, 0))
        shift = w.route_points[0][0] - before[0][0]
        self.assertGreater(shift, 0.5)
        for (x, y), (x0, y0) in zip(w.route_points, before):
            self.assertAlmostEqual(x - x0, shift, places=6)
            self.assertAlmostEqual(y, y0, places=6)
        self.assertTrue(w.route_line_item.isSelected())
        w.undo_action.trigger()
        self.assertEqual(w.route_points, before)
        w._select_active_route()
        self.line_click((25, 4))
        self.assertEqual(w._selected_leg, 2)
        self.assertIn("Segment 3 to 4", w.steering_panel.title.text())
        w.steering_panel.reverse_button.click()
        self.assertEqual(w.active_path.reverse_segments, [False, False, True])
        self.assertIn(2, w.active_path.full_stops)
        self.assertEqual(w._selected_leg, 2)
        self.drag((25, 4), (0, 40))
        self.assertEqual(w.route_points[:2], before[:2])
        self.assertLess(w.route_points[2][1], 4)
        self.assertLess(w.route_points[3][1], 4)
        w.hide()

    def test_one_segment_can_be_reversed_between_two_stops(self):
        w = self.path()
        w._select_active_route()
        w._leg_picked(1)
        w._waypoint_gear_changed(True)
        self.assertEqual(w.active_path.reverse_segments, [False, True, False])
        self.assertEqual(set(w.active_path.full_stops), {1, 2})


# Only the new tests here, not the ones of the class whose window they use.
for _name in dir(_Editor):
    if _name.startswith("test_"):
        setattr(PathEditingTests, _name, None)
del _Editor
