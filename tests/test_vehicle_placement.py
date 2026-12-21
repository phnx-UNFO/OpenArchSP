import math
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import ezdxf
from PySide6.QtCore import QSettings
from PySide6.QtWidgets import QApplication, QFileDialog, QMessageBox

from openarchsp.app import MainWindow, WaypointItem
from openarchsp.placement import END_WAYPOINT_COLOR, START_WAYPOINT_COLOR, STOP_WAYPOINT_COLOR
from openarchsp.standard_profiles import standard_vehicle_geometries
from openarchsp.vehicle_kinematics import (
    lead_in_route, simulate_combination, simulate_route, static_combination_poses
)


class PlacementKinematicsTests(unittest.TestCase):
    def setUp(self):
        self.geometry = standard_vehicle_geometries()["passenger-vehicle-5-2"]
        self.route = [(0.0, 0.0), (30.0, 0.0), (30.0, 30.0)]
        self.fast = dict(spacing_m=2.0, integration_step_s=0.32)

    def test_defaults_match_original_behaviour(self):
        plain = simulate_combination(self.route, self.geometry, **self.fast)
        explicit = simulate_combination(
            self.route, self.geometry, start_heading_rad=None, start_steer_deg=0.0,
            end_steer_deg=None, **self.fast,
        )
        self.assertEqual(plain.steer_axle_path, explicit.steer_axle_path)
        self.assertEqual(plain.steering_angles_deg, explicit.steering_angles_deg)

    def test_start_heading_and_steer_set_the_first_pose(self):
        result = simulate_combination(
            self.route, self.geometry, start_heading_rad=math.radians(30), start_steer_deg=12.0,
            **self.fast,
        )
        self.assertTrue(result.path_complete)
        self.assertAlmostEqual(math.degrees(result.units[0].headings_rad[0]), 30.0)
        self.assertAlmostEqual(result.steering_angles_deg[0], 12.0)
        self.assertEqual(result.steer_axle_path[0], (0.0, 0.0))

    def test_end_steer_changes_only_the_final_wheel_angle(self):
        plain = simulate_combination(self.route, self.geometry, **self.fast)
        stopped = simulate_combination(self.route, self.geometry, end_steer_deg=-20.0, **self.fast)
        self.assertEqual(plain.steer_axle_path, stopped.steer_axle_path)
        self.assertAlmostEqual(stopped.steering_angles_deg[-1], -20.0)
        self.assertEqual(plain.max_steering_rate_deg_s, stopped.max_steering_rate_deg_s)

    def test_lead_in_follows_placed_heading_and_rejects_waypoint_behind(self):
        route, directions = lead_in_route([(0, 0), (10, 10)], [False], 0.0, 4.0)
        self.assertEqual(route[1], (4.0, 0.0))
        self.assertEqual(directions, [False, False])
        same, _ = lead_in_route([(0, 0), (10, 0)], [False], 0.0, 4.0)
        self.assertEqual(len(same), 2)
        with self.assertRaises(ValueError):
            lead_in_route([(0, 0), (-10, 0)], [False], 0.0, 4.0)
        reverse, _ = lead_in_route([(0, 0), (-10, 0)], [True], 0.0, 4.0)
        self.assertEqual(len(reverse), 2)

    def test_full_stop_chains_legs_and_sets_wheels_while_stopped(self):
        route = [(0.0, 0.0), (15.0, 0.0), (5.0, 2.0)]
        plain = simulate_route(route[:2], self.geometry, start_heading_rad=0.0, **self.fast)
        result = simulate_route(
            route, self.geometry, reverse_segments=[False, True], stop_indices=[1],
            stop_steer_deg={1: 12.0}, start_heading_rad=0.0, **self.fast,
        )
        self.assertTrue(result.path_complete)
        poses = len(plain.steer_axle_path)
        # The second leg starts where the first stopped, with the wheels turned.
        self.assertEqual(result.steer_axle_path[poses], result.steer_axle_path[poses - 1])
        self.assertAlmostEqual(result.steering_angles_deg[poses], 12.0)
        self.assertEqual(len(result.units[0].headings_rad), len(result.steer_axle_path))
        self.assertGreater(result.path_length_m, plain.path_length_m)
        without = simulate_route(route[:2], self.geometry, start_heading_rad=0.0, **self.fast)
        self.assertEqual(without.steer_axle_path, plain.steer_axle_path)

    def test_reversing_holds_the_path_off_the_drawing_axes(self):
        # Steering the trailing front axle in reverse let the body swing off any
        # line that was not axis-aligned; the leading rear axle now holds it.
        for route in ([(28.0, 8.0), (15.0, -3.0)], [(0.0, 0.0), (-20.0, 0.0), (-20.0, -20.0)]):
            result = simulate_combination(route, self.geometry, reverse=True, **self.fast)
            self.assertTrue(result.path_complete, route)
            self.assertLess(result.maximum_path_error_m, 0.5, route)
            self.assertLess(result.path_length_m, 40.0, route)

    def test_static_poses_line_trailers_up_behind_the_steer_axle(self):
        semi = standard_vehicle_geometries()["prime-mover-semi-trailer-19"]
        poses = static_combination_poses(semi, (0.0, 0.0), 0.0)
        self.assertEqual(len(poses), len(semi.units))
        self.assertAlmostEqual(poses[0][0][0], -semi.steer_axle_m)
        self.assertTrue(all(abs(reference[1]) < 1e-9 for reference, _heading in poses))


class PlacementEditorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)
        prefs = QSettings(str(self.folder / "settings.ini"), QSettings.Format.IniFormat)
        self.preferences = patch("openarchsp.app.QSettings", return_value=prefs)
        self.preferences.start()
        self.addCleanup(self.preferences.stop)
        self.window = MainWindow()
        self.addCleanup(self.window.deleteLater)
        source = self.folder / "site.dxf"
        drawing = ezdxf.new()
        drawing.units = 6
        drawing.modelspace().add_line((0, 0), (40, 40))
        drawing.saveas(source)
        self.window.load_drawing(str(source))

    def tearDown(self):
        self.window.preview_timer.stop()
        self.window._preview_generation += 1
        self.window.preview_pool.waitForDone()
        self.app.processEvents()
        with patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Discard):
            self.window.close()

    def place(self, point=(5.0, 5.0), toward=(5.0, 15.0), vehicle="passenger-vehicle-5-2"):
        w = self.window
        w.ribbon_vehicle_combo.setCurrentIndex(w.ribbon_vehicle_combo.findData(vehicle))
        w.place_vehicle_action.trigger()
        self.assertEqual(w.view.placement_stage, "position")
        w._placement_moved(*point)
        w._placement_clicked(*point)
        self.assertEqual(w.view.placement_stage, "heading")
        w._placement_moved(*toward)
        w._placement_clicked(*toward)

    def markers(self):
        return sorted(
            (item for item in self.window.route_items if isinstance(item, WaypointItem)),
            key=lambda item: item.index,
        )

    def test_ribbon_tabs_hold_the_tools(self):
        w = self.window
        names = [w.ribbon.tabText(i) for i in range(w.ribbon.count())]
        self.assertEqual(names, ["Configuration", "Path", "Parking", "Visualisation", "Export"])
        self.assertEqual(w.editor_toolbars, [w.editor_toolbars[0]])
        tabs = {name: page.actions() for name, page in w.ribbon_tabs.items()}
        self.assertIn(w.open_action, tabs["Configuration"])
        self.assertIn(w.project_action, tabs["Configuration"])
        self.assertIn(w.draw_action, tabs["Path"])
        self.assertIn(w.calculate_action, tabs["Path"])
        self.assertIn(w.steering_dock.toggleViewAction(), tabs["Path"])
        self.assertIn(w.fit_action, tabs["Visualisation"])
        self.assertIn(w.export_action, tabs["Export"])
        self.assertIn(w.report_action, tabs["Export"])
        # The vehicle section comes before the path tools.
        page = w.ribbon_tabs["Path"]
        actions = page.actions()
        combo_action = next(a for a in actions if page.widgetForAction(a) is w.ribbon_vehicle_combo)
        path_action = next(a for a in actions if page.widgetForAction(a) is w.path_combo)
        self.assertLess(actions.index(combo_action), actions.index(w.place_vehicle_action))
        self.assertLess(actions.index(w.place_vehicle_action), actions.index(path_action))
        w.vehicle_combo.setCurrentIndex(2)
        self.assertEqual(w.ribbon_vehicle_combo.currentIndex(), 2)

    def test_visualisation_toggles_follow_the_display_panel(self):
        w = self.window
        envelope = next(a for a in w.ribbon_tabs["Visualisation"].actions() if a.iconText() == "Envelope")
        envelope.setChecked(False)
        self.assertFalse(w.outside_visible.isChecked())
        w.outside_visible.setChecked(True)
        self.assertTrue(envelope.isChecked())

    def test_place_vehicle_creates_green_start_and_continues_drawing(self):
        w = self.window
        self.place()
        self.assertEqual(w.route_points, [(5.0, 5.0)])
        self.assertAlmostEqual(w.active_path.start_heading_deg, 90.0)
        self.assertEqual(w.active_path.start_steer_deg, 0.0)
        self.assertTrue(w.view.drawing_mode)
        self.assertEqual(self.markers()[0].brush().color().name(), START_WAYPOINT_COLOR)
        self.assertTrue(self.markers()[0].isSelected())
        self.assertIsNotNone(w.protractor_item)
        self.assertFalse(w.steering_panel.controls.isHidden())
        self.assertIn("Start", w.steering_panel.title.text())
        self.assertTrue(w.start_pose_items)
        w.steering_panel.steering.set_value(14.0)
        w._waypoint_steering_changed(14.0, False)
        self.assertEqual(w.active_path.start_steer_deg, 14.0)
        w.undo_action.trigger()
        self.assertEqual(w.active_path.start_steer_deg, 0.0)
        w.undo_action.trigger()
        self.assertEqual(w.route_points, [])

    def test_placing_on_an_existing_route_starts_a_new_path(self):
        w = self.window
        w.add_route_point(0, 0)
        w.add_route_point(20, 0)
        first = w.active_path_id
        self.place(vehicle="service-vehicle-8-8")
        self.assertEqual(len(w.swept_paths), 2)
        self.assertNotEqual(w.active_path_id, first)
        self.assertEqual(w.active_path.vehicle_id, "service-vehicle-8-8")
        self.assertEqual(w.vehicle_combo.currentData(), "service-vehicle-8-8")
        w.undo_action.trigger()
        self.assertEqual(len(w.swept_paths), 1)

    def test_protractor_drag_rotates_start_in_one_undo_step(self):
        w = self.window
        self.place()
        w.add_route_point(5, 30)
        w.finish_route()
        w._set_waypoint_focus(0)
        self.assertIsNotNone(w.protractor_item)
        for heading in (80.0, 70.0, 60.0):
            w.protractor_item.set_heading(heading)
            w._start_heading_dragged(heading, True)
        w._start_heading_dragged(60.0, False)
        self.assertAlmostEqual(w.active_path.start_heading_deg, 60.0)
        w.undo_action.trigger()
        self.assertAlmostEqual(w.active_path.start_heading_deg, 90.0)

    def test_steering_controls_show_a_message_without_a_waypoint(self):
        w = self.window
        self.assertFalse(w.steering_panel.empty_label.isHidden())
        self.assertTrue(w.steering_panel.controls.isHidden())
        features = w.steering_dock.features()
        self.assertTrue(features & w.steering_dock.DockWidgetFeature.DockWidgetFloatable)
        self.assertTrue(features & w.steering_dock.DockWidgetFeature.DockWidgetMovable)
        self.assertTrue(w.steering_dock.isFloating())

    def test_every_waypoint_gets_steering_controls(self):
        w = self.window
        self.place()
        w.add_route_point(5, 25)
        w.add_route_point(20, 35)
        w.finish_route()
        markers = self.markers()
        self.assertEqual(markers[-1].brush().color().name(), END_WAYPOINT_COLOR)
        markers[1].setSelected(True)
        panel = w.steering_panel
        self.assertFalse(panel.controls.isHidden())
        self.assertIn("Waypoint 2 of 3", panel.title.text())
        self.assertFalse(panel.full_stop_button.isChecked())
        self.assertTrue(panel.full_stop_button.isEnabled())
        self.assertTrue(panel.gear_row.isHidden())
        self.assertFalse(panel.steering.isEnabled())
        w.view.scene.clearSelection()
        self.assertTrue(panel.controls.isHidden())
        markers = self.markers()
        markers[-1].setSelected(True)
        self.assertTrue(panel.full_stop_button.isChecked())
        self.assertFalse(panel.full_stop_button.isEnabled())
        self.assertTrue(panel.gear_row.isHidden())
        w._waypoint_steering_changed(-18.0, False)
        self.assertEqual(w.active_path.end_steer_deg, -18.0)
        w._waypoint_steering_reset()
        self.assertIsNone(w.active_path.end_steer_deg)
        w.undo_action.trigger()
        self.assertEqual(w.active_path.end_steer_deg, -18.0)

    def test_full_stop_unlocks_gear_and_changes_the_following_legs(self):
        w = self.window
        self.place(point=(0.0, 0.0), toward=(10.0, 0.0))
        for point in ((15, 0), (25, 6), (18, 12), (12, 16)):
            w.add_route_point(*point)
        w.finish_route()
        w._set_waypoint_focus(2)
        panel = w.steering_panel
        self.assertTrue(panel.gear_row.isHidden())
        panel.full_stop_button.click()
        self.assertIn(2, w.active_path.full_stops)
        self.assertFalse(panel.gear_row.isHidden())
        self.assertTrue(panel.steering.isEnabled())
        self.assertEqual(self.markers()[2].brush().color().name(), STOP_WAYPOINT_COLOR)
        panel.reverse_button.click()
        self.assertEqual(w.active_path.reverse_segments, [False, False, True, True])
        w._waypoint_steering_changed(-20.0, False)
        self.assertEqual(w.active_path.full_stops[2], -20.0)
        # Releasing the stop puts the later legs back in the earlier gear.
        panel.full_stop_button.click()
        self.assertNotIn(2, w.active_path.full_stops)
        self.assertEqual(w.active_path.reverse_segments, [False, False, False, False])
        w.undo_action.trigger()
        self.assertEqual(w.active_path.full_stops, {2: -20.0})
        self.assertEqual(w.active_path.reverse_segments, [False, False, True, True])

    def test_drawing_a_gear_change_adds_a_full_stop(self):
        w = self.window
        w.draw_action.trigger()
        w.add_route_point(0, 0)
        w.add_route_point(15, 0)
        w.reverse_action.trigger()
        w.add_route_point(5, 3)
        self.assertEqual(w.active_path.full_stops, {1: None})
        self.assertEqual(w.active_path.reverse_segments, [False, True])

    def test_path_tree_lists_waypoints_renames_and_selects_paths(self):
        w = self.window
        self.place()
        w.add_route_point(5, 25)
        w.finish_route()
        first = w.active_path_id
        w.new_swept_path()
        w.vehicle_combo.setCurrentIndex(w.vehicle_combo.findData("service-vehicle-8-8"))
        self.assertEqual(w.path_tree.topLevelItemCount(), 2)
        top = w.path_tree.topLevelItem(0)
        self.assertEqual(top.childCount(), 2)
        self.assertIn("Start", top.child(0).text(0))
        self.assertIn("End", top.child(1).text(0))
        w.path_tree.setCurrentItem(top)
        w._activate_tree_entry(first, None)
        self.assertEqual(w.active_path_id, first)
        self.assertEqual(w.vehicle_combo.currentData(), "passenger-vehicle-5-2")
        w._rename_path(first, "Delivery entry")
        self.assertEqual(w.path_tree.topLevelItem(0).text(0), "Delivery entry")
        self.assertEqual(w.path_combo.currentText(), "Delivery entry")
        w.undo_action.trigger()
        self.assertEqual(w.active_path.name, "Swept path 1")

    def test_parameter_sections_collapse(self):
        w = self.window
        w.path_section.set_expanded(False)
        self.assertTrue(w.path_section.content.isHidden())
        w.vehicle_section.set_expanded(False)
        self.assertTrue(w.vehicle_section.content.isHidden())
        w.path_section.set_expanded(True)
        self.assertFalse(w.path_section.content.isHidden())

    def test_start_and_end_pose_survive_save_and_open(self):
        w = self.window
        self.place()
        w.add_route_point(5, 25)
        w.finish_route()
        w.add_route_point(20, 30)
        w.finish_route()
        w._start_steering_changed(9.5, False)
        w._set_waypoint_focus(2)
        w._waypoint_steering_changed(-12.0, False)
        w._set_waypoint_focus(1)
        w.steering_panel.full_stop_button.click()
        w._waypoint_steering_changed(7.0, False)
        project = self.folder / "placed.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.load_drawing(str(project))
        self.assertAlmostEqual(w.active_path.start_heading_deg, 90.0)
        self.assertEqual(w.active_path.start_steer_deg, 9.5)
        self.assertEqual(w.active_path.end_steer_deg, -12.0)
        self.assertEqual(w.active_path.full_stops, {1: 7.0})


if __name__ == "__main__":
    unittest.main()
