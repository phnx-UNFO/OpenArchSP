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
from openarchsp.placement import END_WAYPOINT_COLOR, START_WAYPOINT_COLOR
from openarchsp.standard_profiles import standard_vehicle_geometries
from openarchsp.vehicle_kinematics import lead_in_route, simulate_combination, static_combination_poses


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

    def test_ribbon_has_vehicle_section_before_path_tools(self):
        w = self.window
        widgets = [w.findChild(type(w.ribbon_vehicle_combo), None)]
        self.assertTrue(widgets)
        toolbar = w.editor_toolbars[1]
        actions = toolbar.actions()
        combo_action = next(a for a in actions if toolbar.widgetForAction(a) is w.ribbon_vehicle_combo)
        path_action = next(a for a in actions if toolbar.widgetForAction(a) is w.path_combo)
        self.assertLess(actions.index(combo_action), actions.index(w.place_vehicle_action))
        self.assertLess(actions.index(w.place_vehicle_action), actions.index(path_action))
        w.vehicle_combo.setCurrentIndex(2)
        self.assertEqual(w.ribbon_vehicle_combo.currentIndex(), 2)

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
        self.assertFalse(w.start_panel.isHidden())
        self.assertTrue(w.start_pose_items)
        w.start_panel.steering.set_value(14.0)
        w._start_steering_changed(14.0, False)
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

    def test_last_waypoint_is_orange_with_gear_and_steering_controls(self):
        w = self.window
        self.place()
        w.add_route_point(5, 25)
        w.add_route_point(20, 35)
        w.finish_route()
        markers = self.markers()
        self.assertEqual(markers[-1].brush().color().name(), END_WAYPOINT_COLOR)
        markers[-1].setSelected(True)
        self.assertFalse(w.end_panel.isHidden())
        self.assertTrue(w.start_panel.isHidden())
        w.end_panel.reverse_button.click()
        self.assertTrue(w.active_path.reverse_segments[-1])
        self.assertTrue(w.reverse_action.isChecked())
        w._end_steering_changed(-18.0, False)
        self.assertEqual(w.active_path.end_steer_deg, -18.0)
        w._end_steering_reset()
        self.assertIsNone(w.active_path.end_steer_deg)
        w.undo_action.trigger()
        self.assertEqual(w.active_path.end_steer_deg, -18.0)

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
        w._start_steering_changed(9.5, False)
        w._end_steering_changed(-12.0, False)
        project = self.folder / "placed.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.load_drawing(str(project))
        self.assertAlmostEqual(w.active_path.start_heading_deg, 90.0)
        self.assertEqual(w.active_path.start_steer_deg, 9.5)
        self.assertEqual(w.active_path.end_steer_deg, -12.0)


if __name__ == "__main__":
    unittest.main()
