import math
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import ezdxf
from PySide6.QtCore import QPointF, QRectF, QSettings, Qt
from PySide6.QtGui import QPainterPath
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QDialog, QFileDialog, QGraphicsView, QMessageBox, QTableWidget

from openarchsp.app import MainWindow, WaypointItem
from openarchsp.placement import END_WAYPOINT_COLOR, START_WAYPOINT_COLOR, STOP_WAYPOINT_COLOR
from openarchsp.sketch import SketchElement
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
        # Never block on "save changes?" while a test reopens a drawing.
        discard = patch.object(QMessageBox, "question", return_value=QMessageBox.StandardButton.Discard)
        discard.start()
        self.addCleanup(discard.stop)
        # The question what a new path is for would wait for an answer.
        self.check = patch("openarchsp.app.CheckDialog.ask", return_value="passage").start()
        self.addCleanup(patch.stopall)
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

    def _add_section(self):
        source = self.folder / "ramp.dxf"
        drawing = ezdxf.new()
        drawing.units = 4
        model = drawing.modelspace()
        model.add_lwpolyline([(0, 0), (8000, 0), (20000, -2400), (30000, -2400)])
        beam = drawing.blocks.new("BEAM")
        beam.add_line((0, 0), (14000, 0))
        model.add_blockref("BEAM", (16000, 100))
        drawing.saveas(source)
        self.window.open_section(str(source))
        page = self.window.section_page
        for x, y, role in ((4000, 0, "ground"), (22000, 100, "overhead")):
            self.window.section_role_actions[role].trigger()
            page._pick(x, -y)
        return page

    def test_section_is_only_available_once_added(self):
        window = self.window
        window.ribbon.setCurrentWidget(window.ribbon_tabs["Vertical"])
        self.assertIs(window.pages.currentWidget(), window.view)
        self.assertFalse(window.section_tool_actions["line"].isEnabled())
        page = self._add_section()
        self.assertIs(window.pages.currentWidget(), page)
        self.assertTrue(window.section_tool_actions["line"].isEnabled())
        self.assertEqual(window.section.units, 1000)
        self.assertEqual(len(window.section.lines), 2)
        self.assertIsNotNone(page.result)
        self.assertIsNotNone(page.result.overhead)
        # Any other tab goes back to the plan.
        window.ribbon.setCurrentWidget(window.ribbon_tabs["Path"])
        self.assertIs(window.pages.currentWidget(), window.view)
        self.assertTrue(window.vehicle_dock.toggleViewAction().isEnabled())

    def test_section_lines_are_drawn_stretched_and_undone(self):
        window, page = self.window, self._add_section()
        window.section_role_actions["boundary"].trigger()
        window.snap_action.setChecked(False)
        window.ortho_action.setChecked(False)
        window.section_tool_actions["line"].setChecked(True)
        page._clicked(5000, 3000)
        page._moved(5000, 2500)
        page._clicked(5000, 2500)
        page._finished()
        page._finished()
        self.assertEqual(page.tool, "")
        self.assertFalse(window.section_tool_actions["line"].isChecked())
        role, line = window.section.lines[-1]
        self.assertEqual((role, line.points), ("boundary", ((5000, 3000), (5000, 2500))))
        self.assertEqual(page.result.boundary_hits, ())
        page._line_items[-1].setSelected(True)
        self.assertEqual(len(page._grips), 2)
        page._dimension_entered("length", 1.5)
        self.assertEqual(window.section.lines[-1][1].points[1], (5000, 1500))
        self.assertEqual(len(page.result.boundary_hits), 1)
        window.undo_stack.undo()
        self.assertEqual(page.section.lines[-1][1].points[1], (5000, 2500))
        page._line_items[-1].setSelected(True)
        window._delete_pressed()
        self.assertEqual(len(window.section.lines), 2)
        window.undo_stack.undo()
        self.assertEqual(len(window.section.lines), 3)

    def test_section_is_saved_with_the_project_and_exported(self):
        window, page = self.window, self._add_section()
        page.facing_combo.setCurrentIndex(1)
        page.facing_combo.activated.emit(1)
        target = self.folder / "with-section.oasp"
        self.assertTrue(window._write_project(target))
        saved = window.section
        window.load_drawing(str(target))
        self.assertIs(window.pages.currentWidget(), window.view)
        self.assertEqual((window.section.lines, window.section.facing), (saved.lines, -1))
        window.ribbon.setCurrentWidget(window.ribbon_tabs["Vertical"])
        self.assertIs(window.pages.currentWidget(), page)
        self.assertEqual(window._edit_state(), window._saved_state)
        out = self.folder / "vertical.dxf"
        page.export_dxf(str(out), 4, window._section_header)
        drawing = ezdxf.readfile(out)
        self.assertEqual(drawing.units, 4)
        layers = {entity.dxf.layer for entity in drawing.modelspace()}
        self.assertIn("OASP-Section-Swept", layers)
        self.assertGreater(page.picture().width(), 1000)
        window.remove_section()
        self.assertIs(window.pages.currentWidget(), window.view)
        window.undo_stack.undo()
        self.assertEqual(window.section.lines, saved.lines)

    def test_ribbon_tabs_hold_the_tools(self):
        w = self.window
        names = [w.ribbon.tabText(i) for i in range(w.ribbon.count())]
        self.assertEqual(names, ["Settings", "Path", "Site", "Vertical", "Visualisation", "Export"])
        self.assertEqual(w.editor_toolbars, [w.editor_toolbars[0]])
        tabs = {name: w.ribbon_actions(name) for name in w.ribbon_tabs}
        for action in (w.location_action, w.vehicle_library_action, w.edit_geometry_action):
            self.assertIn(action, tabs["Settings"])
        for action in (*w.site_mode_actions.values(), w.finish_mode_action, w.discard_mode_action,
                       w.parking_lot_action, w.design_envelope_action):
            self.assertIn(action, tabs["Site"])
        # The panels are in the View menu.
        for action in (w.vehicle_dock.toggleViewAction(), w.pin_steering_action):
            self.assertIn(action, w.view_menu.actions())
        self.assertEqual(w.edit_geometry_action.text(), "Edit template")
        self.assertIn(w.draw_action, tabs["Path"])
        self.assertIn(w.copy_path_action, tabs["Path"])
        self.assertIn(w.calculate_action, tabs["Path"])
        self.assertIn(w.steering_dock.toggleViewAction(), tabs["Path"])
        self.assertIn(w.fit_action, tabs["Visualisation"])
        for action in (w.play_action, w.pause_action, w.stop_action):
            self.assertIn(action, tabs["Visualisation"])
        self.assertIn(w.export_action, tabs["Export"])
        self.assertIn(w.report_action, tabs["Export"])
        self.assertIn(w.snapshot_action, tabs["Export"])
        # Every group carries a section name; the vehicle section comes first on Path.
        groups = {name: [title for title, _tools in groups] for name, groups in w.ribbon_groups.items()}
        self.assertEqual(groups["Path"], ["Check", "Vehicle", "Draw path", "Waypoints", "Paths", "Steering & analysis"])
        self.assertIn("Draw", groups["Site"])
        self.assertIn(w.pick_path_action, tabs["Path"])
        for action in w.sketch_actions.values():
            self.assertIn(action, tabs["Site"])
        w.vehicle_combo.setCurrentIndex(2)
        self.assertEqual(w.ribbon_vehicle_combo.currentIndex(), 2)

    def test_visualisation_toggles_follow_the_display_panel(self):
        w = self.window
        envelope = next(a for a in w.ribbon_actions("Visualisation") if a.iconText() == "Envelope")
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
        self.assertFalse(panel.gear_row.isHidden())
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

    def settle(self):
        """Run previews until the detailed calculation has a result."""
        import time
        w = self.window
        deadline = time.time() + 30
        requested = False
        while time.time() < deadline:
            self.app.processEvents()
            w.preview_pool.waitForDone(50)
            self.app.processEvents()
            if w._preview_running or w.preview_timer.isActive():
                continue
            if w.simulation_result is not None and not w._preview_fast and requested:
                return
            w.calculate_envelope(show_errors=False)
            requested = True
        self.fail("calculation did not finish")

    def drive(self):
        w = self.window
        self.place(point=(0.0, 0.0), toward=(10.0, 0.0))
        for point in ((15, 0), (25, 6), (30, 15)):
            w.add_route_point(*point)
        w.finish_route()
        self.settle()

    def test_selected_waypoint_shows_the_vehicle_there(self):
        w = self.window
        self.drive()
        self.assertIsNotNone(w.simulation_result)
        w._set_waypoint_focus(None)
        self.assertEqual(w.waypoint_pose_items, [])
        w._set_waypoint_focus(2)
        self.assertTrue(w.waypoint_pose_items)
        indices = w._waypoint_pose_indices()
        self.assertEqual(indices[0], 0)
        self.assertEqual(indices[-1], len(w.simulation_result.steer_axle_path) - 1)
        self.assertEqual(indices, sorted(indices))

    def test_playback_plays_pauses_and_stops(self):
        w = self.window
        self.drive()
        frames = w._playback_timeline()
        self.assertGreater(len(frames), 2)
        w.play_action.trigger()
        w._advance_playback()
        w._advance_playback()
        w.pause_action.trigger()
        paused = w._playback_position
        self.assertGreater(paused, 0)
        self.assertEqual(w._playback_position, paused)
        w.stop_action.trigger()
        self.assertEqual(w._playback_position, 0)

    def test_playback_holds_and_turns_wheels_at_a_full_stop(self):
        w = self.window
        self.drive()
        w._set_waypoint_focus(2)
        w.steering_panel.full_stop_button.click()
        w._waypoint_steering_changed(-15.0, False)
        self.settle()
        frames = w._playback_timeline()
        # Wheels turn in place while the vehicle stands at the stop.
        stop_pose = w._waypoint_pose_indices()[2]
        standing = [f for f in frames if abs(f[0] - (stop_pose - 1)) < 1e-9 or abs(f[0] - stop_pose) < 1e-9]
        self.assertGreater(len({round(f[1][0], 3) for f in standing}), 5)
        # Between frames the wheels never jump.
        steps = [abs(b[1][0] - a[1][0]) for a, b in zip(frames, frames[1:])]
        self.assertLess(max(steps), 3.0)
        marks = w._playback_marks()
        self.assertEqual([m.kind for m in marks], ["start", "through", "stop", "end"])
        w._playback_scale_seek(marks[2].frame)
        self.assertEqual(w._playback_position, marks[2].frame)
        self.assertEqual(w.playback_scale.position, marks[2].frame)

    def test_copy_path_duplicates_the_active_path(self):
        w = self.window
        self.drive()
        original = w.active_path
        w.copy_path_action.trigger()
        self.assertEqual(len(w.swept_paths), 2)
        copy = w.active_path
        self.assertNotEqual(copy.id, original.id)
        self.assertEqual(copy.points, original.points)
        w.undo_action.trigger()
        self.assertEqual(len(w.swept_paths), 1)

    def test_snapshot_frame_is_saved_and_undone(self):
        w = self.window
        self.place()
        w.snapshot_action.trigger()
        self.assertIsNotNone(w.snapshot_item)
        frame = w.snapshot_frame
        w._snapshot_changed((1.0, 2.0, 11.0, 9.0), False)
        w.undo_action.trigger()
        self.assertEqual(w.snapshot_frame, frame)
        w.redo_action.trigger()
        project = self.folder / "snap.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.load_drawing(str(project))
        self.assertEqual(w.snapshot_frame, (1.0, 2.0, 11.0, 9.0))
        self.assertTrue(w.snapshot_action.isChecked())

    def test_parking_lot_layouts_save_and_undo(self):
        from openarchsp.parking import ANGLED, PARALLEL, lot_geometry
        w = self.window
        for layout, angle, expected in ((None, None, 8), (ANGLED, 45.0, 5), (PARALLEL, None, 3)):
            if layout:
                w.parking_layout_combo.setCurrentIndex(w.parking_layout_combo.findData(layout))
            if angle:
                w.parking_angle_spin.setValue(angle)
            w.parking_lot_action.trigger()
            y = 10.0 * len(w.parking_lots)
            w._parking_clicked(0.0, y)
            w._parking_moved(20.0, y)
            w._parking_clicked(20.0, y)
            self.assertEqual(len(lot_geometry(w.parking_lots[-1], w.units_spin.value()).bays), expected)
        self.assertEqual(len(w.parking_lots), 3)
        w.lot_envelopes_action.setChecked(True)
        self.assertTrue(w.parking_items)
        w.undo_action.trigger()
        self.assertEqual(len(w.parking_lots), 2)
        project = self.folder / "parking.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.load_drawing(str(project))
        self.assertEqual([lot.layout for lot in w.parking_lots], ["90", ANGLED])

    def test_design_envelope_is_placed_with_a_protractor(self):
        from openarchsp.placement import ProtractorItem
        w = self.window
        w.design_envelope_action.trigger()
        self.assertEqual(w._envelope_stage, "position")
        w._parking_moved(10.0, 10.0)
        w._parking_clicked(10.0, 10.0)
        self.assertEqual(w._envelope_stage, "heading")
        w._parking_moved(10.0, 20.0)
        self.assertTrue(any(isinstance(item, ProtractorItem) for item in w.parking_items))
        w._parking_clicked(10.0, 20.0)
        self.assertEqual(len(w.envelope_templates), 1)
        self.assertAlmostEqual(w.envelope_templates[0].heading_deg, 90.0)
        self.assertFalse(w.view.parking_mode)
        project = self.folder / "envelope.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.undo_action.trigger()
        self.assertEqual(w.envelope_templates, [])
        w.load_drawing(str(project))
        self.assertEqual(w.envelope_templates[0].centre, (10.0, 10.0))

    def test_location_is_saved_with_the_project(self):
        from openarchsp.project_setup import LocationDialog, format_lot_plan
        w = self.window
        site = {"country": "Australia", "street": "21 Winifred Avenue", "locality": "Caringbah",
                "region": "NSW", "postcode": "2229", "lot": "12", "dp": "34567"}
        with patch.object(LocationDialog, "exec", return_value=QDialog.DialogCode.Accepted), \
                patch.object(LocationDialog, "site", return_value=site):
            w.location_action.trigger()
        self.assertEqual(w.site, site)
        self.assertEqual(format_lot_plan(site), "Lot 12 DP 34567")
        w.undo_action.trigger()
        self.assertIsNone(w.site)
        w.redo_action.trigger()
        project = self.folder / "site.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.load_drawing(str(project))
        self.assertEqual(w.site, site)

    def test_location_examples_are_only_placeholders(self):
        from openarchsp.project_setup import LocationDialog, format_lot_plan, split_lot_plan
        dialog = LocationDialog(self.window, None)
        for field in (dialog.street, dialog.lot, dialog.dp):
            self.assertEqual(field.text(), "")
            self.assertTrue(field.placeholderText().startswith("e.g. "))
        dialog.street.setText("5 Test Street")
        self.assertEqual((dialog.site()["lot"], dialog.site()["dp"]), ("", ""))
        # Older projects kept the lot and plan in one field.
        self.assertEqual(split_lot_plan({"lot": "Lot 12 DP 34567"}), ("12", "DP 34567"))
        self.assertEqual(format_lot_plan({"lot": "Lot 12 DP 34567"}), "Lot 12 DP 34567")

    def visible_groups(self):
        w = self.window
        return {title for (tab, title), widgets in w.ribbon_group_widgets.items()
                if tab == "Site" and not widgets[-1].isHidden()}

    def test_boundary_tool_selects_draws_finishes_and_discards(self):
        w = self.window
        handle = w.background_entities[0][0]
        idle = {"Site lines", "Parking lot", "AS 2890.1"}
        self.assertEqual(self.visible_groups(), idle)
        w.view.resetTransform()
        w.boundary_action.trigger()
        self.assertEqual(self.visible_groups(), {"Site lines", "Mode", "Draw"})
        self.assertTrue(w.view.pick_mode)
        w._pick_hovered(20.0, -20.0)       # on the drawing's diagonal line (scene y is down)
        self.assertEqual(w._pick_hover, ("underlay", handle))
        self.assertIsNotNone(w._pick_hover_item)
        w._pick_hovered(20.0, 200.0)
        self.assertIsNone(w._pick_hover_item)
        w._picked_at(20.0, -20.0)
        self.assertEqual(w.boundary_handles, {handle})
        w.sketch_actions["line"].trigger()
        w._sketch_clicked(0.0, 60.0)
        w._sketch_clicked(30.0, 60.0)
        self.assertTrue(w.sketch_elements[0].boundary)
        w.finish_mode_action.trigger()
        self.assertEqual(self.visible_groups(), idle)
        self.assertFalse(w.view.busy())
        # Boundaries are 2 px thicker than the underlay; lines from Draw match it.
        self.assertEqual([i.pen().widthF() for i in w.underlay_items], [3.0])
        self.assertEqual(w.sketch_items[0].pen().widthF(), 3.0)
        w.draw_lines_action.trigger()
        w._sketch_clicked(0.0, 80.0)
        w._sketch_clicked(30.0, 80.0)
        self.assertFalse(w.sketch_elements[1].boundary)
        self.assertEqual(w.sketch_items[1].pen().widthF(), 1.0)
        w.discard_mode_action.trigger()
        self.assertEqual(len(w.sketch_elements), 1)
        # Discarding Boundary puts back what was selected and unselected.
        w.boundary_action.trigger()
        w._picked_at(20.0, -20.0)
        self.assertEqual(w.boundary_handles, set())
        w.discard_mode_action.trigger()
        self.assertEqual(w.boundary_handles, {handle})
        # Boundary lines that were drawn stay boundaries in the saved project.
        project = self.folder / "boundary.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.load_drawing(str(project))
        self.assertTrue(w.sketch_elements[0].boundary)

    def test_drawn_line_becomes_a_boundary_when_selected(self):
        w = self.window
        w.view.resetTransform()
        w.draw_lines_action.trigger()
        w._sketch_clicked(0.0, 60.0)
        w._sketch_clicked(30.0, 60.0)
        w.finish_site_mode()
        w.boundary_action.trigger()
        w._picked_at(15.0, -60.0)
        self.assertTrue(w.sketch_elements[0].boundary)
        w._picked_at(15.0, -60.0)
        self.assertFalse(w.sketch_elements[0].boundary)

    def test_draw_pick_copies_underlay_lines(self):
        w = self.window
        w.view.resetTransform()
        w.draw_lines_action.trigger()
        w.sketch_actions["pick"].trigger()
        w._picked_at(20.0, -20.0)
        self.assertEqual([e.kind for e in w.sketch_elements], ["pick"])
        self.assertEqual(w.boundary_handles, set())
        w._pick_escape()                    # stops picking; Draw stays open
        self.assertEqual(w.site_mode, "draw")
        self.assertFalse(w.view.busy())

    def test_hide_and_reveal_elements(self):
        from PySide6.QtCore import QRectF
        w = self.window
        w.view.resetTransform()
        handle = w.background_entities[0][0]
        self.assertFalse(w.reveal_hidden_action.isEnabled())
        w.hide_elements_action.trigger()
        w._picked_in(QRectF(-1, -41, 42, 42))
        w.discard_mode_action.trigger()
        self.assertEqual(w.hidden_handles, set())
        w.hide_elements_action.trigger()
        w._picked_at(20.0, -20.0)
        self.assertEqual(w.hidden_handles, set())      # only once finished
        w.finish_mode_action.trigger()
        self.assertEqual(w.hidden_handles, {handle})
        self.assertFalse(any(not item.path().isEmpty() for item in w.background_items))
        # A hidden line cannot be picked by the other tools.
        w.boundary_action.trigger()
        w._picked_at(20.0, -20.0)
        self.assertEqual(w.boundary_handles, set())
        w.finish_site_mode()
        w.reveal_hidden_action.trigger()
        self.assertEqual(w.view.pale_lines[1][1].widthF(), 3.0)
        w._pick_hovered(20.0, -20.0)
        self.assertEqual(len(w.view.pale_lines), 3)
        self.assertFalse(w.view.grab().isNull())
        w._picked_at(20.0, -20.0)
        w.finish_mode_action.trigger()
        self.assertEqual(w.hidden_handles, set())
        self.assertIsNone(w.view.pale_lines)
        self.assertTrue(w.background_items)
        w.undo_action.trigger()
        self.assertEqual(w.hidden_handles, {handle})

    def test_starting_another_tool_finishes_the_site_tool(self):
        w = self.window
        w.view.resetTransform()
        w.hide_elements_action.trigger()
        w._picked_at(20.0, -20.0)
        w.parking_lot_action.trigger()
        self.assertEqual(w.site_mode, "")
        self.assertEqual(len(w.hidden_handles), 1)
        self.assertTrue(w.view.parking_mode)
        w.boundary_action.trigger()
        self.assertFalse(w.view.parking_mode)
        w.place_vehicle_action.trigger()
        self.assertEqual((w.site_mode, w.view.pick_mode, w.view.placement_stage), ("", False, "position"))

    def test_recent_files_are_listed_on_the_welcome_screen(self):
        w = self.window
        source = self.folder / "site.dxf"
        self.assertEqual([e["path"] for e in w._recent_files()], [str(source)])
        project = self.folder / "study.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w._show_start_screen()
        self.assertEqual([b.text().split("\n")[0] for b in w.start_screen.recent_buttons], ["study.oasp", "site.dxf"])
        w.start_screen.recent_buttons[1].click()
        self.assertEqual(w.drawing_path, source)
        self.assertEqual([Path(e["path"]).name for e in w._recent_files()], ["site.dxf", "study.oasp"])
        project.unlink()
        with patch.object(QMessageBox, "information") as told:
            w.open_recent(str(project))
        told.assert_called_once()
        self.assertEqual(len(w._recent_files()), 1)
        w.start_screen.clear_recent_button.click()
        self.assertEqual(w._recent_files(), [])

    def test_template_saves_to_the_vehicle_library(self):
        w = self.window
        geometry = w.vehicle_geometries["service-vehicle-8-8"]
        w.vehicle_combo.setCurrentIndex(w.vehicle_combo.findData("service-vehicle-8-8"))
        vehicle_id = w._save_template_to_library("My service truck", geometry)
        self.assertIn(vehicle_id, w.vehicle_definitions)
        self.assertGreaterEqual(w.vehicle_combo.findData(vehicle_id), 0)
        from openarchsp.project_setup import VehicleLibraryDialog
        dialog = VehicleLibraryDialog(w, w.vehicle_definitions, w.vehicle_geometries)
        self.assertEqual(dialog.table.rowCount(), len(w.vehicle_definitions))
        dialog.table.selectRow(dialog.ids.index(vehicle_id))
        dialog._use()
        self.assertEqual(dialog.chosen_id, vehicle_id)

    def test_pinning_fixes_the_steering_controls_on_the_sidebar(self):
        from PySide6.QtWidgets import QDockWidget
        w = self.window
        w.pin_steering_action.setChecked(True)
        self.assertFalse(w.steering_dock.isFloating())
        self.assertEqual(w.steering_dock.features(), QDockWidget.DockWidgetFeature.NoDockWidgetFeatures)
        w.pin_steering_action.setChecked(False)
        self.assertTrue(w.steering_dock.isFloating())

    def test_sketch_tools_draw_lines_arcs_and_fillets(self):
        w = self.window
        w.view.resetTransform()
        w.sketch_actions["line"].trigger()
        w._sketch_clicked(0.0, 0.0)
        w._sketch_clicked(10.0, 0.0)
        w._sketch_clicked(10.0, 10.0)            # chains on from the last end
        w._sketch_escape()
        w._sketch_escape()
        self.assertEqual([e.kind for e in w.sketch_elements], ["line", "line"])
        self.assertFalse(w.view.sketch_mode)
        w.sketch_actions["fillet"].trigger()
        a, b = w.sketch_elements
        w._sketch_clicked(5.0, 0.0)
        w._sketch_clicked(10.0, 5.0)
        w._sketch_clicked(8.0, 2.0)
        self.assertEqual(sorted(e.kind for e in w.sketch_elements), ["fillet", "line", "line"])
        w.cancel_sketch_tool()
        for tool, clicks in (("rect", [(20, 0), (25, 5)]), ("circle", [(30, 0), (32, 0)]),
                             ("arc_3pt", [(50, 0), (55, 0), (52, 2)]),
                             ("ellipse", [(60, 0), (64, 0), (60, 2)]),
                             ("ellipse_partial", [(70, 0), (74, 0), (72, 1)])):
            w.sketch_actions[tool].trigger()
            for x, y in clicks:
                w._sketch_clicked(float(x), float(y))
            w.cancel_sketch_tool()
        w.sketch_actions["spline"].trigger()
        for x, y in ((0, 20), (5, 25), (10, 20)):
            w._sketch_clicked(float(x), float(y))
        w._sketch_finished()
        w.cancel_sketch_tool()
        kinds = [e.kind for e in w.sketch_elements]
        for kind in ("rect", "circle", "arc_3pt", "ellipse", "ellipse_partial", "spline"):
            self.assertIn(kind, kinds)
        count = len(w.sketch_elements)
        w.undo_action.trigger()
        self.assertEqual(len(w.sketch_elements), count - 1)
        project = self.folder / "sketch.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.load_drawing(str(project))
        self.assertEqual(len(w.sketch_elements), count - 1)

    def test_selection_drives_the_parameters_sidebar_and_delete_key(self):
        from PySide6.QtCore import QEvent
        from PySide6.QtGui import QAction, QKeyEvent
        w = self.window
        self.assertIs(w.properties_stack.currentWidget(), w.properties_empty)
        w.sketch_actions["line"].trigger()
        w._sketch_clicked(0.0, 5.0)
        w._sketch_clicked(10.0, 5.0)
        w.cancel_sketch_tool()
        item = w.sketch_items[0]
        item.setSelected(True)
        self.assertIs(w.properties_stack.currentWidget(), w.element_page)
        w.view.keyPressEvent(QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_Delete, Qt.KeyboardModifier.NoModifier))
        self.assertEqual(w.sketch_elements, [])
        self.assertIs(w.properties_stack.currentWidget(), w.properties_empty)
        # Delete and Backspace act on the selection from any ribbon tab, and are nobody else's shortcut.
        shortcuts = [s.toString() for a in w.findChildren(QAction) for s in a.shortcuts()]
        self.assertEqual(shortcuts.count("Del"), 1)
        self.assertNotIn("Backspace", shortcuts)
        w.boundary_handles = {w.background_entities[0][0]}
        w._render_underlay_marks()
        w.underlay_items[0].setSelected(True)
        w.delete_action.trigger()
        self.assertEqual(w.boundary_handles, set())
        # Paths are selectable in the viewport.
        self.drive()
        w.view.scene.clearSelection()
        w.draw_action.setChecked(True)
        w.set_drawing_mode(True)
        count = len(w.route_points)
        w.view.keyPressEvent(QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_Backspace, Qt.KeyboardModifier.NoModifier))
        self.assertEqual(len(w.route_points), count - 1)
        w.undo_action.trigger()
        w.finish_route()
        w.view.scene.clearSelection()
        w.route_line_item.setSelected(True)
        self.assertEqual(w._selection_target(), ("path", w.active_path_id))
        self.assertIs(w.properties_stack.currentWidget(), w.properties_path)

    def test_parking_lot_grips_stretch_and_add_a_row(self):
        from openarchsp.parking import lot_geometry
        w = self.window
        w.parking_lot_action.trigger()
        w._parking_clicked(0.0, 0.0)
        w._parking_clicked(20.0, 0.0)
        lot = w.parking_lots[0]
        self.assertAlmostEqual(lot.end[0], 19.2)          # snapped to whole bays
        roles = {g.role for g in w.parking_grip_items}
        self.assertEqual(roles, {"start", "end", "drive_start", "drive_end", "plus"})
        w._lot_grip("end", QPointF(30.0, 0.0), True)
        w._lot_grip("end", QPointF(30.0, 0.0), False)
        self.assertEqual(lot_geometry(w.parking_lots[0], 1.0).count, 12)
        w._lot_grip("drive_end", QPointF(30.8 + 2.0, 2.9), False)
        self.assertAlmostEqual(w.parking_lots[0].drive_end_m, 4.0, places=1)
        w._lot_grip("drive_end", QPointF(29.0, 2.9), False)
        self.assertEqual(w.parking_lots[0].drive_end_m, 0.0)    # never shorter than the bays
        w._lot_grip("plus", QPointF(0, 0), False)
        self.assertTrue(w.parking_lots[0].opposite)
        self.assertEqual(len(lot_geometry(w.parking_lots[0], 1.0).bays), 24)
        w.undo_action.trigger()
        self.assertFalse(w.parking_lots[0].opposite)

    def test_deleted_lines_leave_the_scene_after_zooming(self):
        # Qt crashed on the next redraw when a deleted line stayed in its index.
        from openarchsp.drawing import new_scene
        from openarchsp.placement import HitPathItem
        view = QGraphicsView()
        self.addCleanup(view.deleteLater)
        scene = new_scene(view)
        view.setScene(scene)
        view.resize(800, 600)
        for column in range(40):
            for row in range(40):
                scene.addLine(column * 10, row * 10, column * 10 + 5, row * 10 + 5)
        area = QRectF(-500, -500, 1500, 1500)
        path = QPainterPath(QPointF(100, 200))
        path.lineTo(300, 205)
        for _ in range(3):
            view.resetTransform()
            view.scale(0.1, 0.1)
            line = HitPathItem(path, "path:test")
            scene.addItem(line)
            view.grab()
            self.assertIn(line, scene.items(area))
            view.scale(200, 200)
            scene.removeItem(line)
            self.assertNotIn(line, scene.items(area))
        self.assertEqual(self.window.view.scene.itemIndexMethod(), scene.itemIndexMethod())

    def test_signals_reach_undoable_methods_without_arguments(self):
        w = self.window
        errors = []
        with patch.object(sys, "excepthook", lambda *error: errors.append(error)):
            w.units_spin.setValue(w.units_spin.value() + 1.0)
            paths = len(w.swept_paths)
            w.copy_path_action.trigger()
        self.assertEqual(errors, [])
        self.assertEqual(len(w.swept_paths), paths + 1)

    def test_exported_paths_stay_on_a_millimetre_underlay(self):
        from ezdxf.bbox import extents
        w = self.window
        source = self.folder / "mm.dxf"
        drawing = ezdxf.new()
        drawing.units = 4
        drawing.header["$MEASUREMENT"] = 0
        drawing.modelspace().add_lwpolyline([(900000, 500000), (940000, 500000), (940000, 527000)])
        drawing.saveas(source)
        w.load_drawing(str(source))
        self.assertEqual(w.units_spin.value(), 1000.0)
        for x in (905000.0, 915000.0, 930000.0):
            w.add_route_point(x, 510000.0)
        w.finish_route()
        w.active_path.vehicle_stations.append(0.5)
        for base in (False, True):
            target = self.folder / f"out-{base}.dxf"
            w._save_route(str(target), include_base=base)
            made = ezdxf.readfile(target)
            self.assertEqual(made.units, 4)
            self.assertEqual(made.header["$MEASUREMENT"], 0)
            box = extents(made.modelspace())
            self.assertGreater(box.extmin.x, 890000)
            self.assertGreater(box.extmin.y, 490000)
            self.assertLess(box.extmax.x, 950000)
            self.assertLess(box.extmax.y, 530000)
            if not base:
                self.assertLess(made.header["$EXTMAX"][0], 950000)

    def test_zoom_to_extents_covers_all_work(self):
        w = self.window
        w._add_sketch([SketchElement.new("line", [(0, 0), (300, 0)])], "Line")
        bounds = w.view.work_bounds()
        self.assertGreaterEqual(bounds.right(), 300)
        self.assertLessEqual(bounds.top(), -40)
        w.view.scale(9, 9)
        centre = w.view.viewport().rect().center()
        QTest.mouseDClick(w.view.viewport(), Qt.MouseButton.MiddleButton, Qt.KeyboardModifier.NoModifier, centre)
        shown = w.view.mapToScene(w.view.viewport().rect()).boundingRect()
        self.assertTrue(shown.contains(bounds))
        self.assertLess(shown.width(), 400)

    def test_vehicle_on_route_previews_and_can_be_discarded(self):
        w = self.window
        self.drive()
        w.calculate_envelope()
        w.preview_pool.waitForDone()
        self.app.processEvents()
        mode = w.ribbon_group_widgets["Visualisation", "Mode"]
        self.assertTrue(all(widget.isHidden() for widget in mode))
        w.place_station_action.trigger()
        self.assertFalse(any(widget.isHidden() for widget in mode))
        route = w.simulation_result.steer_axle_path
        x, y = route[len(route) // 2]
        w.view.positionMoved.emit(x, y)
        self.assertTrue(w.station_preview_items)
        w.view.positionMoved.emit(x + 5000, y)
        self.assertFalse(w.station_preview_items)
        w.view.positionClicked.emit(x + 5000, y)
        self.assertEqual(w.active_path.vehicle_stations, [])
        w.view.positionClicked.emit(x, y)
        self.assertEqual(len(w.active_path.vehicle_stations), 1)
        table = w.element_page.widget().findChild(QTableWidget, "stationTable")
        self.assertEqual(table.item(0, 0).text(), "1")
        self.assertGreater(float(table.item(0, 1).text()), 0.0)
        # The vehicle stands where it was clicked.
        body = next(i for i in w.position_items if i.data(1) == "station:0")
        self.assertTrue(body.path().contains(QPointF(x, -y)))
        w.discard_stations_action.trigger()
        self.assertFalse(w.view.position_mode)
        self.assertEqual(w.active_path.vehicle_stations, [])
        self.assertFalse(w.place_station_action.isChecked())

    def test_snapshot_copies_a_png(self):
        w = self.window
        self.assertFalse(w.copy_snapshot_action.isVisible())
        w.snapshot_action.trigger()
        self.assertTrue(w.copy_snapshot_action.isVisible())
        w._snapshot_changed((0.0, 0.0, 40.0, 20.0), False)
        w.copy_snapshot_action.trigger()
        data = QApplication.clipboard().mimeData()
        self.assertTrue(data.hasImage())
        self.assertTrue(bytes(data.data("image/png")).startswith(b"\x89PNG"))
        image = data.imageData()
        self.assertAlmostEqual(image.width() / image.height(), 2.0, places=2)
        self.assertTrue(w.snapshot_item.isVisible())
        w.snapshot_action.trigger()
        self.assertFalse(w.copy_snapshot_action.isVisible())

    def test_length_boxes_show_and_change_sizes(self):
        import math
        w = self.window
        w.begin_site_mode("draw", tool="line")
        w._sketch_clicked(1.0, 30.0)
        w._sketch_moved(4.0, 34.0)
        box = w.dimension_boxes[0]
        self.assertEqual(box.text(), "5.000 m")
        self.assertTrue(box.isReadOnly())
        w._sketch_clicked(4.0, 34.0)
        w.finish_site_mode()
        self.assertTrue(box.isHidden())
        w.sketch_items[-1].setSelected(True)
        self.assertFalse(box.isHidden())
        self.assertFalse(box.isReadOnly())
        box.setText("10000 mm")
        box.returnPressed.emit()
        line = w.sketch_elements[-1]
        self.assertEqual(line.points[0], (1.0, 30.0))
        self.assertAlmostEqual(line.points[1][0], 7.0)
        self.assertAlmostEqual(line.points[1][1], 38.0)
        self.assertEqual(w.dimension_boxes[0].text(), "10.000 m")
        box.setText("nonsense")
        box.returnPressed.emit()
        self.assertAlmostEqual(w.sketch_elements[-1].length(), 10.0)
        w.undo_action.trigger()
        self.assertAlmostEqual(w.sketch_elements[-1].length(), 5.0)
        rect = SketchElement.build("rect", [(0, 0), (-4, 3)])
        self.assertEqual(rect.with_dimension("width", 6).controls[1], (-6, 3))
        self.assertEqual(rect.with_dimension("height", 5).controls[1], (-4, 5))
        circle = SketchElement.build("circle", [(0, 0), (0, 2)]).with_dimension("radius", 3)
        self.assertAlmostEqual(math.dist(circle.points[0], (0, 0)), 3.0)

    def test_space_turns_what_is_being_placed(self):
        w = self.window
        step = 5.0 / w.view.transform().m11()      # 5 px in drawing units
        w._placement_heading = 0.0
        w.begin_vehicle_placement()
        w._placement_moved(5.0, 5.0)
        QTest.keyClick(w.view, Qt.Key.Key_Space)   # before the first click
        w._placement_clicked(5.0, 5.0)
        w._placement_moved(5.0 + step, 5.0)        # a twitch of the pointer keeps it
        self.assertAlmostEqual(w._placement_heading, 45.0)
        QTest.keyClick(w.view, Qt.Key.Key_Space)
        w._placement_moved(5.0 + 2 * step, 5.0)
        self.assertAlmostEqual(w._placement_heading, 90.0)
        w._placement_moved(5.0 + 20 * step, 5.0)   # moving away turns it by pointer again
        self.assertAlmostEqual(w._placement_heading, 0.0)
        QTest.keyClick(w.view, Qt.Key.Key_Space)
        w._placement_clicked(5.0 + 20 * step, 5.0)
        self.assertAlmostEqual(w.active_path.start_heading_deg, 45.0)
        w.finish_route()
        w.design_envelope_action.trigger()
        w._parking_moved(12.0, 12.0)
        before = w._envelope_heading
        w._parking_clicked(12.0, 12.0)
        QTest.keyClick(w.view, Qt.Key.Key_Space)
        w._parking_clicked(12.0, 12.0)
        self.assertAlmostEqual(w.envelope_templates[-1].heading_deg, before + 45.0)

    def test_parking_lot_turns_in_steps(self):
        import math
        w = self.window
        keys = Qt.KeyboardModifier
        for pressed, expected in ((keys.NoModifier, 10.0), (keys.AltModifier, 11.3), (keys.ShiftModifier, 0.0)):
            with patch.object(QApplication, "keyboardModifiers", return_value=pressed):
                w.parking_lot_action.trigger()
                w._parking_clicked(0.0, 0.0)
                w._parking_moved(20.0, 4.0)
                w._parking_clicked(20.0, 4.0)
            x, y = w.parking_lots[-1].end
            self.assertAlmostEqual(math.degrees(math.atan2(y, x)), expected, places=1)
        # Stretching a freely turned row keeps its direction.
        w._selected_lot_id = w.parking_lots[1].id
        w._lot_grip("end", QPointF(30.0, -6.2), False)
        x, y = w.parking_lots[1].end
        self.assertAlmostEqual(math.degrees(math.atan2(y, x)), 11.3, places=1)

    def test_lot_envelope_follows_figure_5_2(self):
        from openarchsp.parking import ParkingLot, lot_geometry
        outline = lot_geometry(ParkingLot.new((0, 0), (2.4, 0)), 1.0).envelopes[0]
        xs = sorted({round(x, 3) for x, _y in outline})
        ys = sorted({round(y, 3) for _x, y in outline})
        self.assertEqual(xs, [-0.3, 0.0, 0.2, 0.25, 2.15, 2.2, 2.4, 2.7])
        self.assertEqual(ys, [0.0, 0.75, 1.75, 3.65, 4.2, 5.1, 5.4])

    def test_path_follows_a_picked_line(self):
        w = self.window
        w.view.resetTransform()
        w.sketch_actions["arc_3pt"].trigger()
        for x, y in ((0, 0), (20, 0), (10, 6)):
            w._sketch_clicked(float(x), float(y))
        w.cancel_sketch_tool()
        w.pick_path_action.trigger()
        w._picked_at(20.0, -0.0)
        self.assertGreater(len(w.route_points), 3)
        self.assertAlmostEqual(w.route_points[0][0], 20.0, places=3)
        self.assertFalse(w.view.pick_mode)

    def test_context_menus_offer_actions_for_each_element(self):
        w = self.window
        self.drive()
        w.parking_lot_action.trigger()
        w._parking_clicked(0.0, 30.0)
        w._parking_clicked(20.0, 30.0)
        w.sketch_actions["line"].trigger()
        w._sketch_clicked(0.0, 50.0)
        w._sketch_clicked(9.0, 50.0)
        w.cancel_sketch_tool()
        seen = {}
        lot_item = next(i for i in w.parking_items if i.flags() & i.GraphicsItemFlag.ItemIsSelectable)
        waypoint = next(i for i in w.view.scene.items() if type(i).__name__ == "WaypointItem")
        for item in (w.route_line_item, waypoint, lot_item, w.sketch_items[0]):
            menu = w.show_context_menu(item, QPointF(0, 0).toPoint(), run=False)
            seen[len(seen)] = [a.text() for a in menu.actions() if a.text()]
        self.assertIn("Delete path", seen[0])
        self.assertIn("Delete waypoint", seen[1])
        self.assertIn("Add row across the driveway", seen[2])
        self.assertIn("Delete line", seen[3])

    def test_sketch_snaps_squares_and_stretches(self):
        w = self.window
        w.view.resetTransform()
        self.assertNotIn("polygon_in", w.sketch_actions)
        # Snap onto the underlay's diagonal line end at (40, 40).
        w.sketch_actions["line"].trigger()
        w._sketch_clicked(39.5, 39.6)
        w._sketch_clicked(50.0, 40.3)
        w._sketch_escape()
        w._sketch_escape()
        line = w.sketch_elements[0]
        self.assertEqual(line.controls[0], (40.0, 40.0))
        # Ortho squares the second point up to the first.
        w.ortho_action.setChecked(True)
        w.sketch_actions["line"].trigger()
        w._sketch_clicked(0.0, 60.0)
        w._sketch_clicked(10.0, 63.0)
        w.cancel_sketch_tool()
        self.assertEqual(w.sketch_elements[-1].controls[1], (10.0, 60.0))
        w.ortho_action.setChecked(False)
        # Selecting a line shows its end points; dragging one stretches it.
        item = next(i for i in w.sketch_items if i.data(1) == f"sketch:{w.sketch_elements[-1].id}")
        w.view.scene.clearSelection()
        item.setSelected(True)
        self.assertEqual({g.role for g in w.sketch_grip_items}, {"0", "1"})
        w._sketch_grip("1", QPointF(20.0, -70.0), True)
        w._sketch_grip("1", QPointF(20.0, -70.0), False)
        self.assertEqual(w.sketch_elements[-1].controls[1], (20.0, 70.0))
        # Moving the whole line.
        item = next(i for i in w.sketch_items if i.data(1) == f"sketch:{w.sketch_elements[-1].id}")
        item.setPos(5.0, -5.0)
        w._sketch_body_moved(item)
        self.assertEqual(w.sketch_elements[-1].controls[0], (5.0, 65.0))
        # Circles show their centre; splines their control points.
        w.sketch_actions["circle"].trigger()
        w._sketch_clicked(80.0, 80.0)
        w._sketch_clicked(83.0, 80.0)
        w.cancel_sketch_tool()
        circle = w.sketch_elements[-1]
        next(i for i in w.sketch_items if i.data(1) == f"sketch:{circle.id}").setSelected(True)
        self.assertIn("centre", {g.role for g in w.sketch_grip_items})
        w._sketch_grip("centre", QPointF(90.0, -90.0), False)
        self.assertEqual(w.sketch_elements[-1].controls[0], (90.0, 90.0))
        w.sketch_actions["spline"].trigger()
        for x, y in ((0, 100), (5, 105), (10, 100)):
            w._sketch_clicked(float(x), float(y))
        w._sketch_finished()
        w.cancel_sketch_tool()
        spline = w.sketch_elements[-1]
        w.view.scene.clearSelection()
        next(i for i in w.sketch_items if i.data(1) == f"sketch:{spline.id}").setSelected(True)
        self.assertEqual({g.role for g in w.sketch_grip_items}, {"0", "1", "2"})

    def test_add_next_point_continues_a_finished_path(self):
        w = self.window
        self.place()
        w.add_route_point(15.0, 0.0)
        w.finish_route()
        self.assertFalse(w.view.drawing_mode)
        w.add_next_point_action.trigger()
        self.assertTrue(w.view.drawing_mode)
        w.add_route_point(25.0, 5.0)
        self.assertEqual(len(w.route_points), 3)

    def test_report_measures_each_path(self):
        from openarchsp.report import ReportDialog, ReportOptions, page_image, save_docx
        w = self.window
        self.drive()
        # Without a boundary there is nothing to conform to, whatever other lines are crossed.
        findings = w._path_findings(w.active_path, ReportOptions())
        self.assertEqual(findings.suggested_status(ReportOptions())[0], "Not assessed")
        self.assertEqual((findings.moves, findings.sequence), (1, "F"))
        self.assertIsNotNone(findings.image)
        w.boundary_action.trigger()
        w.sketch_actions["line"].trigger()
        w._sketch_clicked(-200.0, 300.0)
        w._sketch_clicked(200.0, 300.0)
        w.finish_site_mode()
        findings = w._path_findings(w.active_path, ReportOptions())
        self.assertIn("Site boundary", findings.key)
        self.assertGreater(findings.boundary_gap_m, 0)
        self.assertIn(("Boundary lines crossed", "No lines crossed"), findings.rows(ReportOptions()))
        # Too many moves or a small gap is noted, but only a crossing makes it non-conforming.
        strict = ReportOptions(max_moves=0, test_gap_m=1000.0)
        self.assertEqual(findings.suggested_status(strict)[0], "Conforming")
        self.assertEqual(findings.suggested_findings(strict).count("Note:"), 2)
        middle = w.route_points[len(w.route_points) // 2]
        w.boundary_action.trigger()
        w.sketch_actions["line"].trigger()
        w.snap_action.setChecked(False)
        w._sketch_clicked(middle[0] - 30.0, middle[1] - 1.0)
        w._sketch_clicked(middle[0] + 30.0, middle[1] + 1.0)
        w.finish_site_mode()
        findings = w._path_findings(w.active_path, ReportOptions())
        self.assertEqual(findings.lines_crossed, 1)
        self.assertEqual(findings.suggested_status(strict), ("Non-conforming", "NON-CONFORMING - BOUNDARY CROSSED"))
        captured = {}
        with patch.object(ReportDialog, "exec", lambda dialog: captured.setdefault("d", dialog) and 0):
            w.export_analysis_report()
        dialog = captured["d"]
        options = dialog.collect()
        self.assertFalse(page_image(options, dialog.paths[0], 1, 1, 800).isNull())
        target = self.folder / "report.docx"
        save_docx(target, options, dialog.paths)
        self.assertGreater(target.stat().st_size, 10_000)
        # An untouched suggestion follows new measurements; edited text is kept.
        w.sketch_elements = w.sketch_elements[:1]
        captured.clear()
        with patch.object(ReportDialog, "exec", lambda dialog: captured.setdefault("d", dialog) and 0):
            w.export_analysis_report()
        self.assertEqual(captured["d"].paths[0].status, "Conforming")
        captured["d"].path_tabs[0].text.setPlainText("Checked on site.")
        captured["d"].collect()
        captured.clear()
        with patch.object(ReportDialog, "exec", lambda dialog: captured.setdefault("d", dialog) and 0):
            w.export_analysis_report()
        self.assertEqual(captured["d"].paths[0].findings, "Checked on site.")

    def test_vehicles_placed_on_the_route_can_be_selected_and_deleted(self):
        w = self.window
        self.drive()
        w.calculate_envelope()
        w.preview_pool.waitForDone()
        self.app.processEvents()
        route = w.simulation_result.steer_axle_path
        w.place_station_action.trigger()
        for part in (0.3, 0.7):
            self.assertTrue(w.view.position_mode)
            w.view.positionClicked.emit(*route[int(len(route) * part)])
        self.assertEqual(len(w.active_path.vehicle_stations), 2)
        first, second = w.active_path.vehicle_stations
        # With the tool on, clicking a placed vehicle selects it instead of adding another.
        body = next(i for i in w.position_items if i.data(1) == "station:0")
        centre = body.path().boundingRect().center()
        w.view.positionClicked.emit(centre.x(), -centre.y())
        self.assertEqual(len(w.active_path.vehicle_stations), 2)
        self.assertEqual(w._selection_target(), ("station", "0"))
        self.assertEqual(w.vehicle_station_list.currentRow(), 0)
        self.assertIs(w.properties_stack.currentWidget(), w.element_page)
        # The selection survives a redraw; the list selects in the drawing.
        w._stations_changed()
        self.assertEqual(w._selection_target(), ("station", "0"))
        w.vehicle_station_list.setCurrentRow(1)
        self.assertEqual(w._selection_target(), ("station", "1"))
        item = next(i for i in w.position_items if i.data(1) == "station:1")
        menu = w.show_context_menu(item, QPointF(0, 0).toPoint(), run=False)
        self.assertIn("Delete vehicle position", [a.text() for a in menu.actions()])
        w.delete_action.trigger()
        self.assertEqual(w.active_path.vehicle_stations, [first])
        self.assertGreater(len(w.route_points), 1)
        w.undo_action.trigger()
        self.assertEqual(w.active_path.vehicle_stations, [first, second])

    def test_report_places_the_vehicle_at_every_full_stop(self):
        from openarchsp.report import ReportOptions
        w = self.window
        self.place((0.0, 0.0), (10.0, 0.0))
        for x, y in ((12.0, 0.0), (24.0, 4.0)):
            w.add_route_point(x, y)
        w.finish_route()
        w.active_path.full_stops = {1: 20.0}
        path = w.active_path
        findings = w._path_findings(path, ReportOptions())
        self.assertIn("Vehicle at full stops", findings.key)
        from openarchsp.project import PathPose, calculate_path
        geometry = w.vehicle_geometries[path.vehicle_id]
        settings = path.settings or w._settings()
        result, _ = calculate_path(path.points, geometry, settings, 1.0, False, path.reverse_segments,
                                   PathPose.of(path))
        placed = w._report_vehicles(path, result, geometry, settings, [1], ["F", "F"])
        self.assertEqual([label for label, _items in placed], ["Start", "Stop 1", "Finish"])
        # The wheels stand at the angle set for the stop.
        tips = [item.toolTip() for item, kind in placed[1][1] if kind == "wheel" and "steer" in item.toolTip()]
        self.assertEqual(len(tips), 2)
        self.assertTrue(all(14.0 < float(tip.split("·")[1].split("°")[0]) < 26.0 for tip in tips), tips)

    def test_autosave_and_logs(self):
        from openarchsp import logs
        w = self.window
        self.place()
        with patch.object(logs, "AUTOSAVE_DIR", self.folder / "autosave"), \
                patch("openarchsp.app.AUTOSAVE_DIR", self.folder / "autosave"):
            w.autosave()
        self.assertTrue(list((self.folder / "autosave").glob("*-autosave.oasp")))
        project = self.folder / "auto.oasp"
        with patch.object(QFileDialog, "getSaveFileName", return_value=(str(project), "")):
            self.assertTrue(w.save_editable_project())
        w.add_route_point(20.0, 0.0)
        before = project.stat().st_mtime_ns
        import time
        time.sleep(0.02)
        w.autosave()
        self.assertGreater(project.stat().st_mtime_ns, before)
        self.assertEqual(w._edit_state(), w._saved_state)

    def test_rubber_band_selection_is_the_idle_drag(self):
        from PySide6.QtWidgets import QGraphicsView
        self.assertEqual(self.window.view.dragMode(), QGraphicsView.DragMode.RubberBandDrag)

    def test_pinned_steering_has_a_fixed_height(self):
        w = self.window
        w.pin_steering_action.setChecked(True)
        w._fit_pinned_steering()
        self.assertEqual(w.steering_dock.minimumHeight(), w.steering_dock.maximumHeight())

    def test_light_mode_recolours_the_interface_and_drawing(self):
        from openarchsp import theme
        w = self.window
        self.place()
        w.theme_actions[theme.LIGHT].trigger()
        self.assertTrue(theme.is_light())
        self.assertNotIn("#1b1d20", w.styleSheet())
        self.assertGreater(w.view.backgroundBrush().color().lightness(), 200)
        w.theme_actions[theme.DARK].trigger()
        self.assertEqual(w.view.backgroundBrush().color().name(), "#1b1d20")


if __name__ == "__main__":
    unittest.main()
