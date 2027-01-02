import math
import tempfile
import unittest
from dataclasses import replace
from pathlib import Path

import ezdxf

from openarchsp.drawing import prepare_section
from openarchsp.section import BOUNDARY, GROUND, OVERHEAD, STANDARD_PROFILES, Section, analyse
from openarchsp.sketch import SketchElement


def section(ground, overhead=None, boundary=None, **changes):
    made = Section("test", "test.dxf", 1000.0)
    for role, points in ((GROUND, ground), (OVERHEAD, overhead), (BOUNDARY, boundary)):
        if points:
            made = made.with_line(role, SketchElement.new("polyline", [(x * 1000, z * 1000) for x, z in points]))
    return replace(made, **changes)


class SectionAnalysisTests(unittest.TestCase):
    def test_flat_ground_leaves_the_template_clearance(self):
        result = analyse(section([(0, 0), (30, 0)], [(0, 2.4), (30, 2.4)]))
        self.assertAlmostEqual(result.under.gap_m, 0.12, places=4)
        self.assertAlmostEqual(result.overhead.gap_m, 0.2, places=4)
        self.assertTrue(result.conforms)
        self.assertEqual(result.grades, ())

    def test_sharp_summit_scrapes_between_the_wheels(self):
        # Level, then down at 1 in 4: with the wheels evenly either side of the
        # crest it stands (L/2)·tan(θ/2) above the line between them.
        result = analyse(section([(0, 0), (20, 0), (40, -5)]))
        theta = math.atan(0.25)
        crest = 3.05 / 2 * math.tan(theta / 2)
        self.assertLess(result.under.gap_m, 0)
        self.assertAlmostEqual(result.under.gap_m, 0.12 - crest, delta=0.003)
        self.assertEqual(result.under.part, "between the wheels")
        self.assertFalse(result.conforms)
        self.assertTrue(result.grades[0].too_sharp)

    def test_grades_within_the_limits(self):
        for after, sharp in ((-0.12, False), (-0.13, True), (0.145, False), (0.16, True)):
            with self.subTest(after=after):
                result = analyse(section([(0, 0), (20, 0), (40, 20 * after)]))
                self.assertEqual(result.grades[0].too_sharp, sharp)
                self.assertAlmostEqual(result.steepest, after, places=3)

    def test_steep_sag_scrapes_the_longer_overhang(self):
        result = analyse(section([(0, 0), (20, 0), (40, 7)]))
        self.assertEqual(result.under.part, "rear overhang")
        self.assertLess(result.under.gap_m, 0)

    def test_facing_swaps_the_overhangs(self):
        ground = [(19, 0), (22.2, 0), (40, 6)]
        right, left = (analyse(section(ground, facing=facing)) for facing in (1, -1))
        self.assertAlmostEqual(right.left_wheel[0][0], left.left_wheel[0][0])
        self.assertNotEqual(right.swept.bounds, left.swept.bounds)

    def test_headroom_in_a_sag_is_less_than_at_either_end(self):
        # A beam over the bottom of a ramp, clear by 2.2 m measured plumb at the sag.
        result = analyse(section([(0, 3), (20, 0), (40, 0)], [(19.5, 2.25), (22, 2.25)]))
        self.assertLess(result.overhead.gap_m, 0.05)
        self.assertFalse(result.conforms)

    def test_boundary_lines_must_not_be_touched(self):
        flat = [(0, 0), (30, 0)]
        self.assertFalse(analyse(section(flat, boundary=[(15, 2.5), (15, 2.0)])).conforms)
        self.assertTrue(analyse(section(flat, boundary=[(15, 2.5), (15, 2.3)])).conforms)

    def test_result_does_not_depend_on_the_drawing_units_or_line_direction(self):
        ground = [(0, 0), (20, 0), (40, -4)]
        a = analyse(section(ground))
        b = analyse(section(ground[::-1]))
        self.assertAlmostEqual(a.under.gap_m, b.under.gap_m, places=6)

    def test_wheels_roll_over_a_kerb(self):
        truck = next(p for p in STANDARD_PROFILES.values() if not p.template)
        result = analyse(section([(0, 0), (20, 0), (20, 0.15), (40, 0.15)], profile=truck))
        steps = abs(result.left_wheel[1:, 1] - result.left_wheel[:-1, 1])
        self.assertLess(steps.max(), 0.12)     # it climbs round the wheel, not in one jump

    def test_useful_errors(self):
        with self.assertRaisesRegex(ValueError, "ground"):
            analyse(Section("test", "test.dxf", 1000.0))
        with self.assertRaisesRegex(ValueError, "wheelbase"):
            analyse(section([(0, 0), (2, 0)]))

    def test_curved_polylines_and_blocks_are_read(self):
        with tempfile.TemporaryDirectory() as folder:
            source, target = Path(folder, "a.dxf"), Path(folder, "b.dxf")
            drawing = ezdxf.new()
            block = drawing.blocks.new("RAMP")
            block.add_lwpolyline([(0, 0, 0, 0, 1), (10, 0)], format="xyseb")      # a half circle
            drawing.modelspace().add_blockref("RAMP", (5, 5))
            drawing.saveas(source)
            _header, _shapes, entities = prepare_section(source, target, lambda *_: None)
            bounds = entities[0][1].boundingRect()
            self.assertAlmostEqual(bounds.width(), 10, places=2)
            self.assertAlmostEqual(bounds.height(), 5, places=2)
            self.assertTrue(target.is_file())

    def test_round_trip(self):
        made = section([(0, 0), (30, 0)], [(0, 2.4), (30, 2.4)], facing=-1)
        self.assertEqual(Section.from_dict(made.to_dict(), "test.dxf"), made)


if __name__ == "__main__":
    unittest.main()
