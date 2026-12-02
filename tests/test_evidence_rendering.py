"""Keep platform rounding tolerance confined to SVG coordinates, not findings."""

import unittest
from scripts.sync_evidence import compare_svg_rendering

SVG = '<svg><text x="10" y="20">NY I-95</text><polyline fill="none" points="10.0,20.0 30.0,40.0"/></svg>'


class TestEvidenceRendering(unittest.TestCase):
    def test_one_svg_rounding_unit_is_accepted(self):
        self.assertAlmostEqual(compare_svg_rendering(SVG, SVG.replace('30.0,40.0', '30.1,40.0')), 0.1)
        self.assertEqual(compare_svg_rendering(SVG, SVG), 0)

    def test_larger_trace_changes_are_rejected(self):
        with self.assertRaises(ValueError):
            compare_svg_rendering(SVG, SVG.replace('30.0,40.0', '30.2,40.0'))

    def test_changed_labels_and_colors_are_rejected(self):
        for changed in (SVG.replace('NY I-95', 'different world'), SVG.replace('fill="none"', 'fill="red"')):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                compare_svg_rendering(SVG, changed)

    def test_missing_vertices_or_elements_are_rejected(self):
        for changed in (SVG.replace(' 30.0,40.0', ''), SVG.replace('<text x="10" y="20">NY I-95</text>', '')):
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                compare_svg_rendering(SVG, changed)
