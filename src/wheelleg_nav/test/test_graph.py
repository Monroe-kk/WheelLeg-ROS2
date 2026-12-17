"""Offline checks for the two captured ROS graphs. No ROS installation required."""
import json
from pathlib import Path
import re
import sys
import unittest
import xml.etree.ElementTree as ET

GRAPH = Path(__file__).resolve().parents[1] / 'graph'
sys.path.insert(0, str(GRAPH))
from diagrams import BOARDS, missing, rows, svg
sys.path.pop(0)


def captured(phase):
    return json.loads((GRAPH / 'example' / phase / 'graph.json').read_text(encoding='utf-8'))


class GraphTest(unittest.TestCase):
    def test_late_pose_publisher(self):
        nav = captured('nav')
        nav['/initialpose']['pub'].remove('/inspection')
        self.assertEqual(missing('nav', nav), [
            'nav/navigation  /inspection → /initialpose → /amcl'])
        nav['/initialpose']['pub'].append('/inspection')
        self.assertEqual(missing('nav', nav), [])

    def test_both_receivers_are_required(self):
        nav = captured('nav')
        nav['/coupled']['sub'].remove('/peer/peer_balance')
        self.assertEqual(missing('nav', nav), [
            'nav/docking  /inspection_coupler → /coupled → /peer/peer_balance'])

    def test_mapping_is_independent_of_nav(self):
        mapping = captured('map')
        self.assertEqual(missing('map', mapping), [])
        self.assertTrue(missing('nav', mapping))

    def test_example_is_reproducible(self):
        for key, _, title, _, _, spec in BOARDS:
            with self.subTest(key=key):
                drawing = svg(title, rows(spec))
                self.assertEqual(drawing, (GRAPH / 'example' / (key + '.svg')).read_text(encoding='utf-8'))
                ET.fromstring(drawing)

    def test_orthogonal_wires_without_crossings(self):
        for key, _, title, _, _, spec in BOARDS:
            with self.subTest(key=key):
                diagram = ET.fromstring(svg(title, rows(spec)))
                horiz, vert = [], []
                for wire in diagram.findall('.//{*}path[@stroke-linecap]'):
                    start_x, start_y, end_x, end_y = map(int, re.findall(r'-?[0-9]+', wire.get('d')))
                    if start_y == end_y:
                        horiz.append((start_y, start_x, end_x))
                    else:
                        self.assertEqual(start_x, end_x)
                        vert.append((start_x, start_y, end_y))
                self.assertGreater(len(horiz), 0)
                for y, left, right in horiz:
                    for x, top, bottom in vert:
                        self.assertFalse(left < x < right and top < y < bottom, (key, x, y))


if __name__ == '__main__':
    unittest.main()
