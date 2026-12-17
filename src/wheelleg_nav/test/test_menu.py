"""Dry runs must stay usable on a machine with no ROS installation."""
import subprocess
import unittest
from pathlib import Path

root = Path(__file__).resolve().parents[3]


class DemoMenu(unittest.TestCase):
    def preview(self, *args):
        return subprocess.check_output(['bash', str(root/'demo.sh'), *args, '--dry-run'],
                                       cwd=root.parent, text=True)

    def test_pair(self):
        cmd = self.preview('1','--saved','--view','full')
        self.assertIn('--both --saved --gui --rviz',cmd)
        self.assertIn('show_graph.sh --live',cmd)

    def test_scene_choices(self):
        for job, flags in [('2','--map-from maps/deck'), ('3','--rough --map-from maps/port')]:
            self.assertIn(flags,self.preview(job,'--saved','--view','batch'))
        self.assertIn('--map-only --rough',self.preview('4','--scene','port'))

    def test_comparisons(self):
        self.assertIn('--trial visual --gui',self.preview('5','--mode','visual','--view','gz'))
        self.assertIn('--compare',self.preview('6'))
        runs = self.preview('7','--probe','all','--view','batch')
        for flag in ['--solo','--probe wheels','--rough --map-from maps/port','stair_controls.py']:
            self.assertIn(flag,runs)
        self.assertNotIn('--probe rigid',runs)

    def test_offline(self):
        self.assertIn('show_graph.sh',self.preview('8'))
        self.assertIn('docs/index.html',self.preview('9'))

    def test_bad_view(self):
        rc=subprocess.run(['bash',str(root/'demo.sh'),'2','--view','bad','--dry-run'],
                          capture_output=True)
        self.assertEqual(rc.returncode,2)
