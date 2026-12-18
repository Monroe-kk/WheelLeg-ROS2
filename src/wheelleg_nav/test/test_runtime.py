"""Regression checks for unpacked workspaces and delayed ROS feedback."""
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / 'src' / 'wheelleg_nav' / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from gait import phase_increment


class Runtime(unittest.TestCase):
    def test_feedback_barrier(self):
        t = 12.
        order = [.03, .19, .02, .19, -.02, .18, -.04, .18]
        feedback = [[t-.02] + [0]*13 + order[i:i+4] for i in (0, 4)]
        def dt():
            return phase_increment(t, t-.08, feedback, order, False)
        self.assertAlmostEqual(dt(), .010001)
        feedback[0][0] = t-.08
        self.assertEqual(dt(), 0.)
        feedback[0][0] = t
        feedback[1][17] += .025
        self.assertEqual(dt(), 0.)
        feedback[1][17] -= .025
        self.assertEqual(phase_increment(t,t-.01,feedback,order,True), 0.)
        self.assertAlmostEqual(phase_increment(t,t-.01,feedback,order[4:]+order[:4],True), .01)

    def test_model_paths(self):
        # spawn_entity may encode a non-ASCII filename as XML character
        # references. Resolve plugin paths from the gzserver work directory.
        with TemporaryDirectory(prefix='轮腿测试-') as folder:
            out = Path(folder)
            env = os.environ.copy()
            env.pop('ROUGH', None)
            for stage in ('map', 'nav'):
                if stage == 'nav':
                    (out/'deck.yaml').touch()
                subprocess.run([sys.executable, str(SCRIPTS/'scene.py'), folder],
                               cwd=ROOT, env=env, check=True)
                for name in ('survey.sdf','peer.sdf'):
                    sdf = ET.parse(out/name)
                    self.assertEqual(sdf.findtext('.//gains'), 'coefficient.txt')
                    self.assertEqual(sdf.findtext('.//logdir'), stage)
                    self.assertTrue((out/sdf.findtext('.//gains')).is_file())
                world = ET.parse(out/'deck.world')
                self.assertEqual(world.findtext('.//trace'),
                                 'idle.csv' if stage=='map' else 'mechanism.csv')
