"""Run with ROS Humble sourced. Does not require a graphics context."""
import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from coupler import ik, fk, rx, ry, rz, Relative, eta, W

class Kinematics(unittest.TestCase):
    def test_assembly_branch(self):
        np.testing.assert_allclose(ik(np.eye(3)),[0,0,0],atol=1e-10)
        np.testing.assert_allclose(ik(rx(.525)),[.525]*3,atol=1e-10)
        for roll in [0,.25,.525]:
            for pitch in np.linspace(-.13,.13,9):
                for yaw in np.linspace(-.13,.13,9):
                    R=rz(yaw)@ry(pitch)@rx(roll)
                    q=ik(R)
                    for j,ang in enumerate(eta+q):
                        axis=rx(ang)@np.array([.5,np.sqrt(.75),0])
                        self.assertAlmostEqual(axis@(R@W[j]),0,places=8)
                    np.testing.assert_allclose(fk(q),R,atol=1e-6)

    def test_reject_singular_or_limited(self):
        with self.assertRaises(ValueError):ik(ry(np.pi/2))
        with self.assertRaises(ValueError):ik(rx(1.2))

    def test_relative_twists(self):
        ekf=Relative()
        z=np.array([.7,.0,.0,.0,.0,.0])
        a,b=[0,0,0,.12,0],[0,0,0,.02,0]
        ekf.update(1.,z,a,b,0.)
        value=ekf.update(1.1,z,a,b,0.)
        self.assertTrue(.69<value[0]<.7)
        self.assertGreater(np.linalg.eigvalsh(ekf.P).min(),0.)

if __name__=='__main__':unittest.main()
