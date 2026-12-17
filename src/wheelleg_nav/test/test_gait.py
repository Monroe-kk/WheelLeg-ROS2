import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from gait import targets,ORDER
from terrain import grade,EDGE,START,PITCH,N,RISE
from footprint import margin,ground

class Gait(unittest.TestCase):
    def test_phase_and_lift(self):
        self.assertEqual(ORDER,(1,2,0,3))
        for i,(foot,name) in enumerate(zip(ORDER,['RR','FL','RL','FR'])):
            coords,phase,_=targets(1.72*i+1.1,.1,[(0,0)]*4,[.19,.19])
            self.assertEqual(phase,name)
            self.assertAlmostEqual(coords[2*foot+1],.158)
            self.assertEqual(sum(z<.18 for z in coords[1::2]),1)

    def test_wall_registration(self):
        from types import SimpleNamespace
        from gait import wall
        from terrain import WALL
        for down in (False,True):
            theta=.063
            t=np.linspace(-.12,.12,21)
            scan=SimpleNamespace(angle_min=-.12,angle_max=.12,ranges=(WALL-8.3)/np.cos(theta+t))
            node=SimpleNamespace(aft=scan,bow=scan,landing=scan,stern=scan,inertia=[[0.]*18]*2)
            for robot in (0,1):np.testing.assert_allclose(wall(node,down,robot),[8.3,theta],atol=1e-6)

    def test_steering_continuity(self):
        for trot in (False,True):
            for turn in (-.046,.046):
                for t in [0.,3.6 if trot else 7.48]:
                    args=(t,.1,[(0,0)]*4,[.19,.19],trot)
                    np.testing.assert_allclose(targets(*args,turn)[0],targets(*args)[0],atol=1e-7)

    def test_trot(self):
        for t,feet in [(1.1,'RR+FL'),(2.8,'RL+FR')]:
            coords,phase,_=targets(t,.1,[(0,0)]*4,[.19,.19],True)
            self.assertEqual(phase,feet)
            self.assertEqual(sum(z<.18 for z in coords[1::2]),2)

    def test_levels_and_reach(self):
        self.assertEqual(N,7)
        self.assertAlmostEqual(grade(8.4),.35)
        for down in (True,False):
            last=[]
            for n in range(21):
                x=START+(21-n if down else n)*.1
                d=-.1 if down else .1
                self.assertAlmostEqual(grade(x),ground(x))
                terrain=[(grade(x+j),grade(x+j+d)) for j in ([0,0,-.6,-.6] if down else [-.6,-.6,0,0])]
                start=targets(0,.1,terrain,[.199,.19],not down)[0]
                if last:np.testing.assert_allclose(start,last,atol=1e-7)
                for t in np.linspace(0,7.48 if down else 3.6,160):
                    last=targets(t,.1,terrain,[.199,.19],not down)[0]
                    self.assertLess(max(np.hypot(last[::2],last[1::2])),.294)
                    self.assertGreater(min(last[1::2]),.076)
        self.assertAlmostEqual(EDGE,6.4)

    def test_long_descent_reach(self):
        # FL used to require 300.5 mm in the middle of the staircase.
        # Check both steering limits and the entire front-to-back transfer.
        for n in range(2,21,2):
            x=START+(21-n)*.1
            heights=[(grade(x+j), grade(x+j-.1)) for j in (0,0,-.6,-.6)]
            for turn in (-.046,.046):
                for t in np.linspace(0,7.48,201):
                    a=targets(t,.124,heights,[.198,.19],turn=turn)[0]
                    self.assertLess(max(np.hypot(a[::2],a[1::2])),.294)
                    self.assertGreater(min(a[1::2]),.076)
                    self.assertLess(max(a[1::2]),.26)

    def test_four_bar(self):
        from detail import moving_legs
        import xml.etree.ElementTree as ET
        sdf=ET.fromstring('<sdf><model><link name="base_footprint"><collision/><collision/></link>'+''.join(
            f'<link name="wheel{s}"><collision><pose/><geometry><sphere><radius/></sphere></geometry></collision></link><joint name="wheel{s}_drive"><parent/></joint>' for s in 'lr')+'</model></sdf>')
        moving_legs(sdf)
        for s in 'lr':
            def xy(name):
                return np.fromstring(sdf.findtext(f"model/link[@name='{s}_{name}']/pose"),sep=' ')[[0,2]]
            A,B,D=map(xy,['upper','tie','shank'])
            C=B+D-A
            E=np.array([0,.065])
            for (u,v),mm in zip([(A,B),(B,C),(C,D),(D,A),(D,E)],[86,154,86,154,144]):
                self.assertAlmostEqual(np.linalg.norm(u-v)*1000,mm)
            self.assertAlmostEqual(np.dot(D-C,E-D)/(.086*.144),np.cos(np.pi/9))
            self.assertIsNotNone(sdf.find(f"model/joint[@name='{s}_loop']"))

    def test_signed_support(self):
        tri=np.array([[[0.,0.],[1,0],[0,1]]])
        self.assertGreater(margin(np.array([[.2,.2]]),tri)[0],0)
        self.assertLess(margin(np.array([[.7,.7]]),tri[:,::-1])[0],0)
