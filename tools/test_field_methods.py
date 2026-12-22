"""Offline adapter tests. Run after build_field_registration.sh."""
from types import SimpleNamespace
import unittest
import numpy as np
from adaptive_rail import choose_window, support
from cross_session import Native, VoxelSearch, decision, level_rotation, yaw


class FieldTest(unittest.TestCase):
    def test_window(self):
        t = np.arange(101)*5_000_000
        starts = t[::20][:-1]
        for speed,sufficient,expected in [(0,False,5),(0,True,3),(.2,False,3),(1,True,1)]:
            w = np.zeros((101,3))
            w[:,1] = speed
            self.assertEqual(choose_window(starts,t[-1],t,w,sufficient),expected)

    def test_rail_support(self):
        xy = np.linspace(.25,1.8,45)
        r = SimpleNamespace(detected=True,heading=0.,lateral_error=0.,spacing=.55)
        r.candidate_points = np.column_stack((np.tile(xy,2),np.repeat([-.275,.275],45)))
        self.assertTrue(support(r))
        r.candidate_points[45:,0] = np.repeat([.25,1.8],[25,20])
        self.assertFalse(support(r))

    def test_level(self):
        for a in ([0,0,-1],[0,0,1],[.1,.3,.8]):
            np.testing.assert_allclose(level_rotation(a)@a,[0,0,np.linalg.norm(a)],atol=1e-8)

    def test_ambiguity(self):
        a = (.95,0,np.eye(3),np.zeros(3))
        b = (.91,1,np.eye(3),np.array([4,0,0]))
        self.assertEqual(decision([a,b])[0],'ambiguous')
        self.assertEqual(decision([a])[0],'uncompared')
        self.assertEqual(decision([])[0],'no_fit')
        self.assertEqual(decision([a,(.5,*b[1:])])[0],'review')

    def test_polar_rotation(self):
        api = Native()
        q = np.random.default_rng(3).uniform([-7,-4,.2],[7,4,3],(700,3))
        d = api.descriptor(q)
        db = np.array([api.descriptor(q@yaw(np.pi/3).T)])
        distance,score,angle = api.rank(d,db)[0]
        self.assertAlmostEqual(distance,0)
        self.assertAlmostEqual(score,1)
        self.assertAlmostEqual(angle,np.pi/3)

    def test_voxel(self):
        p = np.random.default_rng(4).uniform([.5,-3,.5],[6,3,2],(360,3))
        a = np.array([3.,1.,0.])
        poses = np.array([[12,5,0,0],[*a,0]])
        j,r = VoxelSearch(p@yaw(np.pi/2).T+a,poses).proposals(p)[0]
        self.assertEqual(j,1)
        np.testing.assert_allclose(r,yaw(np.pi/2),atol=1e-7)

    def test_gicp(self):
        api = Native()
        p = np.random.default_rng(11).normal(size=(800,3))
        self.assertIsNone(api.refine(p[:25],p))
        dst = p@yaw(.03).T+[.04,-.02,.06]
        r,t = api.refine(p,dst)
        np.testing.assert_allclose(p@r.T+t,dst,atol=.005)


if __name__=='__main__':
    unittest.main()
