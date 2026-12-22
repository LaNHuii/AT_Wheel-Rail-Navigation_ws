"""Offline tests, no nodes, devices or bags."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from gyro_replay import compensate, thickness


class TestGyro(unittest.TestCase):
    def setUp(self):
        self.t = np.arange(21, dtype=np.int64)*5_000_000 + 1_793_426_832_000_000_000
        self.pts = self.t[0] + np.array([90, 30, 100, 0, 47, 5])*1_000_000
        self.p = np.random.default_rng(40).normal(size=(len(self.pts),3))
        self.w = np.zeros((len(self.t),3))

    def test_identity(self):
        np.testing.assert_allclose(compensate(self.p,self.pts,self.t,self.w),self.p)

    def test_known_rotation_unordered_points(self):
        self.w[:] = [.1,-.3,.5]
        elapsed = (self.pts-self.t[0])*1e-9
        rot = Rotation.from_rotvec(elapsed[:,None]*self.w[0])
        local = rot.inv().apply(self.p)
        result = compensate(local,self.pts,self.t,self.w)
        np.testing.assert_allclose(result,rot[2].inv().apply(self.p),atol=1e-10)

    def test_partial_reference_and_noncommuting_axes(self):
        self.w[:,0] = np.linspace(0,2,len(self.t))
        self.w[:,1] = 1
        times = self.pts.copy()
        times[2] -= 1_000_000
        rotations = []
        for stamp in times:
            r = Rotation.identity()
            for j, (a,b) in enumerate(zip(self.t,self.t[1:])):
                if stamp<=a:
                    break
                r = r * Rotation.from_rotvec((self.w[j]+self.w[j+1])*.5*(min(b,stamp)-a)*1e-9)
            rotations.append(r)
        local = np.array([r.inv().apply(p) for p,r in zip(self.p,rotations)])
        result = compensate(local,times,self.t,self.w)
        np.testing.assert_allclose(result,rotations[2].inv().apply(self.p),atol=1e-10)

    def test_no_extrapolation_or_gaps(self):
        for remove in ([0],[-1],[3,4,5,6]):
            with self.assertRaises(ValueError):
                compensate(self.p,self.pts,np.delete(self.t,remove),np.delete(self.w,remove,axis=0))

    def test_bad_imu(self):
        self.w[1,2] = np.nan
        with self.assertRaises(ValueError):
            compensate(self.p,self.pts,self.t,self.w)
        self.t[0] = self.t[1]
        with self.assertRaises(ValueError):
            compensate(self.p,self.pts,self.t,np.zeros_like(self.w))

    def test_thickness_rigid_invariant(self):
        moved = Rotation.from_rotvec([.5,.6,.3]).apply(self.p)+[1,2,3]
        self.assertAlmostEqual(thickness(self.p),thickness(moved))


if __name__ == '__main__':
    unittest.main()
