import unittest
import numpy as np
from cross_session import yaw
from e09_motion import gyro_rotation, matrix, indices
from e09_audit import advance, classify, difference


class MotionTests(unittest.TestCase):
    def test_gyro_direction(self):
        ts = np.arange(21)*5_000_000
        w = np.tile([0.,0.,1.],(len(ts),1))
        np.testing.assert_allclose(gyro_rotation(0,ts[-1],ts,w),yaw(.1),atol=1e-9)

    def test_missing_imu(self):
        with self.assertRaises(ValueError):
            gyro_rotation(0,100_000_000,np.array([0,100_000_000]),np.zeros((2,3)))

    def test_query_coverage(self):
        ids = indices(1191)
        self.assertEqual(len(ids),402)
        self.assertTrue(set(np.linspace(6,1188,12,dtype=int))<=set(ids))
        self.assertLessEqual(max(np.diff(ids)),3)

    def test_frames_and_inverse(self):
        a = matrix(yaw(.3),[1,2,3])
        b = matrix(yaw(-.4),[3,4,5])
        m = matrix(yaw(.9),[-2,3,0])
        np.testing.assert_allclose(advance(m@a,a,b),m@b,atol=1e-9)
        np.testing.assert_allclose(advance(m@b,b,a),m@a,atol=1e-9)

    def test_segment(self):
        from e09_segments import compare
        a = matrix(yaw(np.pi/2),[1,2,3])
        b = matrix(yaw(0),[4,0,0])
        np.testing.assert_allclose(compare(a,a@b,np.eye(4),b,5),[4,5,-1,0,0],atol=1e-9)

    def test_wrap(self):
        self.assertAlmostEqual(difference(matrix(yaw(np.pi),[0]*3),
                                          matrix(yaw(-np.pi),[0]*3))[1],0)

    def test_conflict_requires_agreement(self):
        a = np.eye(4)
        b = matrix(yaw(0),[30,0,0])
        self.assertEqual(classify(b,(a,.9),(a,.95)),'conflict')
        self.assertEqual(classify(b,(b,.9),(a,.95)),'tracks_disagree')
        self.assertEqual(classify(b,(a,.5),(a,.95)),'weak_track')
        self.assertEqual(classify(a,(a,.9),(a,.95)),'consistent')
        self.assertEqual(classify(matrix(yaw(1),[0]*3),(a,.9),(a,.9)),'conflict')


if __name__=='__main__':
    unittest.main()
