import unittest
import numpy as np
from rectangle_route import swept,search
from e09_sequence import lattice
from return_route import visibility


class ReplayTests(unittest.TestCase):
    def test_crossed_cell(self):
        c=np.array([[.9,0],[.9,.7],[.9,.45]])
        self.assertEqual(swept(c,np.zeros(2),np.array([2.,0.]),0.,np.array([.46,.4]),0.).tolist(),
                         [True,False,True])

    def test_heading_matters(self):
        c=np.array([[.5,0]])
        self.assertTrue(swept(c,np.zeros(2),np.zeros(2),0.,np.array([.46,.4]),0.)[0])
        self.assertFalse(swept(c,np.zeros(2),np.zeros(2),np.pi/2,np.array([.46,.4]),0.)[0])

    def test_no_teleport(self):
        x=np.zeros((8,11,11))
        x[:,1,1]=.8
        x[3,9,9]=1.
        self.assertTrue((lattice(x,.05)==1).all())

    def test_unknown_not_free(self):
        v=np.zeros((2,2,6))
        v[0,0,0]=15
        v[0,1,2]=10
        self.assertEqual(visibility(v,.18).tolist(),[[254,0],[205,205]])

    def test_blocked_rectangle(self):
        g=np.full((60,50),254,np.uint8)
        g[30,:]=205
        self.assertIsNone(search(g,np.zeros(2),0.,np.array([.46,.4]),.08,
                                 np.array([1.,1.]),np.array([4.,1.])))


if __name__=='__main__':
    unittest.main()
