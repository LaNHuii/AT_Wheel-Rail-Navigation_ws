import unittest
import numpy as np
from e05_plan import costs, plan, verify, radius, project


class PlanningTests(unittest.TestCase):
    def setUp(self):
        self.grid = np.full((90,70),254,np.uint8)
        self.grid[[0,-1],:] = 205
        self.grid[:,[0,-1]] = 205
        self.a,self.b = np.array([15,35]),np.array([75,35])
        self.r = radius()

    def test_unknown_barrier(self):
        self.grid[45,:] = 205
        for i in range(2):
            self.assertFalse(len(plan(costs(self.grid,self.r),self.a,self.b,i)))

    def test_detour_then_restore(self):
        for i in range(2):
            direct = plan(costs(self.grid,self.r),self.a,self.b,i)
            blocked = self.grid.copy()
            blocked[41:49,30:40] = 0
            self.assertEqual(verify(direct,blocked,self.a,self.b,self.r)[0],'clearance_failed')
            detour = plan(costs(blocked,self.r),self.a,self.b,i)
            state,length,margin = verify(detour,blocked,self.a,self.b,self.r)
            self.assertEqual(state,'checked')
            self.assertGreater(length,6.)
            self.assertGreater(margin,0.)
            np.testing.assert_allclose(plan(costs(self.grid,self.r),self.a,self.b,i),direct)

    def test_vehicle_cannot_cross_narrow_door(self):
        self.grid[45,:] = 0
        self.grid[45,30:40] = 254
        for i in range(2):
            self.assertFalse(len(plan(costs(self.grid,self.r),self.a,self.b,i)))

    def test_projection_preserves_unknown_and_obstacle(self):
        h = np.zeros((40,40,80),np.uint16)
        h[10:30,10:30,20] = 10
        h[20,20,25] = 6
        for _,g in project(h):
            self.assertEqual(g[0,0],205)
            self.assertEqual(g[20,20],0)
            self.assertEqual(g[15,15],254)

    def test_between_waypoints_and_bad_endpoint(self):
        self.grid[45,35] = 0
        path = np.array([self.a,self.b])
        self.assertEqual(verify(path,self.grid,self.a,self.b,self.r)[0],'clearance_failed')
        self.assertEqual(verify(path[::-1],self.grid,self.a,self.b,self.r)[0],'bad_endpoint')


if __name__=='__main__':
    unittest.main()
