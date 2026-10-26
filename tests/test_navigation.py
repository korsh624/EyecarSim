import math
import unittest

import numpy as np

from eyecar_sim import Simulator, Arduino
from eyecar_sim.navigation import Navigator, NavigationError, RoadMap


class NavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = Simulator()
        cls.road = RoadMap(cls.base)

    def setUp(self):
        self.sim = Simulator()
        self.sim.load('scenes/default.json')
        self.robot = Arduino(simulator=self.sim)
        self.nav = Navigator.__new__(Navigator)
        self.nav.map = self.road
        self.nav.path,self.nav.goal = None,None
        self.nav.active,self.nav.index = False,0

    def test_destinations_across_real_track(self):
        for goal in ((7.5,2),(6,5.4),(.5,4.5),(5.2,3)):
            with self.subTest(goal=goal):
                self.sim.load('scenes/default.json')
                self.nav.start(self.sim,self.robot,*goal)
                self.assertGreater(self.nav.length,1)
                for pose in self.nav.path:
                    self.assertTrue(self.road.body_fits(*pose,self.sim))
                for _ in range(6000):
                    if not self.nav.active: break
                    self.nav.update(self.sim,self.robot,1/30)
                    self.sim.step(1/30)
                    self.assertFalse(self.sim.collision)
                self.assertEqual(self.nav.status,'Цель достигнута')
                for _ in range(20): self.sim.step(1/30)
                self.assertAlmostEqual(self.sim.speed,0.)
                self.assertLess(np.linalg.norm(np.array([self.sim.x,self.sim.y])-self.nav.path[-1,:2]),.10)

    def test_invalid_goal_and_invalid_start(self):
        for point in ((-1,2),(9,3),(3.5,2)):
            with self.assertRaises(NavigationError):
                self.nav.start(self.sim,self.robot,*point)
        self.sim.reset(3.5,2)
        with self.assertRaises(NavigationError): self.nav.start(self.sim,self.robot,6,.5)
        self.assertFalse(self.nav.active)
        self.assertEqual(self.sim.pwm,1500)

    def test_cancel_and_new_obstacle(self):
        self.nav.start(self.sim,self.robot,6,.5)
        self.nav.update(self.sim,self.robot,1/30)
        self.assertGreater(self.sim.pwm,1500)
        self.nav.cancel(self.robot)
        self.assertFalse(self.nav.active)
        self.assertEqual(self.sim.pwm,1500)
        self.nav.start(self.sim,self.robot,6,.5)
        self.sim.add_object('stop',self.sim.x+.1,self.sim.y)
        self.nav.update(self.sim,self.robot,1/30)
        self.assertFalse(self.nav.active)
        self.assertEqual(self.sim.pwm,1500)

    def test_curvature_matches_steering_limit(self):
        self.nav.start(self.sim,self.robot,7.5,2)
        yaw = np.unwrap(self.nav.path[:,2])
        turns = np.abs(np.diff(yaw))
        self.assertLessEqual(float(turns.max()),.12*math.tan(math.radians(35))/self.sim.config.wheelbase+.001)


if __name__ == '__main__': unittest.main()
