import math
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

from eyecar_sim import Simulator, Arduino, VideoCapture


class SimulatorTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulator()
        self.robot = Arduino(simulator=self.sim)

    def test_protocol_and_limits(self):
        self.robot.send_data('*PING|')
        self.assertTrue(self.robot.receive_message())
        self.assertEqual(self.robot.get_msg_from_buffer(),'PONG')
        self.robot.set_speed(3000); self.robot.set_angle(45)
        self.assertEqual((self.sim.pwm,self.sim.angle),(2400,55))
        self.robot.stop()
        self.assertTrue(self.robot.receive_message())
        self.assertEqual(self.robot.get_msg_from_buffer(),'OK_STOP')

    def test_distance_stop(self):
        self.robot.set_dist(100); self.robot.set_speed(1800)
        for _ in range(180): self.sim.step(1/30)
        self.assertAlmostEqual(self.sim.x,5.0,places=5)
        self.assertAlmostEqual(self.sim.distance,1.0,places=5)
        self.assertEqual(self.sim.remaining,0)
        self.assertEqual(self.sim.pwm,1500)
        self.robot.get_dist()
        replies = []
        while self.robot.receive_message(): replies.append(self.robot.get_msg_from_buffer())
        self.assertEqual(replies,['OK_DIST:100','STAT_DIST:0'])

    def test_steering_reverse_and_boundary(self):
        self.robot.set_speed(1800); self.robot.set_angle(120)
        for _ in range(30): self.sim.step(1/30)
        self.assertLess(self.sim.y,.4)
        self.sim.reset(4,3)
        self.robot.set_speed(1200)
        for _ in range(30): self.sim.step(1/30)
        self.assertLess(self.sim.x,4)
        self.sim.reset(7.7,3)
        self.robot.set_speed(2400)
        for _ in range(100): self.sim.step(1/30)
        self.assertLess(self.sim.x,8)
        self.assertEqual(self.sim.pwm,1500)

    def test_camera_and_sign_visible(self):
        self.sim.reset(4,3)
        cap = VideoCapture(self.sim)
        ok, before = cap.read()
        self.assertTrue(ok)
        self.assertEqual(before.shape,(480,640,3))
        self.assertEqual(before.dtype,np.uint8)
        self.sim.add_object('traffic_light',5,3,heading=180)
        after = self.sim.camera()
        self.assertGreater(np.count_nonzero(after!=before),100)
        self.sim.objects[0].state = 'green'
        self.assertGreater(np.count_nonzero(after!=self.sim.camera()),100)
        cap.set(cv2.CAP_PROP_FRAME_WIDTH,320)
        self.assertEqual(cap.read()[1].shape[1],320)
        cap.release()
        self.assertEqual(cap.read(),(False,None))

    def test_scene_roundtrip_and_timing(self):
        self.sim.add_object('stop',6,3)
        self.sim.add_object('traffic_light',5,4,automatic=True)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'scene.json'
            self.sim.save(path)
            other = Simulator(); other.load(path)
            self.assertEqual(other.objects,self.sim.objects)
            self.assertEqual(other.config,self.sim.config)
        obj = self.sim.objects[1]
        self.assertEqual([obj.light(t) for t in (0,9,17,18)],['red','green','yellow','red'])

    def test_fixed_step_determinism(self):
        other = Simulator()
        self.robot.set_speed(1800)
        Arduino(simulator=other).set_speed(1800)
        for _ in range(30): self.sim.step(1/30)
        for _ in range(60): other.step(1/60)
        self.assertAlmostEqual(self.sim.x,other.x,delta=.003)

    def test_collision_does_not_consume_encoder(self):
        self.sim.reset(7.77,3)
        self.robot.set_dist(100)
        self.robot.set_speed(2400)
        for _ in range(60): self.sim.step(1/30)
        self.assertAlmostEqual(self.sim.remaining,
                               100-self.sim.distance*self.sim.config.pulses_per_meter,places=6)


if __name__ == '__main__': unittest.main()
