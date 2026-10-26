import math
import threading
import time
import unittest

from eyecar_sim import Simulator, Arduino, RobotClient
from eyecar_sim.remote import RemoteServer


class RemoteTests(unittest.TestCase):
    def setUp(self):
        self.sim = Simulator()
        self.sim.reset(4,3)
        self.robot = Arduino(simulator=self.sim)
        self.server = RemoteServer(port=0,watchdog=.35)
        self.server.publish(self.sim,self.sim.camera())
        self.running = True
        self.failures = []
        def loop():
            try:
                while self.running:
                    self.server.tick(self.robot)
                    self.sim.step(.02)
                    self.server.publish(self.sim,self.sim.camera())
                    time.sleep(.01)
            except Exception as exc: self.failures.append(exc)
        self.thread = threading.Thread(target=loop,daemon=True)
        self.thread.start()
        self.url = f'http://127.0.0.1:{self.server.port}'

    def tearDown(self):
        self.running = False
        self.thread.join(timeout=3)
        self.server.close()
        self.assertFalse(self.failures)

    def test_independent_client_camera_control_and_ownership(self):
        with RobotClient(self.url) as client:
            ok,frame = client.read()
            self.assertTrue(ok)
            self.assertEqual(frame.shape,(480,640,3))
            with self.assertRaises(RuntimeError): RobotClient(self.url)
            client.set_speed(1800)
            time.sleep(.12)
            self.assertGreater(client.telemetry()['x'],4)
            client.set_dist(10)
            client.get_dist()
            replies = []
            while client.receive_message(): replies.append(client.get_msg_from_buffer())
            self.assertTrue(any(m.startswith('OK_DIST:10') for m in replies))
            client.stop()
            self.assertEqual(client.telemetry()['pwm'],1500)

    def test_watchdog(self):
        client = RobotClient(self.url)
        client.drive(1800)
        time.sleep(.5)
        self.assertEqual(self.sim.pwm,1500)
        self.assertIsNone(self.server.owner)
        client.token = None

    def test_left_turn_and_route_stop(self):
        with RobotClient(self.url) as client:
            client.run([{'action':'turn_left','degrees':90,'speed':1800},
                        {'action':'stop'}])
            heading = client.telemetry()['heading']
            self.assertAlmostEqual(heading,3*math.pi/2,delta=.12)
            self.assertEqual(client.telemetry()['pwm'],1500)

    def test_lane_follow_uses_video_and_ends(self):
        # Start on the top straight of the supplied PDF.
        self.sim.reset()
        with RobotClient(self.url) as client:
            client.follow_line(distance=.12,timeout=10)
            self.assertGreater(client.telemetry()['encoder'],10)
            self.assertEqual(client.telemetry()['pwm'],1500)


if __name__ == '__main__': unittest.main()
