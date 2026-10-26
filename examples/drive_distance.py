from eyecar_sim import Simulator, Arduino, VideoCapture

sim = Simulator()
robot = Arduino('SIM', simulator=sim)
camera = VideoCapture(sim)
try:
    robot.set_dist(100)
    robot.set_speed(1770)
    for _ in range(300):
        sim.step(1/30)
        ok, frame = camera.read()
        # frame is uint8 BGR; pass directly to OpenCV or your detector.
    robot.get_dist()
    while robot.receive_message():
        print(robot.get_msg_from_buffer())
    print(sim.telemetry())
finally:
    robot.close()
    camera.release()
