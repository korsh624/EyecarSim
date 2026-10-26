"""Example controller using the existing road_utils processing pipeline."""
import sys
from pathlib import Path
import cv2

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'Bazovyi_kod'))
from road_utils import SIZE, TRAP, RECT, KP, KD, trans_perspective, centre_mass2

last_error = 0


def update(robot, camera, dt):
    global last_error
    ok, frame = camera.read()
    if not ok:
        robot.stop()
        return
    frame = cv2.resize(frame[-int(frame.shape[0]*.75):],SIZE)
    binary = cv2.inRange(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY),250,255)
    wrapped = trans_perspective(binary,TRAP,RECT,SIZE)
    left,right = centre_mass2(wrapped)
    error = wrapped.shape[1]//2-(left+right)//2
    angle = int(90+KP*error+KD*(error-last_error))
    last_error = error
    robot.set_angle(angle)
    robot.set_speed(1570)
