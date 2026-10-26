"""Run: python -m examples.remote_video (simulator must run with --server)."""
import cv2
from eyecar_sim import RobotClient


def main():
    with RobotClient() as robot:
        try:
            for frame in robot.frames():
                # Insert your OpenCV / neural network processing here.
                cv2.imshow('EYECAR camera | arrows: use WASD | Esc: exit',frame)
                key = cv2.waitKey(1) & 0xff
                if key == 27: break
                if key == ord('w'): robot.set_speed(1650)
                elif key == ord('s'): robot.stop()
                elif key == ord('a'): robot.set_angle(120)
                elif key == ord('d'): robot.set_angle(60)
                elif key == ord(' '): robot.set_angle(90)
        finally: cv2.destroyAllWindows()


if __name__ == '__main__': main()
