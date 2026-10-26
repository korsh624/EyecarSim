"""Standalone route: camera lane following, left arc, lane following, stop."""
import argparse
from eyecar_sim import RobotClient


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--first-distance',type=float,default=.5)
    parser.add_argument('--second-distance',type=float,default=.5)
    parser.add_argument('--speed',type=int,default=1570)
    args = parser.parse_args()
    # Place the robot before a LEFT turn with enough room for an arc.
    # Distances are measured from the current pose, not tied to track coordinates.
    with RobotClient() as robot:
        robot.run([
            {'action':'follow_line','distance':args.first_distance,'speed':args.speed},
            {'action':'turn_left','degrees':90,'speed':1650},
            {'action':'follow_line','distance':args.second_distance,'speed':args.speed},
            {'action':'stop'},
        ])


if __name__ == '__main__': main()
