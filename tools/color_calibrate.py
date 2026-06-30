#!/usr/bin/env python3
"""
HSV color calibrator - find threshold ranges for the field colors per session.

Outdoor light shifts hue/saturation, so the HSV_* ranges in settings.py are
starting points only. Drag the trackbars until ONLY the target color is white
in the mask, press 'p' to print the range, then paste it into settings.py.

Usage:
    python tools/color_calibrate.py --cam 0          # live webcam
    python tools/color_calibrate.py --image field.jpg

Press 'p' to print the current range, 'q' to quit.
"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import cv2
import numpy as np

WIN = "calibrate"
TRACKBARS = [("H lo", 0, 179), ("H hi", 179, 179),
             ("S lo", 0, 255), ("S hi", 255, 255),
             ("V lo", 0, 255), ("V hi", 255, 255)]


def _noop(_):
    pass


def read_ranges():
    vals = {name: cv2.getTrackbarPos(name, WIN) for name, _, _ in TRACKBARS}
    lower = (vals["H lo"], vals["S lo"], vals["V lo"])
    upper = (vals["H hi"], vals["S hi"], vals["V hi"])
    return lower, upper


def main():
    p = argparse.ArgumentParser(description="HSV color calibrator")
    p.add_argument("--cam", type=int, help="webcam index for live calibration")
    p.add_argument("--image", help="calibrate against a saved image instead")
    args = p.parse_args()

    cap = None
    static = None
    if args.image:
        static = cv2.imread(args.image)
        if static is None:
            print("could not read image: %s" % args.image)
            return 1
    elif args.cam is not None:
        cap = cv2.VideoCapture(args.cam)
        if not cap.isOpened():
            print("could not open camera index %d" % args.cam)
            return 1
    else:
        p.print_help()
        return 1

    cv2.namedWindow(WIN)
    for name, init, maxval in TRACKBARS:
        cv2.createTrackbar(name, WIN, init, maxval, _noop)

    print("drag trackbars; 'p' prints the range, 'q' quits")
    while True:
        frame = static.copy() if static is not None else cap.read()[1]
        if frame is None:
            break
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        lower, upper = read_ranges()
        mask = cv2.inRange(hsv, np.array(lower, np.uint8),
                           np.array(upper, np.uint8))
        masked = cv2.bitwise_and(frame, frame, mask=mask)
        view = np.hstack((frame, masked))
        cv2.imshow(WIN, view)

        key = cv2.waitKey(30) & 0xFF
        if key == ord("p"):
            print("range: [(%d, %d, %d), (%d, %d, %d)]"
                  % (lower[0], lower[1], lower[2], upper[0], upper[1], upper[2]))
        elif key == ord("q"):
            break

    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
