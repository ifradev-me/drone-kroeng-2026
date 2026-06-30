#!/usr/bin/env python3
"""
ArUco detector test/dev tool - no drone required.

Develop and sanity-check ArUco detection on the laptop with a webcam and a
printed marker BEFORE deploying to the Jetson.

Usage:
    # Make a printable marker PNG (id 7, default dict from settings):
    python3 tools/aruco_test.py --make 7 marker7.png

    # Run detection on a saved image (headless-friendly):
    python3 tools/aruco_test.py --image marker7.png

    # Live webcam detection with overlay + centering error (press q to quit):
    python3 tools/aruco_test.py --cam 0
"""

import argparse
import os
import sys

# Run directly (python tools/aruco_test.py) without installing the package:
# put the project root on sys.path so 'aeronusa' imports resolve.
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import cv2

from aeronusa import settings
from aeronusa.vision.aruco import ArucoDetector
from aeronusa.vision.geometry import centering_error


def make(detector, marker_id, path):
    img = detector.draw(marker_id, side_px=400)
    cv2.imwrite(path, img)
    print("wrote marker id=%d dict=%s -> %s"
          % (marker_id, detector.dictionary_name, path))


def run_image(detector, path):
    frame = cv2.imread(path)
    if frame is None:
        print("could not read image: %s" % path)
        return 1
    markers = detector.detect(frame)
    print("found %d marker(s):" % len(markers))
    for m in markers:
        ex, ey = centering_error(m.center, frame.shape)
        print("  id=%d center=(%.1f, %.1f) error=(%.3f, %.3f)"
              % (m.id, m.center[0], m.center[1], ex, ey))
    return 0


def run_cam(detector, index):
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        print("could not open camera index %d" % index)
        return 1
    print("live detection on cam %d - press 'q' to quit" % index)
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        markers = detector.detect(frame)
        detector.annotate(frame, markers)
        for m in markers:
            ex, ey = centering_error(m.center, frame.shape)
            cv2.putText(frame, "id=%d err=(%.2f,%.2f)" % (m.id, ex, ey),
                        (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 255), 2)
        cv2.imshow("aruco_test", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
    cap.release()
    cv2.destroyAllWindows()
    return 0


def main():
    p = argparse.ArgumentParser(description="ArUco detector test tool")
    p.add_argument("--dict", default=settings.ARUCO_DICT,
                   help="ArUco dictionary name (default from settings)")
    p.add_argument("--make", nargs=2, metavar=("ID", "PATH"),
                   help="generate a marker PNG and exit")
    p.add_argument("--image", metavar="PATH", help="detect on a saved image")
    p.add_argument("--cam", type=int, metavar="INDEX",
                   help="live detection on a webcam index")
    args = p.parse_args()

    detector = ArucoDetector(args.dict)

    if args.make:
        make(detector, int(args.make[0]), args.make[1])
        return 0
    if args.image:
        return run_image(detector, args.image)
    if args.cam is not None:
        return run_cam(detector, args.cam)

    p.print_help()
    return 1


if __name__ == "__main__":
    sys.exit(main())
