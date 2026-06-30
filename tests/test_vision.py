import cv2
import numpy as np

from aeronusa import settings
from aeronusa.vision import (GateDetector, HSVColor, LineDetector,
                             TargetDetector, camera_matrix_from_fov)
from aeronusa.vision.aruco import ArucoDetector
from aeronusa.vision.color import order_corners
from aeronusa.vision.geometry import centering_error

GREEN = (0, 255, 0)
ORANGE = (17, 146, 233)   # BGR of RGB(233, 146, 17)
RED = (0, 0, 255)
BLACK = (0, 0, 0)


def _canvas(color=GREEN, h=480, w=640):
    c = np.zeros((h, w, 3), dtype=np.uint8)
    c[:] = color
    return c


def test_centering_error_signs():
    ex, ey = centering_error((480, 120), (480, 640))
    assert ex > 0 and ey < 0          # right of + above center


def test_order_corners_tl_first():
    pts = [[10, 10], [100, 12], [98, 90], [8, 88]]
    out = order_corners(pts)
    assert tuple(out[0]) == (10.0, 10.0)   # TL = smallest x+y


def test_aruco_draw_detect_roundtrip():
    det = ArucoDetector("4x4_50")
    marker = det.draw(7, 120)              # includes a white quiet-zone border
    mh, mw = marker.shape
    canvas = np.full((480, 640), 255, dtype=np.uint8)
    canvas[60:60 + mh, 420:420 + mw] = marker
    markers = det.detect(canvas)
    assert len(markers) == 1 and markers[0].id == 7


def test_gate_centered_distance_and_type():
    gate = GateDetector(HSVColor(settings.HSV_ORANGE), min_area_frac=0.01,
                        opening_m=1.5,
                        camera_matrix=camera_matrix_from_fov(640, 480, 60.0))
    img = _canvas()
    cv2.rectangle(img, (220, 140), (420, 340), ORANGE, -1)
    det = gate.detect(img)
    assert det is not None
    assert abs(det.offset[0]) < 0.03 and abs(det.offset[1]) < 0.03
    assert det.distance_m is not None and det.distance_m > 0
    assert gate.classify_type(img) == "single"


def test_gate_type_counts():
    gate = GateDetector(HSVColor(settings.HSV_ORANGE), min_area_frac=0.01)
    img = _canvas()
    cv2.rectangle(img, (80, 180), (200, 300), ORANGE, -1)
    cv2.rectangle(img, (440, 180), (560, 300), ORANGE, -1)
    assert gate.classify_type(img) == "double"


def test_target_red_blob():
    img = _canvas()
    cv2.circle(img, (500, 360), 60, RED, -1)
    t = TargetDetector(HSVColor(settings.HSV_RED), min_area_frac=0.005).detect(img)
    assert t.found and t.offset[0] > 0 and t.offset[1] > 0


def test_line_black_vertical_and_tilt():
    ld = LineDetector(HSVColor(settings.HSV_BLACK), min_pixels=200)
    img = _canvas()
    cv2.rectangle(img, (300, 0), (340, 479), BLACK, -1)
    res = ld.detect(img)
    assert res.found and abs(res.offset[0]) < 0.05 and abs(res.angle_rad) < 0.05

    img2 = _canvas()
    cv2.line(img2, (320, 479), (430, 0), BLACK, 30)   # top leans right
    res2 = ld.detect(img2)
    assert res2.found and res2.angle_rad > 0.05
