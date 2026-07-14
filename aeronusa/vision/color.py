"""
Classical HSV color segmentation + contour utilities (the heart of Blok 1).

The field is high-contrast: orange targets (gate frames, waypoints, path line)
and red/blue landing pad on a green field. We threshold in HSV (robust to
brightness) and work with contours.

CALIBRATE HSV *ranges* per session - outdoor light shifts hue/sat. Do NOT
hardcode RGB. Defaults live in settings.py; tune them with
tools/color_calibrate.py.
"""

import cv2
import numpy as np


class HSVColor(object):
    """A calibratable color = one or more HSV (lower, upper) ranges.

    Multiple ranges handle hue wraparound (e.g. red lives near H=0 AND H=179).
    Build from settings, e.g. HSVColor(settings.HSV_ORANGE).
    """

    def __init__(self, ranges):
        self.ranges = []
        for lo, hi in ranges:
            self.ranges.append((np.array(lo, dtype=np.uint8),
                                np.array(hi, dtype=np.uint8)))

    def mask(self, bgr, blur=None, open_ksize=None, close_ksize=None):
        """Binary mask (255 = target color). blur/open/close clean up noise."""
        from aeronusa import settings
        blur = blur if blur is not None else getattr(settings, 'COLOR_BLUR_KSIZE', 5)
        open_ksize = open_ksize if open_ksize is not None else getattr(settings, 'COLOR_MORPH_OPEN_KSIZE', 3)
        close_ksize = close_ksize if close_ksize is not None else getattr(settings, 'COLOR_MORPH_CLOSE_KSIZE', 5)

        img = bgr
        if blur and blur >= 3:
            img = cv2.GaussianBlur(bgr, (blur, blur), 0)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        mask = None
        for lo, hi in self.ranges:
            part = cv2.inRange(hsv, lo, hi)
            mask = part if mask is None else cv2.bitwise_or(mask, part)
        if open_ksize:
            kernel = np.ones((open_ksize, open_ksize), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        if close_ksize:
            kernel = np.ones((close_ksize, close_ksize), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        return mask


def find_contours(mask):
    """External contours, tolerant of the OpenCV 3.x/4.x return-tuple change."""
    result = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return result[-2]  # contours is second-to-last in both API versions


def contours_by_area(mask, min_area=0.0):
    """Contours with area >= min_area, largest first."""
    scored = [(cv2.contourArea(c), c) for c in find_contours(mask)]
    scored = [(a, c) for a, c in scored if a >= min_area]
    scored.sort(key=lambda t: t[0], reverse=True)
    return [c for _, c in scored]


def largest_contour(mask, min_area=0.0):
    """The single biggest contour with area >= min_area, or None."""
    contours = contours_by_area(mask, min_area)
    return contours[0] if contours else None


def contour_centroid(contour):
    """(cx, cy) centroid via image moments, or None for a degenerate contour."""
    m = cv2.moments(contour)
    if m["m00"] == 0:
        return None
    return (m["m10"] / m["m00"], m["m01"] / m["m00"])


def quad_corners(contour, eps_frac=0.02):
    """Approximate a contour to a 4-point quad. Returns (4,2) ordered corners
    (TL, TR, BR, BL) or None if it doesn't reduce to a quadrilateral."""
    peri = cv2.arcLength(contour, True)
    approx = cv2.approxPolyDP(contour, eps_frac * peri, True)
    if len(approx) != 4:
        return None
    return order_corners(approx.reshape(4, 2).astype(np.float64))


def order_corners(pts):
    """Order 4 points consistently as TL, TR, BR, BL (for solvePnP)."""
    pts = np.asarray(pts, dtype=np.float64)
    s = pts.sum(axis=1)
    diff = (pts[:, 0] - pts[:, 1])
    tl = pts[np.argmin(s)]
    br = pts[np.argmax(s)]
    tr = pts[np.argmax(diff)]
    bl = pts[np.argmin(diff)]
    return np.array([tl, tr, br, bl], dtype=np.float64)
