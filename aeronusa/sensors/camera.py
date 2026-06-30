"""
Camera capture abstraction for both camera types on the drone.

  * USB / UVC (Logitech C270, front): plain cv2.VideoCapture(index).
  * CSI (IMX219-160, bottom): MUST go through a GStreamer nvarguscamerasrc
    pipeline (project rule #5), capped to <=720p / <=21fps, ending in
    'appsink drop=true max-buffers=1' to avoid the nvargus buffer/thermal
    issues. NEVER cv2.VideoCapture(0) for the CSI cam. NEVER maxperf=1.

Both expose the same read() so missions don't care which physical camera they
got. The CSI path only works on the Jetson (no nvarguscamerasrc on a laptop);
develop CV on the laptop with the USB path first.
"""

import cv2


def gstreamer_pipeline(width=1280, height=720, fps=21, flip_method=0):
    """Build the nvarguscamerasrc pipeline string for the IMX219 (CSI).

    Resolution/fps are capped on purpose; do not raise them casually and do not
    add maxperf=1 (overheats the SoC).
    """
    return (
        "nvarguscamerasrc ! "
        "video/x-raw(memory:NVMM), width=%d, height=%d, framerate=%d/1 ! "
        "nvvidconv flip-method=%d ! "
        "video/x-raw, format=BGRx ! "
        "videoconvert ! "
        "video/x-raw, format=BGR ! "
        "appsink drop=true max-buffers=1"
        % (width, height, fps, flip_method)
    )


class Camera(object):
    """Uniform camera wrapper. Set csi=True for the IMX219 (GStreamer)."""

    def __init__(self, source=0, csi=False, width=1280, height=720, fps=21,
                 flip_method=0):
        self.source = source
        self.csi = csi
        self.width = width
        self.height = height
        self.fps = fps
        self.flip_method = flip_method
        self.cap = None

    def open(self):
        if self.csi:
            pipeline = gstreamer_pipeline(self.width, self.height, self.fps,
                                          self.flip_method)
            self.cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)
        else:
            self.cap = cv2.VideoCapture(self.source)
            # Best-effort hints for USB cams (ignored if unsupported).
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        if not self.cap.isOpened():
            raise IOError("could not open camera (source=%r csi=%s)"
                          % (self.source, self.csi))
        return self

    def read(self):
        """Return (ok, frame). Never blocks indefinitely on a healthy device."""
        if self.cap is None:
            raise RuntimeError("camera not opened; call open() first")
        return self.cap.read()

    def release(self):
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def __enter__(self):
        return self.open()

    def __exit__(self, *exc):
        self.release()
