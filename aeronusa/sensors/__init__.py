"""Sensors: hardware capture only (cameras now; RPLIDAR/TF-Mini later).

Pure device I/O - turning the captured frames into control errors (ArUco, gate,
line, targets) lives in aeronusa.vision.
"""

from aeronusa.sensors.camera import Camera, gstreamer_pipeline
from aeronusa.sensors.lidar import RPLidar, corridor_error, sector_distance

__all__ = ["Camera", "gstreamer_pipeline",
           "RPLidar", "corridor_error", "sector_distance"]
