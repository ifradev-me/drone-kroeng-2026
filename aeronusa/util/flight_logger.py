"""
Flight data logger: append-only CSV, one row per control-loop iteration.

This is our replacement for rosbag. Each flight writes a CSV; afterwards
tools/plot_debug.py visualizes it offline (record once, analyze many times,
without re-flying). Keep logging cheap; it must never block or raise inside
the control loop.
"""

import csv
import os
import time


class FlightLogger(object):

    def __init__(self, path, columns):
        """columns: list of field names you will log() each iteration.

        't' (seconds since start) and 'wall' (epoch) are prepended
        automatically, so do not include them yourself.
        """
        self.path = path
        self.columns = ["t", "wall"] + list(columns)
        self._start = time.time()
        _ensure_parent_dir(path)
        self._fh = open(path, "w", newline="")
        self._writer = csv.DictWriter(self._fh, fieldnames=self.columns,
                                      extrasaction="ignore")
        self._writer.writeheader()
        self._fh.flush()

    def log(self, row):
        """row: dict of {column: value}. Missing columns are left blank;
        unknown columns are ignored."""
        now = time.time()
        full = dict(row)
        full["t"] = round(now - self._start, 4)
        full["wall"] = round(now, 3)
        self._writer.writerow(full)

    def flush(self):
        self._fh.flush()

    def close(self):
        if self._fh is not None:
            self._fh.flush()
            self._fh.close()
            self._fh = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def _ensure_parent_dir(path):
    parent = os.path.dirname(os.path.abspath(path))
    if parent and not os.path.isdir(parent):
        os.makedirs(parent)
