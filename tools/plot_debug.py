#!/usr/bin/env python3
"""
Offline plotter for flight CSV logs - our RViz/rosbag replacement.

Usage:
    python3 tools/plot_debug.py                  # plot the newest log in logs/
    python3 tools/plot_debug.py logs/foo.csv     # plot a specific file

Or hard-code a target in LOG_FILE below (per the project convention of
"set target log file in-script"). matplotlib is a dev/laptop-only dependency.
"""

import csv
import glob
import os
import sys

import matplotlib.pyplot as plt

# Hard-code a target here, pass one on the command line, or leave None to
# auto-pick the newest CSV in LOG_DIR.
LOG_FILE = None
LOG_DIR = "logs"


def newest_log():
    files = glob.glob(os.path.join(LOG_DIR, "*.csv"))
    return max(files, key=os.path.getmtime) if files else None


def load(path):
    with open(path, "r") as fh:
        reader = csv.DictReader(fh)
        rows = list(reader)
        cols = reader.fieldnames or []
    data = {c: [] for c in cols}
    for row in rows:
        for c in cols:
            try:
                data[c].append(float(row[c]))
            except (ValueError, TypeError):
                data[c].append(float("nan"))
    return data, cols


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else (LOG_FILE or newest_log())
    if not path or not os.path.isfile(path):
        print("no log file found (looked in %s/). pass one as an argument."
              % LOG_DIR)
        return 1

    print("plotting %s" % path)
    data, cols = load(path)
    plot_cols = [c for c in cols if c not in ("t", "wall")]
    if not plot_cols:
        print("nothing to plot")
        return 1

    t = data.get("t") or list(range(len(data[plot_cols[0]])))

    fig, axes = plt.subplots(len(plot_cols), 1, sharex=True,
                             figsize=(10, 2 * len(plot_cols)))
    if len(plot_cols) == 1:
        axes = [axes]
    for ax, c in zip(axes, plot_cols):
        ax.plot(t, data[c], lw=1)
        ax.set_ylabel(c)
        ax.grid(True, alpha=0.3)
    axes[-1].set_xlabel("t (s)")
    fig.suptitle(os.path.basename(path))
    fig.tight_layout()
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
