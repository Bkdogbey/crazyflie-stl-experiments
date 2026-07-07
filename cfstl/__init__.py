"""crazyflie-stl-experiments — reach-avoid fan-disturbance study.

Self-contained experiment layer that depends on two pinned library submodules
(irobot = the Crazyflie driver, probabilistic-dstl = the pdSTL planner) without
modifying either. Importing this package puts those libraries on the path.
"""
from __future__ import annotations

from cfstl import _bootstrap  # noqa: F401  (side effect: extends sys.path)

import os

REPO_ROOT = _bootstrap.REPO_ROOT
CONFIG_DIR = os.path.join(REPO_ROOT, "configs")
DATA_DIR = os.path.join(REPO_ROOT, "data")
LOGS_DIR = os.path.join(REPO_ROOT, "logs")
WAYPOINTS_DIR = os.path.join(REPO_ROOT, "waypoints")

__all__ = ["REPO_ROOT", "CONFIG_DIR", "DATA_DIR", "LOGS_DIR", "WAYPOINTS_DIR"]
