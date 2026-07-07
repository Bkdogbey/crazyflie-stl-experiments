"""Put the pinned library submodules on the import path.

The two libraries live as git submodules under libs/, pinned to exact commits, so
upstream changes never reach this experiment until the submodule pointers are
bumped on purpose. Importing this module (done by cfstl/__init__.py) exposes:

    import irobot                      # from libs/irobot        (repo root)
    import planning, pdstl, utils      # from libs/probabilistic-dstl/src

No library is modified — we only prepend their source roots to sys.path.
"""
from __future__ import annotations

import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(_HERE)
LIBS = os.path.join(REPO_ROOT, "libs")

_IROBOT_ROOT = os.path.join(LIBS, "irobot")                       # exposes `irobot`
_PDSTL_SRC = os.path.join(LIBS, "probabilistic-dstl", "src")     # exposes planning/pdstl/...


def _check(path: str, hint: str) -> None:
    if not os.path.isdir(path):
        raise ImportError(
            f"Library path missing: {path}\n{hint}\n"
            "Run:  git submodule update --init --recursive"
        )


_check(_IROBOT_ROOT, "irobot submodule not checked out.")
_check(_PDSTL_SRC, "probabilistic-dstl submodule not checked out.")

for _p in (_PDSTL_SRC, _IROBOT_ROOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)
