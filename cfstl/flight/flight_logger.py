"""Flight data logger for the Crazyflie reach-avoid experiment.

Records two CSVs per trial into the repo-level logs/ directory:

    <condition>_fan<XX>_run<NN>_<ts>_commanded.csv   one row per commanded waypoint
    <condition>_fan<XX>_run<NN>_<ts>_actual.csv      ~10 Hz sampled Lighthouse position
    (crashed trials get _CRASH inserted before the timestamp)

Columns: condition, t, x, y, z, outside_obs1..N, safe

Obstacle geometry is passed in (it travels with the waypoints JSON), so the logger
is not tied to any one mission.
"""
from __future__ import annotations

import csv
import os
import pathlib
import re
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime, timezone
from typing import Callable

CONDITIONS = ('deterministic', 'pdstl')

_DEFAULT_OBSTACLES: list[tuple[float, float, float, float]] = [
    (-0.25, 0.25, -1.05, -0.85),
    (-0.45, 0.05, 0.10, 0.35),
    (0.20, 0.55, -0.25, 0.10),
]

# Repo-level logs/ directory (cfstl/flight/flight_logger.py -> repo root -> logs/)
_REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
_LOGS_DIR = _REPO_ROOT / 'logs'
_SAMPLE_HZ = 10
_RUN_RE = re.compile(r'_run(\d+)_')


def _inside(x, y, obs) -> bool:
    x0, x1, y0, y1 = obs
    return x0 <= x <= x1 and y0 <= y <= y1


def _safety_row(condition, t, x, y, z, obstacles) -> dict:
    outside = [not _inside(x, y, obs) for obs in obstacles]
    row: dict = {'condition': condition, 't': t,
                 'x': round(x, 6), 'y': round(y, 6), 'z': round(z, 6)}
    for i, out in enumerate(outside, start=1):
        row[f'outside_obs{i}'] = int(out)
    row['safe'] = int(all(outside))
    return row


@dataclass
class FlightLogger:
    """Logs commanded waypoints and continuous Lighthouse position for one trial.

    Run number NN auto-increments per (condition, fan_speed).
    """

    condition: str
    fan_speed: int = 0
    obstacles: list[tuple[float, float, float, float]] = field(
        default_factory=lambda: list(_DEFAULT_OBSTACLES)
    )

    _t0: float = field(init=False, default=0.0)
    _commanded: list[dict] = field(init=False, default_factory=list)
    _actual: list[dict] = field(init=False, default_factory=list)
    _stop_event: threading.Event = field(init=False, default_factory=threading.Event)
    _thread: threading.Thread | None = field(init=False, default=None)
    _crashed: bool = field(init=False, default=False)

    def __post_init__(self) -> None:
        if self.condition not in CONDITIONS:
            raise ValueError(f'Unknown condition {self.condition!r}. Choose from: {CONDITIONS}')
        self.obstacles = [tuple(o) for o in self.obstacles]

    def start(self) -> None:
        self._t0 = time.monotonic()
        self._commanded = []
        self._actual = []

    def start_actual_logging(self, get_pos: Callable[[], tuple[float, float, float]]) -> None:
        self._stop_event.clear()
        interval = 1.0 / _SAMPLE_HZ

        def _loop() -> None:
            while not self._stop_event.is_set():
                tick = time.monotonic()
                x, y, z = get_pos()
                t = round(tick - self._t0, 4)
                self._actual.append(_safety_row(self.condition, t, x, y, z, self.obstacles))
                remaining = interval - (time.monotonic() - tick)
                if remaining > 0:
                    self._stop_event.wait(timeout=remaining)

        self._thread = threading.Thread(target=_loop, daemon=True)
        self._thread.start()

    def stop_actual_logging(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def log_waypoint(self, x, y, z) -> None:
        t = round(time.monotonic() - self._t0, 4)
        self._commanded.append(_safety_row(self.condition, t, x, y, z, self.obstacles))

    def mark_crashed(self) -> None:
        self._crashed = True

    def _next_run_number(self) -> int:
        _LOGS_DIR.mkdir(parents=True, exist_ok=True)
        prefix = f'{self.condition}_fan{self.fan_speed:02d}_run'
        existing = list(_LOGS_DIR.glob(f'{prefix}*_actual.csv'))
        run_nums = [int(m.group(1)) for f in existing if (m := _RUN_RE.search(f.name))]
        return max(run_nums, default=0) + 1

    def save(self) -> tuple[pathlib.Path, pathlib.Path]:
        _LOGS_DIR.mkdir(parents=True, exist_ok=True)
        ts = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S')
        run_num = self._next_run_number()
        crash_tag = '_CRASH' if self._crashed else ''
        stem = f'{self.condition}_fan{self.fan_speed:02d}_run{run_num:02d}{crash_tag}_{ts}'
        cmd_path = _LOGS_DIR / f'{stem}_commanded.csv'
        act_path = _LOGS_DIR / f'{stem}_actual.csv'
        self._write_csv(cmd_path, self._commanded, 'commanded')
        self._write_csv(act_path, self._actual, 'actual')
        print(f'[FlightLogger] Run {run_num:02d} | condition={self.condition} | fan={self.fan_speed}')
        if self._crashed:
            print('[FlightLogger] *** CRASH flagged — partial data saved ***')
        if self._actual:
            n = len(self._actual)
            mx = sum(r['x'] for r in self._actual) / n
            my = sum(r['y'] for r in self._actual) / n
            mz = sum(r['z'] for r in self._actual) / n
            print(f'[FlightLogger] Mean position — x={mx:.3f} y={my:.3f} z={mz:.3f} ({n} samples)')
        return cmd_path, act_path

    def _write_csv(self, path, rows, label) -> None:
        if not rows:
            print(f'[FlightLogger] No {label} data to save.')
            return
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', newline='') as fh:
            writer = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        n_unsafe = sum(1 for r in rows if not r['safe'])
        print(f'[FlightLogger] {label}: {len(rows)} rows ({n_unsafe} unsafe) -> {path}')
