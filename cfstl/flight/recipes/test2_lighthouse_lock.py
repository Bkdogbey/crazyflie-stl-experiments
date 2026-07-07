#!/usr/bin/env python3
"""test2_lighthouse_lock — confirm the Lighthouse position estimate is live.

Prints the position for a few seconds. A position stuck at (0, 0, 0) means the
base stations are not tracking — check geometry calibration before flying.

    python -m cfstl.flight.recipes.test2_lighthouse_lock \
        --uri radio://0/80/2M/E7E7E7E781
"""
from __future__ import annotations

import argparse
import time

from irobot import CrazyflieConfig, CrazyflieController


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--uri', default='radio://0/80/2M/E7E7E7E781')
    ap.add_argument('--seconds', type=float, default=5.0)
    args = ap.parse_args()

    drone = CrazyflieController(CrazyflieConfig(uri=args.uri))
    if not drone.is_connected:
        print('FAIL: not connected.')
        return

    t0 = time.time()
    while not drone.state_ready and time.time() - t0 < 8.0:
        time.sleep(0.1)

    if not drone.state_ready:
        print('FAIL: no Lighthouse state received within 8 s.')
        drone.disconnect()
        return

    end = time.time() + args.seconds
    while time.time() < end:
        print(f'x={drone.current_x:+.3f}  y={drone.current_y:+.3f}  z={drone.current_z:+.3f}')
        time.sleep(0.5)

    if abs(drone.current_x) < 1e-4 and abs(drone.current_y) < 1e-4 and abs(drone.current_z) < 1e-4:
        print('WARN: position is (0, 0, 0) — Lighthouse may not be locked.')
    else:
        print('PASS: Lighthouse position is live.')
    drone.disconnect()


if __name__ == '__main__':
    main()
