#!/usr/bin/env python3
"""test4_waypoint_flight — fly a small manual waypoint loop (no STL, no obstacles).

Confirms the high-level position commander tracks waypoints before you attempt a
full pdSTL obstacle-avoidance plan. Flies a 0.5 m square at a fixed height.

    python -m cfstl.flight.recipes.test4_waypoint_flight \
        --uri radio://0/80/2M/E7E7E7E781 --height 0.3

Test 5 (obstacle avoidance) is just this, driven by a real plan:
    python -m cfstl.flight.waypoint_flight \
        --condition pdstl --fan 0 --uri radio://0/80/2M/E7E7E7E781
"""
from __future__ import annotations

import argparse
import time

from cflib.positioning.position_hl_commander import PositionHlCommander

from irobot import CrazyflieConfig, CrazyflieController

SQUARE = [(0.0, 0.0), (0.5, 0.0), (0.5, 0.5), (0.0, 0.5), (0.0, 0.0)]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--uri', default='radio://0/80/2M/E7E7E7E781')
    ap.add_argument('--height', type=float, default=0.3)
    args = ap.parse_args()

    drone = CrazyflieController(CrazyflieConfig(uri=args.uri, hover_z=args.height))
    if not drone.is_connected:
        print('FAIL: not connected.')
        return

    t0 = time.time()
    while not drone.state_ready and time.time() - t0 < 8.0:
        time.sleep(0.1)
    if not drone.state_ready:
        print('FAIL: no Lighthouse lock.')
        drone.disconnect()
        return

    commander = PositionHlCommander(drone.cf, default_height=args.height)
    input('Clear the area, then press ENTER to fly a 0.5 m square...')
    try:
        commander.take_off(height=args.height)
        time.sleep(1.0)
        for x, y in SQUARE:
            print(f'go_to ({x:.2f}, {y:.2f})')
            commander.go_to(x, y, args.height)
            time.sleep(1.5)
        commander.land()
        print('PASS: waypoint loop complete.')
    except KeyboardInterrupt:
        print('Aborted — landing.')
        commander.land()
    finally:
        drone.disconnect()


if __name__ == '__main__':
    main()
