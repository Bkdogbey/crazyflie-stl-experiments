#!/usr/bin/env python3
"""test3_hover — takeoff, hold a low hover, land. First powered-flight check.

Keep a hand near the kill switch. Flies at a low height on purpose.

    python -m cfstl.flight.recipes.test3_hover \
        --uri radio://0/80/2M/E7E7E7E781 --height 0.3
"""
from __future__ import annotations

import argparse
import time

from irobot import CrazyflieConfig, CrazyflieController


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--uri', default='radio://0/80/2M/E7E7E7E781')
    ap.add_argument('--height', type=float, default=0.3)
    ap.add_argument('--hover', type=float, default=3.0, help='hover seconds')
    args = ap.parse_args()

    drone = CrazyflieController(CrazyflieConfig(uri=args.uri, hover_z=args.height))
    if not drone.is_connected:
        print('FAIL: not connected.')
        return

    t0 = time.time()
    while not drone.state_ready and time.time() - t0 < 8.0:
        time.sleep(0.1)

    input(f'Ready to hover at {args.height} m. Clear the area, then press ENTER...')
    try:
        drone.takeoff(z_hold=args.height, duration=3.0)
        print(f'Hovering {args.hover:.0f} s ...')
        end = time.time() + args.hover
        while time.time() < end:
            drone.cf.commander.send_hover_setpoint(0.0, 0.0, 0.0, args.height)
            time.sleep(0.1)
        drone.land(z_hold=args.height)
        print('PASS: hover complete.')
    except KeyboardInterrupt:
        print('Aborted — landing.')
        drone.land(z_hold=args.height)
    finally:
        drone.disconnect()


if __name__ == '__main__':
    main()
