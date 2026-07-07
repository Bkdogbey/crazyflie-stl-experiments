#!/usr/bin/env python3
"""test1_connect — confirm the radio link and arming.

    python -m cfstl.flight.recipes.test1_connect \
        --uri radio://0/80/2M/E7E7E7E781
"""
from __future__ import annotations

import argparse

from irobot import CrazyflieConfig, CrazyflieController


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--uri', default='radio://0/80/2M/E7E7E7E781')
    args = ap.parse_args()

    print(f'Connecting to {args.uri} ...')
    drone = CrazyflieController(CrazyflieConfig(uri=args.uri))
    if drone.is_connected:
        print('PASS: connected.', drone.get_status())
    else:
        print('FAIL: could not connect. Check radio, channel, and drone power.')
    drone.disconnect()


if __name__ == '__main__':
    main()
