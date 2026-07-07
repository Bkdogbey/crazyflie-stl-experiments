#!/usr/bin/env python3
"""waypoint_flight.py — fly a pdSTL-generated waypoint plan on a real Crazyflie.

Reads a plain waypoints JSON (produced by cfstl.generate_waypoints) and flies it,
logging commanded and actual position. The obstacle geometry is carried in the
JSON so the logger's safety flags always match the flown mission.

Usage:
    # dry run — validate the plan and exercise logging, no hardware needed
    python -m cfstl.flight.waypoint_flight --condition pdstl --fan 12 --dry-run

    # real flight
    python -m cfstl.flight.waypoint_flight --condition pdstl --fan 12 \
        --uri radio://0/80/2M/E7E7E7E781
"""
from __future__ import annotations

import argparse
import json
import pathlib
import time

from cfstl.flight.flight_logger import FlightLogger

REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
DEFAULT_WAYPOINTS = REPO_ROOT / 'waypoints'


def load_plan(path: pathlib.Path) -> dict:
    with open(path) as fh:
        plan = json.load(fh)
    for key in ('waypoints', 'obstacles', 'metadata'):
        if key not in plan:
            raise ValueError(f'{path} missing required key {key!r}')
    return plan


def _print_plan(plan: dict) -> None:
    m = plan['metadata']
    print('--- Flight plan ---')
    print(f"  condition : {m.get('condition')}   fan(metadata): {m.get('fan')}")
    print(f"  z_height  : {m.get('z_height')} m   P(sat): "
          f"before={m.get('rho_before')}  after={m.get('rho_after')}")
    print(f"  waypoints : {len(plan['waypoints'])}")
    print(f"  obstacles : {plan['obstacles']}")
    print(f"  goal      : {plan['goal']}")
    print('-------------------')


def _all_outside(x, y, obstacles) -> bool:
    return all(not (o[0] <= x <= o[1] and o[2] <= y <= o[3]) for o in obstacles)


def dry_run(plan: dict, fan_speed: int) -> None:
    condition = plan['metadata'].get('condition', 'pdstl')
    logger = FlightLogger(condition, fan_speed=fan_speed, obstacles=plan['obstacles'])
    logger.start()
    logger.start_actual_logging(lambda: (0.0, 0.0, 0.0))
    for x, y, z in plan['waypoints']:
        logger.log_waypoint(x, y, z)
        time.sleep(0.02)
    logger.stop_actual_logging()
    cmd_path, _ = logger.save()
    unsafe = sum(1 for wp in plan['waypoints']
                 if not _all_outside(wp[0], wp[1], plan['obstacles']))
    print(f'[dry-run] {len(plan["waypoints"])} commanded waypoints, '
          f'{unsafe} inside an obstacle. Wrote {cmd_path.name}')


def fly(plan: dict, fan_speed: int, uri: str, hold_time: float = 1.0) -> None:
    """Fly the plan on real hardware via the high-level position commander."""
    # Hardware imports are lazy so --dry-run needs neither cflib nor a radio.
    from cflib.positioning.position_hl_commander import PositionHlCommander

    from irobot import CrazyflieConfig, CrazyflieController

    condition = plan['metadata'].get('condition', 'pdstl')
    z = float(plan['metadata'].get('z_height', 0.2))
    start = plan['waypoints'][0]

    drone = CrazyflieController(CrazyflieConfig(uri=uri, hover_z=z))
    if not drone.is_connected:
        raise RuntimeError(f'Could not connect to {uri}')

    t0 = time.time()
    while not drone.state_ready and time.time() - t0 < 8.0:
        time.sleep(0.1)
    if not drone.state_ready:
        raise RuntimeError('Lighthouse state not received — check base-station geometry')
    print(f'Lighthouse lock: x={drone.current_x:.3f} y={drone.current_y:.3f} z={drone.current_z:.3f}')

    commander = PositionHlCommander(drone.cf, default_height=z)
    logger = FlightLogger(condition, fan_speed=fan_speed, obstacles=plan['obstacles'])
    try:
        commander.take_off(height=z)
        time.sleep(1.0)
        commander.go_to(start[0], start[1], z)
        time.sleep(1.0)

        logger.start()
        logger.start_actual_logging(
            lambda: (drone.current_x, drone.current_y, drone.current_z)
        )
        for x, y, wz in plan['waypoints']:
            print(f'go_to ({x:.3f}, {y:.3f}, {wz:.2f})')
            commander.go_to(x, y, wz)
            logger.log_waypoint(x, y, wz)
            time.sleep(0.1)
        time.sleep(hold_time)
    except Exception as exc:
        print(f'[waypoint_flight] Exception during flight: {exc}')
        logger.mark_crashed()
        raise
    finally:
        logger.stop_actual_logging()
        logger.save()
        try:
            commander.land()
        except Exception:
            drone.land(z_hold=z)
        drone.disconnect()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--waypoints', help='path to a waypoints JSON')
    ap.add_argument('--condition', choices=['pdstl', 'deterministic'],
                    help='resolve waypoints/waypoints_<condition>.json if --waypoints omitted')
    ap.add_argument('--fan', type=int, default=0, choices=[0, 6, 12, 18])
    ap.add_argument('--uri', default='radio://0/80/2M/E7E7E7E781')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    if args.waypoints:
        wp_path = pathlib.Path(args.waypoints)
    elif args.condition:
        wp_path = DEFAULT_WAYPOINTS / f'waypoints_{args.condition}.json'
    else:
        ap.error('provide --waypoints or --condition')

    plan = load_plan(wp_path)
    _print_plan(plan)
    if args.dry_run:
        dry_run(plan, args.fan)
    else:
        fly(plan, args.fan, args.uri)


if __name__ == '__main__':
    main()
