"""Prepare fixed flights for allocation; no solver is required."""
import argparse
from pathlib import Path

from tcc_routing.io import load_scenario
from tcc_task_allocation.io import prepare_from_files, save_allocation_input
from tcc_task_allocation.models import MissionConfig


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", type=Path, required=True)
    parser.add_argument("--routes", type=Path, required=True)
    parser.add_argument("--num-drones", type=int, required=True)
    parser.add_argument("--uav-speed", type=float, required=True)
    parser.add_argument("--ugv-speed", type=float, required=True)
    depot = parser.add_mutually_exclusive_group(required=True)
    depot.add_argument("--depot", nargs=2, type=float, metavar=("X", "Y"))
    depot.add_argument("--depot-node", type=int)
    parser.add_argument("--distance-unit", default="map_unit")
    parser.add_argument("--time-unit", default="s")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.depot_node is not None:
            scenario = load_scenario(args.scenario)
            if args.depot_node not in scenario.road.nodes:
                raise ValueError(f"Unknown depot node: {args.depot_node}")
            position = scenario.road.nodes[args.depot_node].position
        else:
            position = tuple(args.depot)
        data = prepare_from_files(
            args.scenario, args.routes,
            MissionConfig(args.num_drones, args.uav_speed, args.ugv_speed,
                          position, args.distance_unit, args.time_unit),
        )
        path = save_allocation_input(data, args.output)
    except (ValueError, OSError, KeyError, TypeError) as error:
        parser.exit(2, f"Input error: {error}\n")
    print(f"Validated: {len(data.flights)} flights; {len(data.scenario.waypoints)} waypoints")
    print(f"Total UAV distance: {data.total_distance:.6f} {data.mission.distance_unit}")
    print(f"Endpoint events: {2 * len(data.flights)} (before depot events)")
    print(f"Saved: {path}")


if __name__ == "__main__":
    main()
