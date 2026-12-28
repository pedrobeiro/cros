"""Inspect stage-2 events, road costs and flight durations."""

import argparse
from pathlib import Path

from tcc_task_allocation.io import (
    load_allocation_input,
)
from tcc_task_allocation.travel import (
    build_travel_data,
)


def print_matrix(
    title,
    matrix,
) -> None:
    print(f"\n{title}")

    print(
        "     "
        + " ".join(
            f"{i:>9}"
            for i in range(len(matrix))
        )
    )

    for index, row in enumerate(matrix):
        print(
            f"{index:>4} "
            + " ".join(
                f"{value:9.3f}"
                for value in row
            )
        )


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__,
    )

    parser.add_argument(
        "--input",
        type=Path,
        required=True,
    )

    parser.add_argument(
        "--show-matrices",
        action="store_true",
    )

    args = parser.parse_args()

    try:
        data = load_allocation_input(
            args.input
        )

        travel = build_travel_data(
            data
        )

    except (
        ValueError,
        OSError,
        KeyError,
        TypeError,
    ) as error:
        parser.exit(
            2,
            f"Input error: {error}\n",
        )

    print(
        f"Scenario: {data.scenario_name}"
    )

    print(
        f"Events: {len(travel.events)}"
    )

    print(
        "Matrix order only; "
        "this is not an execution sequence."
    )

    for index, event in enumerate(
        travel.events
    ):
        x, y = event.position

        print(
            f"{index:>2}: "
            f"{event.event_id:<16} "
            f"({x:.3f}, {y:.3f})"
        )

    print(
        "\nFlight durations "
        f"({data.mission.time_unit}):"
    )

    for route_id, duration in (
        travel.flight_durations.items()
    ):
        print(
            f"Route {route_id}: "
            f"{duration:.6f}"
        )

    print(
        "\nAll mission events are connected "
        "through the road network."
    )

    if args.show_matrices:
        print_matrix(
            "UGV distances "
            f"({data.mission.distance_unit})",
            travel.ugv_distances,
        )

        print_matrix(
            "UGV times "
            f"({data.mission.time_unit})",
            travel.ugv_times,
        )


if __name__ == "__main__":
    main()