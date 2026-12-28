"""Build, validate and inspect the sequential reference schedule."""

import argparse
from pathlib import Path

from tcc_task_allocation.io import load_allocation_input
from tcc_task_allocation.schedule import build_sequential_schedule
from tcc_task_allocation.schedule_validation import validate_schedule


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__,
    )

    parser.add_argument(
        "--input",
        type=Path,
        required=True,
    )

    args = parser.parse_args()

    try:
        data = load_allocation_input(
            args.input
        )

        schedule = build_sequential_schedule(
            data
        )

        report = validate_schedule(
            data,
            schedule,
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

    actions = {}

    for flight in report.flights:
        actions[flight.launch_event] = "launch"
        actions[flight.recovery_event] = "recover"

    print(
        f"Scenario: {data.scenario_name}"
    )

    print(
        "Sequential reference: "
        "saved order, A -> B, drone 0."
    )

    print(
        f"All times in {data.mission.time_unit}."
    )

    print(
        f"{'Event':<18} "
        f"{'Action':<9} "
        f"{'Drone':>5} "
        f"{'Arrival':>12} "
        f"{'Departure':>12} "
        f"{'UGV wait':>12}"
    )

    for visit in schedule.visits:
        drone = (
            "-"
            if visit.drone_id is None
            else str(visit.drone_id)
        )

        print(
            f"{visit.event_id:<18} "
            f"{actions.get(visit.event_id, 'depot'):<9} "
            f"{drone:>5} "
            f"{visit.arrival:12.6f} "
            f"{visit.departure:12.6f} "
            f"{visit.departure - visit.arrival:12.6f}"
        )

    print("\nVALID schedule")

    print(
        f"Makespan: {report.makespan:.6f}"
    )

    print(
        "UGV travel time: "
        f"{report.ugv_travel_time:.6f}"
    )

    print(
        "UGV wait time: "
        f"{report.ugv_wait_time:.6f}"
    )

    print(
        "Total UAV flight time: "
        f"{report.uav_flight_time:.6f}"
    )

    print(
        "Total UAV ground wait: "
        f"{report.uav_ground_wait_time:.6f}"
    )


if __name__ == "__main__":
    main()