"""Validate schedules without depending on how they were constructed."""

from math import isclose, isfinite

from tcc_task_allocation.models import AllocationInput
from tcc_task_allocation.schedule import (
    FlightExecution,
    MissionSchedule,
    ScheduleReport,
)
from tcc_task_allocation.travel import build_travel_data


TIME_TOL = 1e-6


class ScheduleValidationError(ValueError):
    """A schedule violates mission timing or resource constraints."""


def _require(
    condition: bool,
    message: str,
) -> None:
    if not condition:
        raise ScheduleValidationError(message)


def _same(
    a: float,
    b: float,
) -> bool:
    return isclose(
        a,
        b,
        abs_tol=TIME_TOL,
        rel_tol=0.0,
    )


def validate_schedule(
    data: AllocationInput,
    schedule: MissionSchedule,
) -> ScheduleReport:
    """Operations occur at departure, in the exact order of visits.

    The first endpoint of a flight is its launch; the second is recovery.

    Both orientations and concurrent flights are supported.
    Drone IDs start at zero.

    No schedule is constructed or repaired by this validator.
    """
    travel = build_travel_data(data)

    events = {
        event.event_id: event
        for event in travel.events
    }

    visits = schedule.visits

    _require(
        bool(visits),
        "Empty schedule.",
    )

    ids = [
        visit.event_id
        for visit in visits
    ]

    _require(
        len(ids) == len(set(ids)),
        "Duplicate event.",
    )

    _require(
        set(ids) == set(events),
        "Missing or unknown events.",
    )

    _require(
        ids[0] == "depot_start"
        and ids[-1] == "depot_end",
        "Schedule must start and end at the depot.",
    )

    for visit in visits:
        for value in (
            visit.arrival,
            visit.departure,
        ):
            _require(
                type(value) in (int, float)
                and isfinite(value)
                and value >= 0,
                f"{visit.event_id}: invalid time.",
            )

        _require(
            visit.departure >= visit.arrival,
            f"{visit.event_id}: departure before arrival.",
        )

    _require(
        _same(visits[0].arrival, 0)
        and _same(visits[0].departure, 0),
        "Initial depot times must be zero.",
    )

    onboard = set(
        range(data.mission.num_drones)
    )

    active = {}
    completed = set()
    executions = []

    travel_time = 0.0
    wait_time = 0.0

    for index, visit in enumerate(visits):
        event = events[visit.event_id]

        if index:
            previous = visits[index - 1]

            i = travel.index(
                previous.event_id
            )

            j = travel.index(
                visit.event_id
            )

            duration = travel.ugv_times[i][j]

            expected = (
                previous.departure
                + duration
            )

            _require(
                _same(
                    visit.arrival,
                    expected,
                ),
                f"{visit.event_id}: "
                f"arrival {visit.arrival} "
                f"!= expected {expected}.",
            )

            travel_time += duration

        wait_time += (
            visit.departure
            - visit.arrival
        )

        if event.route_id is None:
            _require(
                visit.drone_id is None,
                "Depot visit must not assign a drone.",
            )
            continue

        drone = visit.drone_id

        _require(
            type(drone) is int
            and 0 <= drone < data.mission.num_drones,
            f"{visit.event_id}: invalid drone_id.",
        )

        route_id = event.route_id

        _require(
            route_id not in completed,
            f"Route {route_id}: already completed.",
        )

        if route_id not in active:
            _require(
                drone in onboard,
                f"{visit.event_id}: "
                f"drone {drone} is unavailable.",
            )

            onboard.remove(drone)

            active[route_id] = (
                drone,
                visit.event_id,
                visit.departure,
            )

        else:
            (
                assigned,
                launch_event,
                launch_time,
            ) = active[route_id]

            _require(
                drone == assigned,
                f"Route {route_id}: recovery drone mismatch.",
            )

            landing = (
                launch_time
                + travel.flight_durations[route_id]
            )

            _require(
                visit.departure + TIME_TOL >= landing,
                f"Route {route_id}: "
                "recovery before flight completion.",
            )

            executions.append(
                FlightExecution(
                    route_id,
                    drone,
                    launch_event,
                    visit.event_id,
                    launch_time,
                    landing,
                    visit.departure,
                )
            )

            onboard.add(drone)
            del active[route_id]
            completed.add(route_id)

    _require(
        not active
        and len(completed) == len(data.flights),
        "Incomplete flights at mission end.",
    )

    _require(
        onboard
        == set(range(data.mission.num_drones)),
        "Not all drones returned.",
    )

    return ScheduleReport(
        makespan=visits[-1].departure,
        ugv_travel_time=travel_time,
        ugv_wait_time=wait_time,
        uav_flight_time=sum(
            travel.flight_durations.values()
        ),
        uav_ground_wait_time=sum(
            max(
                0.0,
                flight.recovery_time
                - flight.landing_time,
            )
            for flight in executions
        ),
        flights=tuple(executions),
    )
