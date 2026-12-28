"""Schedule records and a deterministic sequential reference."""

from dataclasses import dataclass

from tcc_task_allocation.models import AllocationInput
from tcc_task_allocation.travel import build_travel_data


@dataclass(frozen=True)
class ScheduledVisit:
    event_id: str
    arrival: float
    departure: float
    drone_id: int | None = None


@dataclass(frozen=True)
class MissionSchedule:
    visits: tuple[ScheduledVisit, ...]


@dataclass(frozen=True)
class FlightExecution:
    route_id: int
    drone_id: int
    launch_event: str
    recovery_event: str
    launch_time: float
    landing_time: float
    recovery_time: float


@dataclass(frozen=True)
class ScheduleReport:
    makespan: float
    ugv_travel_time: float
    ugv_wait_time: float
    uav_flight_time: float
    uav_ground_wait_time: float
    flights: tuple[FlightExecution, ...]


def build_sequential_schedule(
    data: AllocationInput,
) -> MissionSchedule:
    """Use saved route order, A -> B, and drone 0 for every flight.

    Operations take zero time. Recovered drones have an immediately
    usable battery. A drone arriving before the UGV waits on the ground.
    """
    travel = build_travel_data(data)

    visits = [
        ScheduledVisit(
            "depot_start",
            0.0,
            0.0,
        )
    ]

    def arrival_at(event_id: str) -> float:
        previous = visits[-1]

        i = travel.index(previous.event_id)
        j = travel.index(event_id)

        return (
            previous.departure
            + travel.ugv_times[i][j]
        )

    for flight in data.flights:
        launch = arrival_at(
            flight.event_a_id
        )

        visits.append(
            ScheduledVisit(
                flight.event_a_id,
                launch,
                launch,
                0,
            )
        )

        arrival = arrival_at(
            flight.event_b_id
        )

        recovery = max(
            arrival,
            launch
            + travel.flight_durations[flight.route_id],
        )

        visits.append(
            ScheduledVisit(
                flight.event_b_id,
                arrival,
                recovery,
                0,
            )
        )

    end = arrival_at("depot_end")

    visits.append(
        ScheduledVisit(
            "depot_end",
            end,
            end,
        )
    )

    return MissionSchedule(
        tuple(visits)
    )