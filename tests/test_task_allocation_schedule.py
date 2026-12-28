from dataclasses import replace
from pathlib import Path
import subprocess
import sys

import pytest

from tcc_routing.io import load_scenario
from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)
from tcc_task_allocation.io import (
    prepare_from_files,
    save_allocation_input,
)
from tcc_task_allocation.models import (
    AllocationInput,
    FlightTask,
    MissionConfig,
)
from tcc_task_allocation.schedule import (
    MissionSchedule,
    ScheduledVisit,
    build_sequential_schedule,
)
from tcc_task_allocation.schedule_validation import (
    ScheduleValidationError,
    validate_schedule,
)


def single_flight(uav_speed=2):
    road = RoadNetwork()

    road.add_node(
        RoadNode(0, (0, 0))
    )
    road.add_node(
        RoadNode(1, (10, 0))
    )
    road.add_edge(
        RoadEdge(0, 0, 1)
    )

    scenario = Scenario(road)

    scenario.add_waypoint(
        Waypoint(0, (2, 3))
    )
    scenario.add_waypoint(
        Waypoint(1, (6, 3))
    )

    return AllocationInput(
        scenario,
        MissionConfig(
            1,
            uav_speed,
            2,
            (0, 0),
        ),
        (
            FlightTask(
                7,
                (0, 1),
                (2, 0),
                (6, 0),
                10,
            ),
        ),
        100,
        "manual",
        "",
        "",
    )


def concurrent_case():
    data = single_flight()

    scenario = Scenario(
        data.scenario.road
    )

    scenario.add_waypoint(
        Waypoint(0, (2, 3))
    )
    scenario.add_waypoint(
        Waypoint(1, (2, 4))
    )

    data = replace(
        data,
        scenario=scenario,
        mission=MissionConfig(
            2,
            2,
            2,
            (2, 0),
        ),
        flights=(
            FlightTask(
                7,
                (0,),
                (2, 0),
                (2, 0),
                6,
            ),
            FlightTask(
                8,
                (1,),
                (2, 0),
                (2, 0),
                8,
            ),
        ),
    )

    schedule = MissionSchedule((
        ScheduledVisit(
            "depot_start", 0, 0,
        ),
        ScheduledVisit(
            "route_7_a", 0, 0, 0,
        ),
        ScheduledVisit(
            "route_8_a", 0, 0, 1,
        ),
        ScheduledVisit(
            "route_7_b", 0, 3, 0,
        ),
        ScheduledVisit(
            "route_8_b", 3, 4, 1,
        ),
        ScheduledVisit(
            "depot_end", 4, 4,
        ),
    ))

    return data, schedule


def test_ugv_waits_for_uav():
    data = single_flight()

    schedule = build_sequential_schedule(
        data
    )

    report = validate_schedule(
        data,
        schedule,
    )

    assert report.makespan == pytest.approx(
        1 + max(5, 2) + 3
    )

    assert report.ugv_travel_time == pytest.approx(6)
    assert report.ugv_wait_time == pytest.approx(3)
    assert report.uav_ground_wait_time == 0


def test_uav_waits_for_ugv():
    data = single_flight(
        uav_speed=10
    )

    report = validate_schedule(
        data,
        build_sequential_schedule(data),
    )

    assert report.makespan == pytest.approx(6)
    assert report.ugv_wait_time == 0
    assert report.uav_ground_wait_time == pytest.approx(1)


def test_reversed_orientation():
    data = single_flight()

    schedule = MissionSchedule((
        ScheduledVisit(
            "depot_start", 0, 0,
        ),
        ScheduledVisit(
            "route_7_b", 3, 3, 0,
        ),
        ScheduledVisit(
            "route_7_a", 5, 8, 0,
        ),
        ScheduledVisit(
            "depot_end", 9, 9,
        ),
    ))

    report = validate_schedule(
        data,
        schedule,
    )

    assert report.makespan == 9
    assert report.flights[0].launch_event == "route_7_b"


def test_parallel_flights_valid():
    data, schedule = concurrent_case()

    report = validate_schedule(
        data,
        schedule,
    )

    assert report.makespan == 4
    assert report.uav_flight_time == 7
    assert report.ugv_wait_time == 4
    assert len(report.flights) == 2


def test_sequential_reference_reuses_one_drone():
    data, _ = concurrent_case()

    data = replace(
        data,
        mission=replace(
            data.mission,
            num_drones=1,
        ),
    )

    report = validate_schedule(
        data,
        build_sequential_schedule(data),
    )

    assert report.makespan == 7

    assert all(
        flight.drone_id == 0
        for flight in report.flights
    )

    assert (
        report.flights[0].recovery_time
        == report.flights[1].launch_time
    )


def test_unavailable_drone_rejected():
    data, schedule = concurrent_case()

    visits = list(schedule.visits)

    visits[2] = replace(
        visits[2],
        drone_id=0,
    )

    with pytest.raises(
        ScheduleValidationError,
        match="unavailable",
    ):
        validate_schedule(
            data,
            MissionSchedule(tuple(visits)),
        )


def test_wrong_recovery_drone_rejected():
    data, schedule = concurrent_case()

    visits = list(schedule.visits)

    visits[3] = replace(
        visits[3],
        drone_id=1,
    )

    with pytest.raises(
        ScheduleValidationError,
        match="mismatch",
    ):
        validate_schedule(
            data,
            MissionSchedule(tuple(visits)),
        )


def test_early_recovery_rejected():
    data = single_flight()

    schedule = build_sequential_schedule(
        data
    )

    visits = list(schedule.visits)

    visits[2] = replace(
        visits[2],
        departure=3,
    )

    with pytest.raises(
        ScheduleValidationError,
        match="before flight completion",
    ):
        validate_schedule(
            data,
            MissionSchedule(tuple(visits)),
        )


@pytest.mark.parametrize(
    "kind",
    [
        "empty",
        "missing",
        "duplicate",
        "unknown",
        "depot_order",
        "travel",
        "nan",
        "negative",
        "departure",
        "drone",
        "initial",
        "depot_drone",
    ],
)
def test_invalid_schedules(kind):
    data = single_flight()

    visits = list(
        build_sequential_schedule(data).visits
    )

    if kind == "empty":
        visits = []

    elif kind == "missing":
        visits.pop(2)

    elif kind == "duplicate":
        visits.insert(1, visits[1])

    elif kind == "unknown":
        visits[1] = replace(
            visits[1],
            event_id="unknown",
        )

    elif kind == "depot_order":
        visits[0], visits[-1] = (
            visits[-1],
            visits[0],
        )

    elif kind == "travel":
        visits[-1] = replace(
            visits[-1],
            arrival=8,
            departure=8,
        )

    elif kind == "nan":
        visits[1] = replace(
            visits[1],
            departure=float("nan"),
        )

    elif kind == "negative":
        visits[0] = replace(
            visits[0],
            arrival=-1,
        )

    elif kind == "departure":
        visits[1] = replace(
            visits[1],
            departure=0,
        )

    elif kind == "drone":
        visits[1] = replace(
            visits[1],
            drone_id=True,
        )

    elif kind == "initial":
        visits[0] = replace(
            visits[0],
            departure=1,
        )

    elif kind == "depot_drone":
        visits[-1] = replace(
            visits[-1],
            drone_id=0,
        )

    with pytest.raises(
        ScheduleValidationError
    ):
        validate_schedule(
            data,
            MissionSchedule(tuple(visits)),
        )


@pytest.fixture
def real_input():
    fixtures = (
        Path(__file__).parent
        / "fixtures"
        / "task_allocation"
    )

    scenario = load_scenario(
        fixtures / "reta.json"
    )

    return prepare_from_files(
        fixtures / "reta.json",
        fixtures / "reta_routes.json",
        MissionConfig(
            4,
            15,
            5,
            scenario.road.nodes[0].position,
        ),
    )


def test_real_schedule(real_input):
    schedule = build_sequential_schedule(
        real_input
    )

    report = validate_schedule(
        real_input,
        schedule,
    )

    assert len(schedule.visits) == 14
    assert len(report.flights) == 6

    assert report.makespan == pytest.approx(
        report.ugv_travel_time
        + report.ugv_wait_time
    )

    assert report.uav_flight_time == pytest.approx(
        4427.807158506381 / 15
    )

    assert all(
        flight.drone_id == 0
        for flight in report.flights
    )

    route_2 = next(
        flight
        for flight in report.flights
        if flight.route_id == 2
    )

    assert (
        route_2.recovery_time
        - route_2.launch_time
    ) == pytest.approx(
        646.4048518161817 / 15
    )


def test_preview_cli(
    real_input,
    tmp_path,
):
    path = save_allocation_input(
        real_input,
        tmp_path / "input.json",
    )

    script = (
        Path(__file__).resolve().parents[1]
        / "scripts"
        / "previews"
        / "preview_sequential_schedule.py"
    )

    result = subprocess.run(
        [
            sys.executable,
            str(script),
            "--input",
            str(path),
        ],
        capture_output=True,
        text=True,
    )

    assert result.returncode == 0, result.stderr
    assert "VALID schedule" in result.stdout