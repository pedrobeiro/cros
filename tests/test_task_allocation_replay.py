from types import SimpleNamespace

import pytest

from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)
from tcc_task_allocation.models import (
    AllocationInput,
    FlightTask,
    MissionConfig,
)
from tcc_task_allocation.results import save_run
from tcc_task_allocation.schedule import (
    MissionSchedule,
    ScheduledVisit,
)
from tcc_task_allocation.schedule_validation import validate_schedule
from tcc_task_allocation.replay import Replay, point_on_path


@pytest.fixture
def replay(tmp_path):
    road = RoadNetwork()
    road.add_node(RoadNode(0, (0, 0)))
    road.add_node(RoadNode(1, (10, 0)))
    road.add_edge(RoadEdge(0, 0, 1))

    scenario = Scenario(road)
    scenario.add_waypoint(Waypoint(0, (2, 3)))
    scenario.add_waypoint(Waypoint(1, (6, 3)))

    data = AllocationInput(
        scenario,
        MissionConfig(2, 5, 2, (0, 0)),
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
        "replay",
        "",
        "",
    )

    schedule = MissionSchedule(
        (
            ScheduledVisit("depot_start", 0, 0),
            ScheduledVisit("route_7_b", 3, 3, 0),
            ScheduledVisit("route_7_a", 5, 7, 0),
            ScheduledVisit("depot_end", 8, 8),
        )
    )
    report = validate_schedule(data, schedule)

    result = SimpleNamespace(
        status="TEST",
        status_code=0,
        runtime=0,
        solution_count=1,
        objective=report.makespan,
        lower_bound=None,
        mip_gap=None,
        baseline_makespan=8,
        schedule=schedule,
        report=report,
    )

    return Replay(save_run(data, result, tmp_path))


def test_bent_path_uses_distance():
    assert point_on_path(
        ((0, 0), (3, 0), (3, 4)),
        .5,
    ) == pytest.approx((3, .5))


def test_zero_length_segments():
    assert point_on_path(
        ((1, 1), (1, 1)),
        .5,
    ) == (1, 1)

    assert point_on_path(
        ((0, 0), (0, 0), (2, 0)),
        .5,
    ) == (1, 0)


def test_onboard_follows_ugv(replay):
    ugv, drones = replay.at(2)

    assert ugv.position == pytest.approx((4, 0))
    assert all(
        drone.state == "onboard"
        and drone.position == ugv.position
        for drone in drones
    )


def test_launch_and_reverse_orientation(replay):
    assert replay.at(3)[1][0].state == "flight"
    assert replay.at(3)[1][0].position == (6, 0)

    assert replay.at(3.6)[1][0].position == pytest.approx(
        (6, 3)
    )
    assert replay.at(4)[1][0].position == pytest.approx(
        (4, 3)
    )


def test_landing_is_not_recovery(replay):
    ugv, drones = replay.at(6)

    assert ugv.state == "wait"
    assert ugv.position == (2, 0)
    assert drones[0].state == "ground"
    assert drones[0].elapsed == pytest.approx(1)
    assert replay.at(5)[1][0].state == "ground"


def test_recovery_and_return(replay):
    assert replay.at(7)[1][0].state == "onboard"

    ugv, drones = replay.at(7.5)
    assert ugv.position == pytest.approx((1, 0))
    assert drones[0].position == ugv.position

    assert replay.at(8)[0].state == "finished"
    assert replay.at(8)[0].position == (0, 0)


def test_time_bounds(replay):
    assert replay.at(-10) == replay.at(0)
    assert replay.at(100) == replay.at(8)

    with pytest.raises(ValueError):
        replay.at(float("nan"))