from dataclasses import replace
from itertools import permutations
from math import dist, inf
from types import SimpleNamespace

import pytest
from gurobipy import GRB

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
from tcc_task_allocation.milp import (
    solve_allocation,
    _solution_stats,
    _status_name,
)


def example(
    drones=1,
    coincident=False,
):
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

    if coincident:
        points = [
            (2, 3),
            (2, 4),
        ]

        flights = (
            FlightTask(
                7,
                (0,),
                (2, 0),
                (2, 0),
                6,
            ),
            FlightTask(
                19,
                (1,),
                (2, 0),
                (2, 0),
                8,
            ),
        )

        depot = (2, 0)

    else:
        points = [
            (2, 3),
            (6, 3),
            (9, 2),
        ]

        flights = (
            FlightTask(
                7,
                (0, 1),
                (2, 0),
                (6, 0),
                10,
            ),
            FlightTask(
                19,
                (2,),
                (9, 0),
                (9, 0),
                4,
            ),
        )

        depot = (0, 0)

    for index, position in enumerate(points):
        scenario.add_waypoint(
            Waypoint(index, position)
        )

    return AllocationInput(
        scenario,
        MissionConfig(
            drones,
            2,
            2,
            depot,
        ),
        flights,
        100,
        "manual",
        "",
        "",
    )


def enumerate_optimum(data):
    """Independent oracle for single-straight-road examples."""
    endpoints = [
        (
            flight.route_id,
            side,
            position,
        )
        for flight in data.flights
        for side, position in (
            ("a", flight.endpoint_a),
            ("b", flight.endpoint_b),
        )
    ]

    durations = {
        flight.route_id: (
            flight.distance
            / data.mission.uav_speed
        )
        for flight in data.flights
    }

    best = inf

    for sequence in permutations(endpoints):
        now = 0.0
        position = data.mission.depot
        active = {}
        available = data.mission.num_drones

        for route, _, target in sequence:
            now += (
                dist(position, target)
                / data.mission.ugv_speed
            )

            position = target

            if route not in active:
                if available == 0:
                    break

                available -= 1
                active[route] = now

            else:
                now = max(
                    now,
                    active.pop(route)
                    + durations[route],
                )

                available += 1

        else:
            now += (
                dist(
                    position,
                    data.mission.depot,
                )
                / data.mission.ugv_speed
            )

            best = min(best, now)

    return best


@pytest.mark.parametrize(
    "drones",
    [1, 2],
)
@pytest.mark.parametrize(
    "coincident",
    [False, True],
)
def test_matches_exhaustive_enumeration(
    drones,
    coincident,
):
    data = example(
        drones,
        coincident,
    )

    result = solve_allocation(
        data,
        time_limit=20,
        mip_gap=0,
        log=False,
    )

    assert result.status == "OPTIMAL"
    assert result.report is not None

    expected = enumerate_optimum(data)

    assert result.report.makespan == pytest.approx(
        expected
    )

    assert result.objective == pytest.approx(
        expected
    )

    assert result.lower_bound == pytest.approx(
        expected
    )

    assert result.mip_gap == pytest.approx(0)

    assert (
        result.report.makespan
        <= result.baseline_makespan + 1e-6
    )

    if coincident:
        assert result.report.makespan == pytest.approx(
            7 if drones == 1 else 4
        )


def test_one_flight_manual_optimum():
    data = example()

    data.scenario.waypoints.pop(2)

    data = replace(
        data,
        flights=(data.flights[0],),
    )

    result = solve_allocation(
        data,
        time_limit=20,
        mip_gap=0,
        log=False,
    )

    assert result.status == "OPTIMAL"

    # A->B: 1 + max(5, 2) + 3
    # B->A: 3 + max(5, 2) + 1
    assert result.report.makespan == pytest.approx(9)


def test_three_flights_matches_enumeration():
    data = example(2)

    data.scenario.add_waypoint(
        Waypoint(3, (4, 5))
    )

    data = replace(
        data,
        flights=data.flights + (
            FlightTask(
                31,
                (3,),
                (4, 0),
                (4, 0),
                10,
            ),
        ),
    )

    result = solve_allocation(
        data,
        time_limit=20,
        mip_gap=0,
        log=False,
    )

    assert result.status == "OPTIMAL"

    assert result.report.makespan == pytest.approx(
        enumerate_optimum(data)
    )


def test_no_incumbent_does_not_read_solution_attributes():
    class NoIncumbent:
        SolCount = 0

        @property
        def ObjVal(self):
            raise AssertionError(
                "Must not read ObjVal without a solution"
            )

        @property
        def MIPGap(self):
            raise AssertionError(
                "Must not read MIPGap without a solution"
            )

    assert _solution_stats(
        NoIncumbent()
    ) == (None, None)

    assert _status_name(
        GRB.TIME_LIMIT
    ) == "TIME_LIMIT"


def test_incumbent_stats_preserve_nonzero_gap():
    model = SimpleNamespace(
        SolCount=1,
        ObjVal=10.0,
        MIPGap=0.25,
    )

    assert _solution_stats(
        model
    ) == (10.0, 0.25)


@pytest.mark.parametrize(
    "kwargs",
    [
        {"time_limit": 0},
        {"time_limit": float("nan")},
        {"mip_gap": -1},
        {"mip_gap": float("inf")},
    ],
)
def test_invalid_parameters(kwargs):
    with pytest.raises(ValueError):
        solve_allocation(
            example(),
            log=False,
            **kwargs,
        )