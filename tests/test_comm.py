import pytest

from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)
from tcc_task_allocation.comm import (
    build_comm_plan,
    check_schedule,
    max_link_distance,
    point_at,
    unreachable_waypoints,
)
from tcc_task_allocation.milp import solve_allocation
from tcc_task_allocation.models import (
    AllocationInput,
    FlightTask,
    MissionConfig,
)
from tcc_task_allocation.travel import build_travel_data


def mission(R_flights=None):
    road = RoadNetwork()
    road.add_node(RoadNode(0, (0, 0)))
    road.add_node(RoadNode(1, (10, 0)))
    road.add_edge(RoadEdge(0, 0, 1))
    scenario = Scenario(road)
    for i, p in enumerate([(2, 3), (6, 3), (9, 2)]):
        scenario.add_waypoint(Waypoint(i, p))
    flights = (
        FlightTask(7, (0, 1), (2, 0), (6, 0), 10),
        FlightTask(19, (2,), (9, 0), (9, 0), 4),
    )
    return AllocationInput(
        scenario, MissionConfig(1, 2, 2, (0, 0)), flights, 100, "m", "", ""
    )


def test_point_at_clamps():
    line = [(0, 0), (10, 0)]
    assert point_at(line, 1, 4) == (4, 0)
    assert point_at(line, 1, 99) == (10, 0)


def test_max_link_distance_static_and_following():
    uav = [(0, 0), (10, 0)]
    assert max_link_distance(uav, 1, [(0, 0)], 1, 10) == pytest.approx(10)
    assert max_link_distance(uav, 1, uav, 1, 10) == pytest.approx(0)


def test_max_link_distance_bent_path_peak_at_vertex():
    uav = [(0, 0), (0, 4), (0, 0)]
    # UGV parado na origem: o pico (4) esta no vertice intermediario.
    assert max_link_distance(uav, 1, [(0, 0)], 1, 8) == pytest.approx(4)


def test_unreachable_waypoints():
    data = mission()
    far = dict(unreachable_waypoints(data.scenario, 2.5))
    assert set(far) == {0, 1}
    assert far[0] == pytest.approx(3)
    assert unreachable_waypoints(data.scenario, 3) == []


def test_huge_radius_matches_baseline():
    data = mission()
    free = solve_allocation(data, log=False, time_limit=30)
    tied = solve_allocation(
        data, log=False, time_limit=30,
        comm={"enabled": True, "radius": 1e6},
    )
    assert tied.status == "OPTIMAL"
    assert tied.objective == pytest.approx(free.objective, abs=1e-6)
    assert tied.comm["flights_violating"] == 0


def test_disabled_comm_is_ignored():
    data = mission()
    a = solve_allocation(data, log=False, time_limit=30)
    b = solve_allocation(
        data, log=False, time_limit=30,
        comm={"enabled": False, "radius": 1.0},
    )
    assert a.objective == pytest.approx(b.objective, abs=1e-9)
    assert b.comm is None


def test_untrackable_flight_is_reported_infeasible():
    data = mission()
    plan = build_comm_plan(data, build_travel_data(data), 3.5)
    assert 7 in plan.infeasible_routes
    result = solve_allocation(
        data, log=False, comm={"enabled": True, "radius": 3.5}
    )
    assert result.status == "INFEASIBLE_COMM"
    assert result.schedule is None


def test_tight_radius_has_zero_violation_and_costs_time():
    data = mission()
    free = solve_allocation(data, log=False, time_limit=30)
    tied = solve_allocation(
        data, log=False, time_limit=30,
        comm={"enabled": True, "radius": 5.0},
    )
    assert tied.schedule is not None
    assert tied.objective >= free.objective - 1e-6
    summary = check_schedule(data, tied.schedule, 5.0)
    assert summary["flights_violating"] == 0
    assert summary["max_distance"] <= 5.0 + 1e-6
