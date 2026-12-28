"""Equivalencia entre as codificacoes legacy e linear (eqs. 16-23)."""

import random

import pytest

from tcc_routing.geometry import closest_point_on_road_network
from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)
from tcc_task_allocation.comm import build_comm_plan, check_schedule
from tcc_task_allocation.milp import solve_allocation
from tcc_task_allocation.models import (
    AllocationInput,
    FlightTask,
    MissionConfig,
)
from tcc_task_allocation.travel import build_travel_data

OPTS = dict(log=False, time_limit=20, threads=2, mip_gap=0.0)


def instance(seed, n_flights=None, n_points=None):
    rng = random.Random(seed)
    road = RoadNetwork()
    for i, p in enumerate([(100, 100), (160, 100), (220, 100), (160, 150)]):
        road.add_node(RoadNode(i, p))
    for e, (u, v) in enumerate([(0, 1), (1, 2), (1, 3)]):
        road.add_edge(RoadEdge(e, u, v))
    scenario = Scenario(road)
    n_points = n_points or rng.randint(7, 10)
    n_flights = n_flights or rng.randint(3, 4)
    pts = []
    for i in range(n_points):
        p = (rng.uniform(100, 220), rng.uniform(65, 135))
        scenario.add_waypoint(Waypoint(i, p))
        pts.append(p)
    groups = [[] for _ in range(n_flights)]
    for i in range(n_points):
        groups[i % n_flights].append(i)

    flights = []
    for k, g in enumerate(groups):
        a = closest_point_on_road_network(pts[g[0]], road).point
        b = closest_point_on_road_network(pts[g[-1]], road).point
        line = [a, *(pts[i] for i in g), b]
        length = sum(
            ((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2) ** 0.5
            for p, q in zip(line, line[1:])
        )
        flights.append(FlightTask(k, tuple(g), a, b, length))
    return AllocationInput(
        scenario,
        MissionConfig(rng.randint(1, 3), 3, 1, (100, 100)),
        tuple(flights),
        1e6,
        f"lin{seed}",
        "",
        "",
    )


def feasible_radius(data, seed):
    """Menor raio de uma grade para o qual o plano nao e inviavel."""
    travel = build_travel_data(data)
    for r in (25, 30, 35, 45, 60, 80, 120):
        if not build_comm_plan(data, travel, r).infeasible_routes:
            return r + (seed % 3) * 5
    return None


def solve(data, radius, encoding, **extra):
    comm = {"enabled": True, "radius": radius, "encoding": encoding, **extra}
    return solve_allocation(data, comm=comm, **OPTS)


CASES = list(range(1, 15))


@pytest.mark.parametrize("seed", CASES)
def test_linear_not_worse_and_no_violation(seed):
    data = instance(seed)
    radius = feasible_radius(data, seed)
    if radius is None:
        pytest.skip("sem raio viavel na grade")
    legacy = solve(data, radius, "legacy")
    linear = solve(data, radius, "linear")
    assert legacy.status == "OPTIMAL" and linear.status == "OPTIMAL"
    assert linear.objective <= legacy.objective + 1e-6
    for res in (legacy, linear):
        summary = check_schedule(data, res.schedule, radius)
        assert summary["flights_violating"] == 0


def test_enough_instances_were_compared():
    ok = 0
    for seed in CASES:
        data = instance(seed)
        ok += feasible_radius(data, seed) is not None
    assert ok >= 10


@pytest.mark.parametrize("seed", [1, 7, 13, 16])
def test_equal_when_mode_is_forced_by_data(seed):
    """Se nenhum voo admite regiao estatica o modo vem dos dados: iguais."""
    data = instance(seed)
    travel = build_travel_data(data)
    for r in range(15, 100, 3):
        plan = build_comm_plan(data, travel, r)
        if not plan.infeasible_routes and not any(
            f.static_valid for f in plan.flights.values()
        ):
            break
    else:
        pytest.skip("sem raio com modo forcado")
    a = solve(data, r, "legacy")
    b = solve(data, r, "linear")
    assert b.objective == pytest.approx(a.objective, abs=1e-6)


@pytest.mark.parametrize("seed", CASES[:5])
def test_forced_direct_is_not_better_than_free_and_is_safe(seed):
    data = instance(seed)
    radius = feasible_radius(data, seed)
    if radius is None:
        pytest.skip("sem raio viavel")
    travel = build_travel_data(data)
    plan = build_comm_plan(data, travel, radius)
    free = solve(data, radius, "linear")
    direct = solve(data, radius, "linear", mode="direct")
    if not all(
        f.direct_ok[True] or f.direct_ok[False]
        for f in plan.flights.values()
    ):
        assert direct.schedule is None
        return
    if direct.schedule is None:
        return
    assert direct.objective >= free.objective - 1e-6
    assert check_schedule(data, direct.schedule, radius)[
        "flights_violating"
    ] == 0


def test_legacy_is_default_and_huge_radius_matches_baseline():
    data = instance(3)
    free = solve_allocation(data, **OPTS)
    default = solve_allocation(
        data, comm={"enabled": True, "radius": 1e6}, **OPTS
    )
    lin = solve(data, 1e6, "linear")
    assert default.objective == pytest.approx(free.objective, abs=1e-6)
    assert lin.objective == pytest.approx(free.objective, abs=1e-6)
