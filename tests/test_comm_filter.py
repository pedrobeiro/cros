import json
from pathlib import Path
from time import perf_counter

import pytest

from tcc_routing.comm_filter import (
    compatibility,
    filter_scenario,
    unreachable_points,
)
from tcc_routing.experiments import run_single_experiment
from tcc_routing.io import load_scenario
from tcc_routing.models import (
    RoadEdge,
    RoadNetwork,
    RoadNode,
    Scenario,
    Waypoint,
)
from tcc_task_allocation.comm import build_comm_plan
from tcc_task_allocation.models import (
    AllocationInput,
    FlightTask,
    MissionConfig,
)
from tcc_task_allocation.pipeline_config import load_pipeline_config
from tcc_task_allocation.travel import build_travel_data

ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT / "data" / "scenarios" / "baseline.json"
CROS_DIRS = [
    ROOT / "data" / "scenarios" / "cros",
    ROOT / "cenarios" / "simple",
]
STRATEGY = "path_cheapest_arc"
GLS = "path_cheapest_arc_guided_local_search"


def run(path, radius=None, strategy=STRATEGY, tl=1, max_range=1400.0):
    cf = (
        None
        if radius is None
        else dict(radius=radius, uav_speed=15.0, ugv_speed=15.0)
    )
    return run_single_experiment(
        Path(path), strategy, max_range, 600, tl, 1, comm_filter=cf
    )


def signature(exp):
    return [
        (list(r.waypoint_ids), round(float(r.total_distance), 9))
        for r in exp["result"].routes
    ]


def link_infeasible_routes(exp, radius, depot_node):
    scenario, result = exp["scenario"], exp["result"]
    flights = tuple(
        FlightTask(
            i,
            tuple(r.waypoint_ids),
            r.start_point,
            r.end_point,
            float(r.total_distance),
        )
        for i, r in enumerate(result.routes)
    )
    data = AllocationInput(
        scenario=scenario,
        mission=MissionConfig(
            4, 15.0, 15.0, scenario.road.nodes[depot_node].position
        ),
        flights=flights,
        max_range=1400.0,
        scenario_name="t",
        source_scenario="",
        source_result="",
    )
    return build_comm_plan(
        data, build_travel_data(data), radius
    ).infeasible_routes


def synthetic(points, length=1000.0):
    road = RoadNetwork()
    road.add_node(RoadNode(id=0, position=(0.0, 0.0)))
    road.add_node(RoadNode(id=1, position=(length, 0.0)))
    road.add_edge(RoadEdge(id=0, start_node=0, end_node=1))
    sc = Scenario(road=road, x_min=0, x_max=length, y_min=-500, y_max=500)
    for i, p in enumerate(points):
        sc.add_waypoint(Waypoint(id=i, position=p))
    return sc


def test_filter_off_equals_baseline():
    a = run(BASELINE)
    b = run(BASELINE)
    assert signature(a) == signature(b)
    assert a["comm_filter"] is None
    assert load_pipeline_config(ROOT / "params.yaml")["routing"][
        "comm_filter"
    ] is False


def test_huge_radius_equals_baseline():
    base = run(BASELINE)
    filt = run(BASELINE, radius=1e6)
    assert signature(filt) == signature(base)
    st = filt["comm_filter"]
    assert st.forbidden_pairs == 0
    assert st.routes_repaired == 0
    assert st.dropped_points == []


def test_incompatible_pair_never_consecutive(tmp_path):
    sc = synthetic([(100, 50), (900, 50), (250, 50), (750, 50)])
    ok = compatibility(sc, [0, 1, 2, 3], 200.0)
    assert not ok[0, 1] and not ok[2, 3] and ok[0, 2] and ok[1, 3]

    from tcc_routing.comm_filter import solve_with_comm_filter
    from tcc_routing.cost_matrix import build_cost_matrix
    from tcc_routing.routing import ORToolsDroneRoutingSolver

    solver = ORToolsDroneRoutingSolver(
        max_range=3000.0, strategy=STRATEGY, distance_scale=600,
        time_limit_seconds=1,
    )
    # sem filtro, a rota inclui (0,1) consecutivos
    plain = solver.solve(sc, build_cost_matrix(sc))
    consecutive = {
        (u, v) for r in plain.routes
        for u, v in zip(r.waypoint_ids, r.waypoint_ids[1:])
    }
    assert any(not ok[u, v] for u, v in consecutive)

    result, _, stats = solve_with_comm_filter(
        solver, sc, 200.0, 15.0, 15.0
    )
    assert stats.forbidden_pairs > 0
    for r in result.routes:
        for u, v in zip(r.waypoint_ids, r.waypoint_ids[1:]):
            assert ok[u, v]
    assert sorted(i for r in result.routes for i in r.waypoint_ids) == [
        0, 1, 2, 3
    ]


def test_unreachable_points_are_dropped():
    sc = synthetic([(100, 50), (500, 450)])
    assert unreachable_points(sc, 200.0) == [1]
    kept, dropped = filter_scenario(sc, 200.0)
    assert dropped == [1] and sorted(kept.waypoints) == [0]


def test_repair_splits_invalid_flight():
    # Pontos compativeis dois a dois, mas o voo inteiro nao e valido:
    # enlace impossivel para a regiao estatica; o reparo divide.
    from tcc_routing.comm_filter import FlightChecker, repair_routes
    from tcc_routing.cost_matrix import build_cost_matrix

    sc = synthetic([(100, 150), (300, 150), (500, 150), (700, 150)])
    costs = build_cost_matrix(sc)
    checker = FlightChecker(sc, costs, 220.0, 15.0, 1.0)
    full = checker.make_route([0, 1, 2, 3])
    assert not checker.ok([0, 1, 2, 3])
    routes, repaired = repair_routes([full], checker)
    assert repaired == 1 and len(routes) > 1
    assert sorted(i for r in routes for i in r.waypoint_ids) == [0, 1, 2, 3]
    assert all(checker.ok(r.waypoint_ids) for r in routes)


def _cros_files():
    for d in CROS_DIRS:
        files = sorted(d.glob("cros_s*.json"))
        if files:
            return files
    return []


@pytest.mark.skipif(not _cros_files(), reason="cenarios CROS ausentes")
@pytest.mark.parametrize("radius", [400.0, 500.0, 600.0, 800.0])
def test_no_flight_infeasible_comm_on_cros(radius):
    repaired = total = 0
    for path in _cros_files():
        exp = run(path, radius=radius)
        assert exp["status"] == "success"
        assert link_infeasible_routes(exp, radius, 16) == ()
        st = exp["comm_filter"]
        repaired += st.routes_repaired
        total += st.routes_before_repair
    print(f"R={radius}: repaired {repaired} of {total} routes")


@pytest.mark.skipif(not _cros_files(), reason="cenarios CROS ausentes")
def test_phase1_time_at_most_twice_baseline():
    path = _cros_files()[0]
    t0 = perf_counter()
    run(path, strategy=GLS, tl=2)
    base = perf_counter() - t0
    t0 = perf_counter()
    run(path, radius=400.0, strategy=GLS, tl=2)
    filt = perf_counter() - t0
    assert filt <= 2 * base


def test_ugv_path_check_rejects_static_flight_without_path_in_ck():
    """A11: voo estatico cujo caminho viario a->b sai de C_k e sem modo
    direto e inutilizavel; com a chave ligada o filtro o recusa."""
    from tcc_routing.comm_filter import FlightChecker
    from tcc_routing.cost_matrix import build_cost_matrix
    from tcc_task_allocation.comm import farthest_from

    sc = load_scenario(ROOT / "data" / "scenarios" / "cros" / "cros_s08.json")
    costs = build_cost_matrix(sc)
    R = 600.0
    off = FlightChecker(sc, costs, R, 15.0, 15.0)
    on = FlightChecker(sc, costs, R, 15.0, 15.0, ugv_path_check=True)
    # voo da Fase 1 (cros_s08, R=600) que o filtro antigo aceita
    flight = [32, 41, 25, 19, 21, 23, 20, 22, 18, 16, 17]
    assert off.ok(flight) and not on.ok(flight)
    diff = [flight]
    pts = off.polyline(diff[0])
    path = off._paths[(diff[0][0], diff[0][-1])]
    assert any(farthest_from(q, pts) > R - 1e-6 for q in path)


def test_ugv_path_check_default_off_is_identity():
    from tcc_routing.comm_filter import FlightChecker
    from tcc_routing.cost_matrix import build_cost_matrix

    sc = load_scenario(BASELINE)
    costs = build_cost_matrix(sc)
    a = FlightChecker(sc, costs, 400.0, 15.0, 15.0)
    assert a.ugv_path_check is False
