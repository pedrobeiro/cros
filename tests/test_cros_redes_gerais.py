"""Redes arbitrarias: LB combinatorio (arvore x ciclo), verificacao de rede,
deposito por cenario e MILP/avaliacao em rede com ciclo."""
import importlib.util
import itertools
import json
import random
from pathlib import Path

import pytest

from tcc_routing.geometry import closest_point_on_road_network
from tcc_routing.models import RoadEdge, RoadNetwork, RoadNode, Scenario, Waypoint
from tcc_routing.network_check import check_network
from tcc_task_allocation.bounds import combinatorial_bound
from tcc_task_allocation.comm import check_schedule
from tcc_task_allocation.milp import solve_allocation
from tcc_task_allocation.models import AllocationInput, FlightTask, MissionConfig
from tcc_task_allocation.travel import build_travel_data

spec = importlib.util.spec_from_file_location(
    "cros", Path(__file__).resolve().parents[1] / "scripts" / "run_cros_campaign.py")
cros = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cros)

RING = ([(0, 0), (100, 0), (100, 100), (0, 100), (200, 0)],
        [(0, 1), (1, 2), (2, 3), (3, 0), (1, 4)])          # anel + espora
TREE = ([(0, 0), (100, 0), (100, 100), (0, 100), (200, 0)],
        [(0, 1), (1, 2), (2, 3), (1, 4)])                  # sem o lado 3-0


def make(seed, net, n_flights=3, n_points=7, drones=2):
    rng = random.Random(seed)
    road = RoadNetwork()
    for i, p in enumerate(net[0]):
        road.add_node(RoadNode(i, (p[0] + 50, p[1] + 50)))
    for e, (u, v) in enumerate(net[1]):
        road.add_edge(RoadEdge(e, u, v))
    sc = Scenario(road)
    pts = [(rng.uniform(30, 270), rng.uniform(30, 170)) for _ in range(n_points)]
    for i, p in enumerate(pts):
        sc.add_waypoint(Waypoint(i, p))
    groups = [list(range(k, n_points, n_flights)) for k in range(n_flights)]
    flights = []
    for k, g in enumerate(groups):
        a = closest_point_on_road_network(pts[g[0]], road).point
        b = closest_point_on_road_network(pts[g[-1]], road).point
        line = [a, *(pts[i] for i in g), b]
        ln = sum(((p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2) ** 0.5
                 for p, q in zip(line, line[1:]))
        flights.append(FlightTask(k, tuple(g), a, b, ln))
    return AllocationInput(sc, MissionConfig(drones, 3, 1, (50, 50)),
                           tuple(flights), 1e6, f"net{seed}", "", "")


def tour_length(travel):
    """Menor passeio fechado por todos os eventos (forca bruta, eventos <= 8)."""
    d = travel.ugv_distances
    n = len(travel.events)
    best = float("inf")
    for perm in itertools.permutations(range(1, n)):
        seq = (0, *perm, 0)
        best = min(best, sum(d[a][b] for a, b in zip(seq, seq[1:])))
    return best


@pytest.mark.parametrize("seed", range(6))
def test_lb1_tree_exact_cycle_valid(seed):
    for net, tree in ((TREE, True), (RING, False)):
        data = make(seed, net, n_flights=2, n_points=4)
        tr = build_travel_data(data)
        c1, mode, is_tree = combinatorial_bound(data, tr)
        assert is_tree is tree
        walk = tour_length(tr) / data.mission.ugv_speed
        assert c1 <= walk + 1e-9                       # bound valido
        if tree:
            assert mode == "steiner_tree" and c1 == pytest.approx(walk)
        else:
            assert mode == "cycle_fallback_mst" and c1 > 0


def test_cycle_lb_off_and_ring_steiner_would_be_invalid():
    data = make(0, RING, n_flights=2, n_points=4)
    tr = build_travel_data(data)
    assert combinatorial_bound(data, tr, "off") == (None, "off_cycle", False)
    from tcc_task_allocation.bounds import steiner_length
    # na rede com ciclo, 2*Steiner pode ultrapassar o passeio real: por isso o desvio
    over = [s for s in range(30)
            if 2 * steiner_length(
                (d := make(s, RING, 2, 4)).scenario.road,
                (t := build_travel_data(d)).events)[0] / 1
            > tour_length(t) + 1e-9]
    assert over, "esperava pelo menos um caso em que 2*Steiner > passeio"


def test_milp_cycle_direct_and_hybrid_no_violation():
    data = make(4, RING, n_flights=2, n_points=5, drones=2)
    for mode in ("direct", "hybrid"):
        comm = {"enabled": True, "radius": 120.0, "encoding": "linear",
                "mode": mode, "bound_cut": True, "tight_bigm": True}
        res = solve_allocation(data, comm=comm, log=False, time_limit=10,
                               threads=2, mip_gap=0.01)
        assert res.schedule is not None, res.status
        post = check_schedule(data, res.schedule, 120.0)
        assert post["flights_violating"] == 0


def sc_json(nodes, edges, wps=(), depot=None):
    return {"workspace": {}, "road": {
        "nodes": [{"id": i, "x": x, "y": y} for i, (x, y) in enumerate(nodes)],
        "edges": [{"id": i, "start_node": a, "end_node": b}
                  for i, (a, b) in enumerate(edges)]},
        "waypoints": [{"id": i, "x": x, "y": y} for i, (x, y) in enumerate(wps)]}


def test_network_check_info_and_cycle():
    info, err, _ = check_network(sc_json(*RING, wps=[(50, 30)]), 1)
    assert not err and info["is_tree"] is False and info["cycles"] == 1
    assert info["depot_degree"] == 3
    info, err, _ = check_network(sc_json(*TREE, wps=[(50, 30)]), 1)
    assert not err and info["is_tree"] is True


def test_network_check_crossing_without_node():
    nodes = [(0, 0), (100, 100), (0, 100), (100, 0)]
    _, err, _ = check_network(sc_json(nodes, [(0, 1), (2, 3)]), 0)
    assert any("cruzam" in e for e in err)
    # T sem no: extremo de uma aresta sobre o interior da outra
    nodes = [(0, 0), (100, 0), (50, 0), (50, 80)]
    _, err, _ = check_network(sc_json(nodes, [(0, 1), (2, 3)]), 0)
    assert any("cruzam" in e for e in err)


def test_network_check_waypoint_other_component_and_depot():
    nodes = [(0, 0), (100, 0), (0, 500), (100, 500)]
    _, err, _ = check_network(
        sc_json(nodes, [(0, 1), (2, 3)], wps=[(50, 480)]), 0)
    assert any("componente do deposito" in e for e in err)
    _, err, _ = check_network(sc_json(nodes, [(0, 1)]), 2)
    assert any("deposito" in e for e in err)


def test_depot_auto_and_degree(tmp_path):
    d = sc_json(*RING)
    d["meta"] = {"depot_node": 1}
    f = tmp_path / "cros_c01.json"
    f.write_text(json.dumps(d))
    assert cros.scenario_depot(f, "auto") == 1
    assert cros.scenario_depot(f, 16) == 16
    assert cros.depot_check(f, 0, None) is None
    assert cros.depot_check(f, 0, 3) is not None      # grau 2
    assert cros.depot_check(f, 1, 3) is None
    (tmp_path / "cros_s01.json").write_text(json.dumps(d))
    assert [p.name for p in cros.find_scenarios(tmp_path)] == ["cros_s01.json"]
    assert len(cros.find_scenarios(tmp_path, "cros_*.json")) == 2
    errs, infos = cros.preflight(cros.find_scenarios(tmp_path, "cros_*.json"),
                                 "auto", None)
    assert not errs and infos["cros_c01"]["is_tree"] is False
