"""Filtro de comunicacao da Fase 1 (roteamento dos UAVs).

Ver docs/cros_filtro_fase1.md. Tres etapas:

1. descarte de pontos inalcancaveis (a mais de R_com de toda a estrada);
2. pares proibidos: (p, q) nao pode ser transicao consecutiva se nenhum
   ponto da estrada esta a <= R_com de p e de q ao mesmo tempo;
3. validacao de cada voo (regiao estatica ou deslocamento direto, as
   mesmas condicoes de ``tcc_task_allocation.comm``) e reparo por divisao.
"""

from dataclasses import dataclass, field
from math import dist, hypot, inf, sqrt

import numpy as np

from tcc_routing.cost_matrix import CostMatrix, build_cost_matrix
from tcc_routing.models import DroneRoute, Scenario

# Mesma margem de ``tcc_task_allocation.comm.BUILD_MARGIN``.
MARGIN = 1e-6


@dataclass
class FilterStats:
    radius: float
    dropped_points: list = field(default_factory=list)
    forbidden_pairs: int = 0
    routes_before_repair: int = 0
    routes_repaired: int = 0
    routes_after_repair: int = 0
    repair_runtime_s: float = 0.0


# --------------------------------------------------------------------------
# Passos 1 e 2: alcance e compatibilidade de pares
# --------------------------------------------------------------------------
def _edge_segments(scenario: Scenario):
    return [
        (
            scenario.road.nodes[e.start_node].position,
            scenario.road.nodes[e.end_node].position,
        )
        for e in scenario.road.edges.values()
    ]


def reach_intervals(scenario: Scenario, waypoint_ids, radius):
    """Intervalos [lo, hi] do parametro t de cada aresta com dist <= radius.

    Retorna (lo, hi) com forma (n_pontos, n_arestas); intervalo vazio e
    lo=+inf, hi=-inf. O conjunto B(p, R) interseccao S e a uniao desses
    intervalos (cada um e convexo, pois a aresta e um segmento).
    """
    limit = radius - MARGIN
    segments = _edge_segments(scenario)
    lo = np.full((len(waypoint_ids), len(segments)), inf)
    hi = np.full((len(waypoint_ids), len(segments)), -inf)
    for e, (a, b) in enumerate(segments):
        dx, dy = b[0] - a[0], b[1] - a[1]
        qa = dx * dx + dy * dy
        for i, wid in enumerate(waypoint_ids):
            p = scenario.waypoints[wid].position
            fx, fy = a[0] - p[0], a[1] - p[1]
            if qa == 0:
                if hypot(fx, fy) <= limit:
                    lo[i, e], hi[i, e] = 0.0, 1.0
                continue
            qb = 2 * (fx * dx + fy * dy)
            qc = fx * fx + fy * fy - limit * limit
            disc = qb * qb - 4 * qa * qc
            if disc < 0:
                continue
            s = sqrt(disc)
            t0, t1 = (-qb - s) / (2 * qa), (-qb + s) / (2 * qa)
            t0, t1 = max(t0, 0.0), min(t1, 1.0)
            if t0 <= t1:
                lo[i, e], hi[i, e] = t0, t1
    return lo, hi


def unreachable_points(scenario: Scenario, radius):
    """Pontos sem nenhum trecho da estrada a <= radius."""
    ids = sorted(scenario.waypoints)
    lo, hi = reach_intervals(scenario, ids, radius)
    empty = ~np.any(lo <= hi, axis=1)
    return [wid for wid, e in zip(ids, empty) if e]


def compatibility(scenario: Scenario, waypoint_ids, radius):
    """Matriz booleana: B(p,R) interseccao B(q,R) interseccao S nao vazia."""
    lo, hi = reach_intervals(scenario, waypoint_ids, radius)
    n = len(waypoint_ids)
    ok = np.zeros((n, n), dtype=bool)
    for i in range(n):
        m = np.maximum(lo[i][None, :], lo)
        M = np.minimum(hi[i][None, :], hi)
        ok[i] = np.any(m <= M, axis=1)
    return ok


def forbidden_node_pairs(scenario: Scenario, costs: CostMatrix, radius):
    """Pares (i, j) de indices da matriz de custo (1..N) proibidos."""
    ok = compatibility(scenario, costs.waypoint_ids, radius)
    n = len(costs.waypoint_ids)
    return [
        (i + 1, j + 1)
        for i in range(n)
        for j in range(n)
        if i != j and not ok[i, j]
    ]


# --------------------------------------------------------------------------
# Passo 3: validacao do voo inteiro
# --------------------------------------------------------------------------
class FlightChecker:
    """Mesmas condicoes de ``comm.build_comm_plan`` para um voo isolado.

    Um voo e aceito se a regiao estatica existe (a e b a <= R de todo ponto
    do voo) ou se o deslocamento direto UGV a->b (ou b->a) mantem o enlace.
    O caminho do UGV e o menor caminho pela estrada entre as projecoes.
    """

    def __init__(
        self, scenario, costs, radius, uav_speed, ugv_speed,
        ugv_path_check=False,
    ):
        from tcc_task_allocation.travel import (
            MissionEvent,
            _build_graph,
            _dijkstra,
            _path,
        )

        self.scenario = scenario
        self.costs = costs
        self.limit = radius - MARGIN
        self.uav_speed = uav_speed
        self.ugv_speed = ugv_speed
        # Diagnostico A11: exige que o caminho viario do UGV de a a b fique
        # dentro de C_k (modo estatico sem evento intermediario possivel).
        self.ugv_path_check = ugv_path_check
        self._cache = {}
        events = tuple(
            MissionEvent(f"w{w}", costs.road_projections[w].point, "x")
            for w in costs.waypoint_ids
        )
        graph, positions = _build_graph(scenario.road, events)
        self._paths = {}
        for w in costs.waypoint_ids:
            src = ("event", f"w{w}")
            d, prev = _dijkstra(graph, src)
            for v in costs.waypoint_ids:
                self._paths[(w, v)] = _path(
                    src, ("event", f"w{v}"), prev, positions
                )

    def polyline(self, ids):
        a = self.costs.road_projections[ids[0]].point
        b = self.costs.road_projections[ids[-1]].point
        return [a, *(self.scenario.waypoints[i].position for i in ids), b]

    def ok(self, ids):
        from tcc_task_allocation.comm import farthest_from, max_link_distance

        key = tuple(ids)
        if key in self._cache:
            return self._cache[key]
        pts = self.polyline(ids)
        a, b = pts[0], pts[-1]
        result = (
            farthest_from(a, pts) <= self.limit
            and farthest_from(b, pts) <= self.limit
        )
        if result and self.ugv_path_check:
            path = self._paths[(ids[0], ids[-1])]
            result = all(farthest_from(q, pts) <= self.limit for q in path)
        if not result:
            length = sum(dist(p, q) for p, q in zip(pts, pts[1:]))
            duration = length / self.uav_speed
            first, last = ids[0], ids[-1]
            for uav, ugv in (
                (pts, self._paths[(first, last)]),
                (pts[::-1], self._paths[(last, first)]),
            ):
                if (
                    max_link_distance(
                        uav, self.uav_speed, ugv, self.ugv_speed, duration
                    )
                    <= self.limit
                ):
                    result = True
                    break
        self._cache[key] = result
        return result

    def route_length(self, ids):
        m, nodes = self.costs.matrix, [
            self.costs.node_index_from_waypoint_id(i) for i in ids
        ]
        total = m[0, nodes[0]] + m[nodes[-1], 0]
        return total + sum(m[u, v] for u, v in zip(nodes, nodes[1:]))

    def make_route(self, ids):
        return DroneRoute(
            waypoint_ids=list(ids),
            start_point=self.costs.road_projections[ids[0]].point,
            end_point=self.costs.road_projections[ids[-1]].point,
            total_distance=float(self.route_length(ids)),
        )


def repair_routes(routes, checker: FlightChecker):
    """Divide cada voo invalido no maior prefixo valido, repetidamente.

    Um voo de um unico ponto e sempre valido quando o ponto e alcancavel.
    Retorna (rotas, numero_de_voos_reparados).
    """
    out, repaired = [], 0
    for route in routes:
        ids = list(route.waypoint_ids)
        if checker.ok(ids):
            out.append(route)
            continue
        repaired += 1
        while ids:
            cut = len(ids)
            while cut > 1 and not checker.ok(ids[:cut]):
                cut -= 1
            out.append(checker.make_route(ids[:cut]))
            ids = ids[cut:]
    return out, repaired


# --------------------------------------------------------------------------
# Orquestracao
# --------------------------------------------------------------------------
def filter_scenario(scenario: Scenario, radius):
    """Remove os pontos inalcancaveis (convencao ``dropped_points``)."""
    dropped = unreachable_points(scenario, radius)
    if not dropped:
        return scenario, dropped
    kept = {i: w for i, w in scenario.waypoints.items() if i not in dropped}
    return (
        Scenario(
            road=scenario.road,
            waypoints=kept,
            x_min=scenario.x_min,
            x_max=scenario.x_max,
            y_min=scenario.y_min,
            y_max=scenario.y_max,
        ),
        dropped,
    )


def solve_with_comm_filter(
    solver, scenario, radius, uav_speed, ugv_speed, costs=None,
    ugv_path_check=False,
):
    """Fase 1 com filtro. Retorna (RoutingResult, cenario_efetivo, stats)."""
    from dataclasses import replace
    from time import perf_counter

    scenario, dropped = filter_scenario(scenario, radius)
    stats = FilterStats(radius=radius, dropped_points=dropped)
    costs = build_cost_matrix(scenario)
    pairs = forbidden_node_pairs(scenario, costs, radius)
    stats.forbidden_pairs = len(pairs)

    result = solver.solve(scenario, costs, forbidden_pairs=pairs)
    stats.routes_before_repair = len(result.routes)

    t0 = perf_counter()
    checker = FlightChecker(
        scenario, costs, radius, uav_speed, ugv_speed, ugv_path_check
    )
    routes, stats.routes_repaired = repair_routes(result.routes, checker)
    stats.repair_runtime_s = perf_counter() - t0
    stats.routes_after_repair = len(routes)
    if stats.routes_repaired:
        result = replace(
            result,
            routes=routes,
            total_distance=sum(r.total_distance for r in routes),
        )
    return result, scenario, stats
