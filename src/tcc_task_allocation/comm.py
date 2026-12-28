"""Restricao de comunicacao UAV-UGV: distancia <= R_com durante o voo.

Tres pecas:

* metrica pos-hoc exata (``link_report``), usada tambem como validador;
* analise de alcance da fase 1 (``unreachable_waypoints``);
* plano conservador para o MILP (``build_comm_plan``), ver RESULTADOS.md.

Convencao: o UAV esta "em voo" em [launch_time, landing_time]. Depois de
pousar (esperando recuperacao) nao ha restricao de enlace.
"""

from dataclasses import dataclass
from math import dist, isfinite

from tcc_routing.geometry import closest_point_on_road_network
from tcc_task_allocation.travel import TravelData

# Margem de seguranca na construcao do plano; a checagem usa a tolerancia
# oposta, entao um plano viavel nunca acusa violacao por arredondamento.
BUILD_MARGIN = 1e-6
CHECK_TOL = 1e-6
COMM_MODES = ("hybrid", "direct")


# --------------------------------------------------------------------------
# Geometria de polilinhas
# --------------------------------------------------------------------------
def _cumulative(points):
    total = [0.0]
    for a, b in zip(points, points[1:]):
        total.append(total[-1] + dist(a, b))
    return total


def point_at(points, speed, t):
    """Posicao em ``t`` ao percorrer a polilinha a ``speed`` desde t=0."""
    cum = _cumulative(points)
    s = min(max(t, 0.0) * speed, cum[-1])
    for k in range(len(points) - 1):
        if s <= cum[k + 1]:
            length = cum[k + 1] - cum[k]
            if length <= 0:
                return tuple(points[k + 1])
            f = (s - cum[k]) / length
            return tuple(
                points[k][i] + (points[k + 1][i] - points[k][i]) * f
                for i in range(2)
            )
    return tuple(points[-1])


def _vertex_times(points, speed):
    return [s / speed for s in _cumulative(points)]


def max_link_distance(uav_points, uav_speed, ugv_points, ugv_speed, duration):
    """Maximo exato de |p_UAV(t) - p_UGV(t)| em [0, duration].

    Os dois movimentos sao lineares por partes e a norma da diferenca e
    convexa em cada trecho, logo o maximo ocorre num vertice de tempo.
    O UGV para no ultimo ponto da sua polilinha.
    """
    times = {0.0, duration}
    for t in _vertex_times(uav_points, uav_speed) + _vertex_times(
        ugv_points, ugv_speed
    ):
        if 0.0 <= t <= duration:
            times.add(t)
    return max(
        dist(
            point_at(uav_points, uav_speed, t),
            point_at(ugv_points, ugv_speed, t),
        )
        for t in times
    )


def farthest_from(point, polyline):
    """Maior distancia de ``point`` aos pontos da polilinha (nos vertices)."""
    return max(dist(point, q) for q in polyline)


# --------------------------------------------------------------------------
# Fase 1: alcance dos pontos de servico
# --------------------------------------------------------------------------
def unreachable_waypoints(scenario, radius):
    """Pontos a mais de ``radius`` de qualquer ponto da estrada.

    Condicao necessaria: com ``radius`` menor que essa distancia o UAV nao
    consegue chegar ao ponto mantendo o enlace, qualquer que seja o plano.
    Retorna ``[(waypoint_id, distancia_a_estrada), ...]``.
    """
    return [
        (w.id, d)
        for w in scenario.waypoints.values()
        if (
            d := closest_point_on_road_network(
                w.position, scenario.road
            ).distance
        )
        > radius
    ]


def waypoint_road_distances(scenario):
    return {
        w.id: closest_point_on_road_network(w.position, scenario.road).distance
        for w in scenario.waypoints.values()
    }


# --------------------------------------------------------------------------
# Metrica pos-hoc
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class FlightLink:
    route_id: int
    drone_id: int
    launch_time: float
    landing_time: float
    max_distance: float
    time_above: float
    flight_time: float

    @property
    def fraction_above(self):
        return self.time_above / self.flight_time if self.flight_time else 0.0


def link_breakpoints(replay):
    """Instantes em que a velocidade de algum veiculo muda."""
    data = replay.data
    times = {0.0, replay.duration}
    for visit in replay.schedule.visits:
        times.update((visit.arrival, visit.departure))
    for previous, visit in zip(
        replay.schedule.visits, replay.schedule.visits[1:]
    ):
        path = replay.travel.ugv_paths[(previous.event_id, visit.event_id)]
        for s in _vertex_times(path, data.mission.ugv_speed):
            times.add(previous.departure + s)
    for flight in replay.flights:
        path = replay.paths[flight.route_id]
        for s in _vertex_times(path, data.mission.uav_speed):
            times.add(flight.launch_time + s)
    return times


def link_samples(replay, dt=0.5):
    """Linhas (t, route_id, drone_id, distancia) com o UAV em voo.

    A grade e a uniforme de passo ``dt`` unida aos instantes de quebra
    (lancamento, pouso, vertices), entao o maximo amostrado e o exato.
    """
    grid = set(link_breakpoints(replay))
    n = int(replay.duration / dt) + 1
    grid.update(k * dt for k in range(n + 1))
    rows = []
    for t in sorted(grid):
        if not 0.0 <= t <= replay.duration:
            continue
        ugv, drones = replay.at(t)
        for flight in replay.flights:
            if not flight.launch_time <= t <= flight.landing_time:
                continue
            uav = drones[flight.drone_id]
            if uav.route_id != flight.route_id:
                continue
            rows.append(
                (
                    t,
                    flight.route_id,
                    flight.drone_id,
                    dist(ugv.position, uav.position),
                )
            )
    return rows


def link_report(replay, radius, dt=0.5):
    """Estatisticas por voo contra um raio ``radius``.

    ``time_above`` integra por amostragem (regra do trapezio nos instantes
    amostrados, contando o intervalo se o ponto final excede o raio); o
    maximo e exato.
    """
    rows = link_samples(replay, dt)
    by_flight = {}
    for t, route, drone, d in rows:
        by_flight.setdefault(route, []).append((t, drone, d))

    stats = []
    for flight in replay.flights:
        samples = sorted(by_flight.get(flight.route_id, []))
        above = 0.0
        for (t0, _, d0), (t1, _, d1) in zip(samples, samples[1:]):
            if d0 > radius + CHECK_TOL and d1 > radius + CHECK_TOL:
                above += t1 - t0
            elif d0 > radius + CHECK_TOL or d1 > radius + CHECK_TOL:
                # meio intervalo: aproximacao linear do cruzamento
                lo, hi = sorted((d0, d1))
                if hi > lo:
                    above += (t1 - t0) * (hi - radius) / (hi - lo)
        stats.append(
            FlightLink(
                flight.route_id,
                flight.drone_id,
                flight.launch_time,
                flight.landing_time,
                max((d for _, _, d in samples), default=0.0),
                above,
                flight.landing_time - flight.launch_time,
            )
        )
    return stats


def summarize(stats, radius):
    total = sum(s.flight_time for s in stats)
    above = sum(s.time_above for s in stats)
    worst = max(stats, key=lambda s: s.max_distance) if stats else None
    return {
        "radius": radius,
        "max_distance": worst.max_distance if worst else 0.0,
        "worst_route": worst.route_id if worst else None,
        "fraction_above": above / total if total else 0.0,
        "flights_violating": sum(
            s.max_distance > radius + CHECK_TOL for s in stats
        ),
        "flights": len(stats),
    }


# --------------------------------------------------------------------------
# Plano conservador para o MILP
# --------------------------------------------------------------------------
@dataclass(frozen=True)
class FlightComm:
    """Condicoes por voo.

    ``static_valid``: os dois pontos de pouso/decolagem estao a <= R de todo
    ponto do voo, ou seja, a regiao C_k = interseccao dos discos de raio R
    centrados nos pontos do voo e nao vazia e contem a e b. Nesse caso o
    UGV pode executar outros eventos durante o voo desde que fiquem em C_k.

    ``direct_ok[launch_at_a]``: se o UGV parte do lancamento para a
    recuperacao imediatamente (sem outros eventos), o enlace se mantem
    (checagem temporal exata).
    """

    route_id: int
    static_valid: bool
    allowed: frozenset
    bad_arcs: frozenset
    direct_ok: dict
    # A_k^out (eq. do artigo): todos os arcos (i, j) de eventos reais que
    # saem de C_k (inclui os que tocam eventos fora de C_k e os arcos
    # diretos isentos no plano legacy). Vazio se static_valid for falso.
    out_arcs: frozenset = frozenset()


@dataclass(frozen=True)
class CommPlan:
    radius: float
    flights: dict
    infeasible_routes: tuple


def flight_polyline(data, flight, launch_at_a):
    points = [
        flight.endpoint_a,
        *(data.scenario.waypoints[i].position for i in flight.waypoint_ids),
        flight.endpoint_b,
    ]
    if not launch_at_a:
        points.reverse()
    return points


def build_comm_plan(
    data, travel: TravelData, radius, mode="hybrid"
) -> CommPlan:
    """``mode``: ``hybrid`` (regiao estatica C_k + direto, padrao) ou
    ``direct`` (so deslocamento direto: sem eventos durante o voo)."""
    if mode not in COMM_MODES:
        raise ValueError(f"comm.mode must be one of {COMM_MODES}.")
    if not isfinite(radius) or radius <= 0:
        raise ValueError("comm.radius must be positive and finite.")
    limit = radius - BUILD_MARGIN
    n = len(travel.events)
    flights = {}
    infeasible = []

    for flight in data.flights:
        route = flight.route_id
        a = travel.index(flight.event_a_id)
        b = travel.index(flight.event_b_id)
        d = travel.flight_durations[route]

        direct_ok = {}
        for launch_at_a in (True, False):
            launch, recovery = (a, b) if launch_at_a else (b, a)
            uav = flight_polyline(data, flight, launch_at_a)
            ugv = travel.ugv_paths[
                (travel.events[launch].event_id, travel.events[recovery].event_id)
            ]
            direct_ok[launch_at_a] = (
                max_link_distance(
                    uav,
                    data.mission.uav_speed,
                    ugv,
                    data.mission.ugv_speed,
                    d,
                )
                <= limit
            )

        points = flight_polyline(data, flight, True)
        inside = {
            e: farthest_from(travel.events[e].position, points) <= limit
            for e in range(n)
        }
        static_valid = inside[a] and inside[b] and mode == "hybrid"

        allowed = frozenset(e for e in range(n) if inside[e])
        bad = set()
        out = set()
        if static_valid:
            for i in range(1, n - 1):
                for j in range(1, n - 1):
                    if i == j:
                        continue
                    if i not in allowed or j not in allowed:
                        out.add((i, j))
                        continue
                    path = travel.ugv_paths[
                        (travel.events[i].event_id, travel.events[j].event_id)
                    ]
                    if all(farthest_from(q, points) <= limit for q in path):
                        continue
                    out.add((i, j))
                    exempt = (
                        (i, j) == (a, b) and direct_ok[True]
                    ) or ((i, j) == (b, a) and direct_ok[False])
                    if not exempt:
                        bad.add((i, j))

        if not static_valid and not any(direct_ok.values()):
            infeasible.append(route)

        flights[route] = FlightComm(
            route,
            static_valid,
            allowed,
            frozenset(bad),
            direct_ok,
            frozenset(out),
        )

    return CommPlan(radius, flights, tuple(infeasible))


def add_comm_constraints(model, plan: CommPlan, travel, pairs, x, z, order):
    """Restricoes do plano conservador sobre x_ij, z_k e a ordem dos eventos.

    Ver RESULTADOS.md, secao 2, para a formulacao.
    """
    from gurobipy import GRB

    n = len(travel.events)
    big = n  # ordem em [0, n-1]

    for route, (a, b) in pairs.items():
        fc = plan.flights[route]

        if not fc.static_valid:
            # So o deslocamento direto lancamento -> recuperacao.
            if fc.direct_ok[True]:
                model.addConstr((z[route] == 1) >> (x[a, b] == 1))
            else:
                model.addConstr(z[route] == 0)
            if fc.direct_ok[False]:
                model.addConstr((z[route] == 0) >> (x[b, a] == 1))
            else:
                model.addConstr(z[route] == 1)
            continue

        # Eventos "intermediarios" que precisam de variavel de pertinencia.
        relevant = {
            e for e in range(1, n - 1) if e not in (a, b)
            and e not in fc.allowed
        }
        for i, j in fc.bad_arcs:
            relevant.update(e for e in (i, j) if e not in (a, b))

        if not relevant and not fc.bad_arcs:
            continue

        lo = model.addVar(lb=0, ub=n - 1, name=f"slice_lo[{route}]")
        hi = model.addVar(lb=0, ub=n - 1, name=f"slice_hi[{route}]")
        model.addGenConstrMin(lo, [order[a], order[b]])
        model.addGenConstrMax(hi, [order[a], order[b]])

        inside = {a: 1, b: 1}
        for e in sorted(relevant):
            before = model.addVar(vtype=GRB.BINARY, name=f"before[{route},{e}]")
            after = model.addVar(vtype=GRB.BINARY, name=f"after[{route},{e}]")
            model.addConstr(before + after <= 1)
            model.addConstr(order[e] <= lo - 1 + big * (1 - before))
            model.addConstr(order[e] >= hi + 1 - big * (1 - after))
            model.addConstr(order[e] >= lo - big * before)
            model.addConstr(order[e] <= hi + big * after)
            inside[e] = 1 - before - after
            if e not in fc.allowed:
                model.addConstr(before + after == 1)

        for i, j in fc.bad_arcs:
            if (i, j) in x:
                model.addConstr(x[i, j] + inside[i] + inside[j] <= 2)


def add_comm_constraints_linear(
    model, plan: CommPlan, travel, pairs, x, z, order, force_direct=False
):
    """Formulacao linear da comunicacao, eqs. (16)-(23) do artigo.

    Variaveis novas: ``w[k]`` (1 = deslocamento direto, 0 = regiao estatica)
    e ``eta[i, j, k]`` para (i, j) em A_k^out. sigma_k = ``static_valid``,
    delta_k^+/- = ``direct_ok[True/False]``. ``order`` faz o papel de u_i.
    big-M = n (n = 2F + 2 eventos, inclui as copias do deposito; o texto usa
    2F porque u_i in {1..2F}). ``force_direct`` fixa w_k = 1 (metodo direct).
    Retorna ``(w, eta)``.
    """
    from gurobipy import GRB

    n = len(travel.events)
    big = n
    w = {}
    eta = {}

    for route, (a, b) in pairs.items():
        fc = plan.flights[route]
        sigma = 1 if fc.static_valid else 0
        dp = 1 if fc.direct_ok[True] else 0
        dm = 1 if fc.direct_ok[False] else 0
        zk = z[route]
        wk = model.addVar(vtype=GRB.BINARY, name=f"w[{route}]")
        w[route] = wk
        if force_direct:
            model.addConstr(wk == 1, name=f"force_direct[{route}]")

        # (mode_stat)  1 - w <= sigma
        model.addConstr(1 - wk <= sigma, name=f"mode_stat[{route}]")
        # (mode_dir)   w <= d+ z + d- (1 - z)
        model.addConstr(
            wk <= dp * zk + dm * (1 - zk), name=f"mode_dir[{route}]"
        )
        # (dir_ab), (dir_ba)
        if (a, b) in x:
            model.addConstr(x[a, b] >= wk + zk - 1, name=f"dir_ab[{route}]")
        if (b, a) in x:
            model.addConstr(x[b, a] >= wk - zk, name=f"dir_ba[{route}]")

        if not fc.static_valid:
            continue  # w = 1 forcado por (mode_stat); A_out irrelevante

        for i, j in sorted(fc.out_arcs):
            if (i, j) not in x:
                continue
            e = model.addVar(vtype=GRB.BINARY, name=f"eta[{i},{j},{route}]")
            eta[i, j, route] = e
            xij = x[i, j]
            # (stat_ab1), (stat_ab2): ativas para z = 1
            model.addConstr(
                order[j]
                <= order[a] + big * (3 - e - xij - zk + wk)
            )
            model.addConstr(
                order[i]
                >= order[b] - big * (e + 2 - xij - zk + wk)
            )
            # (stat_ba1), (stat_ba2): ativas para z = 0
            model.addConstr(
                order[j]
                <= order[b] + big * (2 - e - xij + zk + wk)
            )
            model.addConstr(
                order[i]
                >= order[a] - big * (e + 1 - xij + zk + wk)
            )
    return w, eta


def check_schedule(data, schedule, radius, dt=0.5):
    """Atalho: resumo de enlace de um cronograma sem diretorio salvo."""
    from tcc_task_allocation.replay import Replay

    replay = Replay.from_parts(data, schedule)
    return summarize(link_report(replay, radius, dt), radius)
