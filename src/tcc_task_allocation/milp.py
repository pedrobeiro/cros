"""Fixed-flight scheduling with a Gurobi MILP."""

from dataclasses import dataclass
from math import isfinite

import gurobipy as gp
from gurobipy import GRB

from tcc_task_allocation.models import AllocationInput
from tcc_task_allocation.schedule import (
    MissionSchedule,
    ScheduledVisit,
    ScheduleReport,
    build_sequential_schedule,
)
from tcc_task_allocation.schedule_validation import validate_schedule
from tcc_task_allocation.travel import (
    TravelData,
    build_travel_data,
)


@dataclass(frozen=True)
class MilpResult:
    status: str
    status_code: int
    runtime: float
    solution_count: int
    objective: float | None
    lower_bound: float | None
    mip_gap: float | None
    baseline_makespan: float
    schedule: MissionSchedule | None
    report: ScheduleReport | None
    comm: dict | None = None


def _status_name(code: int) -> str:
    names = (
        "OPTIMAL",
        "TIME_LIMIT",
        "INFEASIBLE",
        "INF_OR_UNBD",
        "UNBOUNDED",
        "INTERRUPTED",
        "NODE_LIMIT",
        "SOLUTION_LIMIT",
        "NUMERIC",
        "SUBOPTIMAL",
        "WORK_LIMIT",
        "MEM_LIMIT",
        "USER_OBJ_LIMIT",
        "CUTOFF",
        "ITERATION_LIMIT",
    )
    for name in names:
        if getattr(GRB, name, None) == code:
            return name
    return f"STATUS_{code}"


def _finite(value: float) -> float | None:
    if isfinite(value) and abs(value) < GRB.INFINITY:
        return float(value)
    return None


def _solution_stats(model):
    # Never query ObjVal or MIPGap without an incumbent.
    if model.SolCount == 0:
        return None, None
    return (
        _finite(model.ObjVal),
        _finite(model.MIPGap),
    )


def _extract_sequence(x, n: int) -> list[int]:
    successors = {}
    for (i, j), variable in x.items():
        if variable.X > 0.5:
            if i in successors:
                raise RuntimeError("Multiple selected successors.")
            successors[i] = j

    sequence = [0]
    while sequence[-1] != n - 1:
        successor = successors.get(sequence[-1])
        if successor is None or successor in sequence:
            raise RuntimeError(
                "Incomplete tour or subtour in solver output."
            )
        sequence.append(successor)

    if len(sequence) != n:
        raise RuntimeError(
            "Solver tour does not include every event."
        )
    return sequence


def _reconstruct(
    data,
    travel: TravelData,
    sequence,
) -> MissionSchedule:
    """Earliest feasible times for the selected sequence.

    Removes unnecessary waits and numerical drift in continuous solver
    variables. Never changes the sequence or flight directions.
    """
    visits = [ScheduledVisit("depot_start", 0.0, 0.0)]
    available = set(range(data.mission.num_drones))
    active = {}

    for previous_index, index in zip(sequence, sequence[1:]):
        event = travel.events[index]
        arrival = (
            visits[-1].departure
            + travel.ugv_times[previous_index][index]
        )
        departure = arrival
        drone = None

        if event.route_id is not None:
            route = event.route_id
            if route not in active:
                if not available:
                    raise RuntimeError(
                        "Solver sequence launches without "
                        "an available drone."
                    )
                drone = min(available)
                available.remove(drone)
                active[route] = (drone, departure)
            else:
                drone, launch = active.pop(route)
                departure = max(
                    arrival,
                    launch + travel.flight_durations[route],
                )
                available.add(drone)

        visits.append(
            ScheduledVisit(
                event.event_id,
                arrival,
                departure,
                drone,
            )
        )

    return MissionSchedule(tuple(visits))


def _direct_sequence(plan, travel, pairs, start, end):
    """Sequencia (start, voos diretos em serie, end) ou None."""
    if not all(any(fc.direct_ok.values()) for fc in plan.flights.values()):
        return None
    sequence = [start]
    direction = {}
    for route, (a, b) in pairs.items():
        up = plan.flights[route].direct_ok[True]
        direction[route] = int(up)
        sequence.extend((a, b) if up else (b, a))
    sequence.append(end)
    return sequence, direction


def _sequence_times(travel, sequence, drones):
    """Relogio da sequencia: lista de (chegada, partida) por posicao."""
    clock = 0.0
    launched = {}
    out = []
    for position, e in enumerate(sequence):
        event = travel.events[e]
        arrive = (
            clock + travel.ugv_times[sequence[position - 1]][e]
            if position else 0.0
        )
        leave = arrive
        if event.route_id is not None:
            if event.route_id not in launched:
                launched[event.route_id] = leave
            else:
                leave = max(
                    arrive,
                    launched[event.route_id]
                    + travel.flight_durations[event.route_id],
                )
        clock = leave
        out.append((arrive, leave))
    return out


def _direct_sequence_makespan(plan, travel, data):
    """Makespan da sequencia direta viavel (cota superior valida) ou None."""
    pairs = {
        f.route_id: (
            travel.index(f.event_a_id), travel.index(f.event_b_id)
        )
        for f in data.flights
    }
    seq = _direct_sequence(plan, travel, pairs, 0, len(travel.events) - 1)
    if seq is None:
        return None
    times = _sequence_times(travel, seq[0], data.mission.num_drones)
    return times[-1][1]


def _add_direct_flight_cut(model, travel, pairs, w, t_end):
    """Corte T >= sum_k w_k (g_k + tau_min) + c0 (ver docs/cros_bound.md).

    Em modo direto (w_k=1) a_k e b_k sao consecutivos na rota, t_b >= t_a+f_k
    e t_b - t_a = tau + espera >= tau; blocos de voos diretos sao disjuntos
    na rota, entao os intervalos [t_a, t_b] nao se sobrepoem e entre blocos
    ha pelo menos um arco do UGV.
    """
    n = len(travel.events)
    start, end = 0, n - 1
    real = range(1, n - 1)
    tau = travel.ugv_times
    tau_s = min(tau[start][j] for j in real)
    tau_e = min(tau[i][end] for i in real)
    tau_mid = min(
        (tau[i][j] for i in real for j in real if i != j), default=0.0
    )
    expr = 0
    for route, (a, b) in pairs.items():
        g = max(
            travel.flight_durations[route], min(tau[a][b], tau[b][a])
        )
        expr += (g + tau_mid) * w[route]
    # m blocos => m-1 arcos internos; c0 = tau_s + tau_e - tau_mid
    model.addConstr(
        t_end >= expr + tau_s + tau_e - tau_mid, name="bound_cut_direct"
    )


def solve_allocation(
    data: AllocationInput,
    *,
    time_limit: float = 300.0,
    mip_gap: float = 0.01,
    log: bool = True,
    seed: int = 0,
    threads: int = 0,
    feasibility_tol: float = 1e-8,
    int_feas_tol: float = 1e-8,
    comm: dict | None = None,
    warm_start=None,
) -> MilpResult:
    for name, value in (
        ("time_limit", time_limit),
        ("mip_gap", mip_gap),
    ):
        if (
            type(value) not in (int, float)
            or not isfinite(value)
        ):
            raise ValueError(f"{name} must be finite.")

    if time_limit <= 0 or mip_gap < 0:
        raise ValueError(
            "time_limit must be positive "
            "and mip_gap nonnegative."
        )

    for name, value in (
        ("seed", seed),
        ("threads", threads),
    ):
        if type(value) is not int or value < 0:
            raise ValueError(
                f"{name} must be a nonnegative integer."
            )

    for name, value in (
        ("feasibility_tol", feasibility_tol),
        ("int_feas_tol", int_feas_tol),
    ):
        if (
            type(value) not in (int, float)
            or not 1e-9 <= value <= 1e-6
        ):
            raise ValueError(
                f"{name} must be between 1e-9 and 1e-6."
            )

    travel = build_travel_data(data)
    baseline = build_sequential_schedule(data)
    baseline_report = validate_schedule(data, baseline)

    n = len(travel.events)

    plan = None
    if comm and comm.get("enabled"):
        from tcc_task_allocation.comm import build_comm_plan

        plan = build_comm_plan(
            data, travel, comm["radius"], comm.get("mode", "hybrid")
        )

    if plan is None:
        # A known feasible mission supplies a valid upper bound.
        horizon = baseline_report.makespan + 1e-6
    else:
        # A referencia sequencial pode violar o enlace, entao nao e mais
        # cota superior. Cota valida: todo trecho do UGV no pior caso mais
        # todas as esperas possiveis.
        horizon = (
            n * max(max(row) for row in travel.ugv_times)
            + sum(travel.flight_durations.values())
            + 1.0
        )

        if comm.get("tight_bigm"):
            tight = _direct_sequence_makespan(plan, travel, data)
            if tight is not None:
                # M_t = makespan de uma solucao viavel conhecida (sequencia
                # de voos diretos com enlace verificado): todo otimo tem
                # makespan <= tight, logo departure/wait <= tight.
                horizon = min(horizon, tight + 1e-6)

        if warm_start is not None and comm.get("tight_bigm"):
            # makespan de uma solucao viavel conhecida (o warm start deve
            # ser viavel no modelo): todo otimo tem makespan <= ele.
            horizon = min(horizon, warm_start[-1]["departure"] + 1e-6)

        if plan.infeasible_routes:
            return MilpResult(
                status="INFEASIBLE_COMM",
                status_code=-1,
                runtime=0.0,
                solution_count=0,
                objective=None,
                lower_bound=None,
                mip_gap=None,
                baseline_makespan=baseline_report.makespan,
                schedule=None,
                report=None,
                comm={
                    "radius": plan.radius,
                    "infeasible_routes": list(plan.infeasible_routes),
                },
            )

    # Codificacao linear: big-M no lugar das restricoes de indicador.
    # M_t = horizon (cota valida do makespan; sem plano de comunicacao e o
    # makespan sequencial, com plano a cota conservadora abaixo).
    big_m = bool(plan is not None and comm.get("encoding") == "linear")

    start, end = 0, n - 1
    drones = data.mission.num_drones

    pairs = {
        flight.route_id: (
            travel.index(flight.event_a_id),
            travel.index(flight.event_b_id),
        )
        for flight in data.flights
    }

    # No arc enters the start or leaves the end.
    arcs = [
        (i, j)
        for i in range(n - 1)
        for j in range(1, n)
        if i != j and (i, j) != (start, end)
    ]

    with gp.Env(empty=True) as env:
        env.setParam("OutputFlag", int(log))
        env.start()

        with gp.Model("ugv_uav_scheduling", env=env) as model:
            model.Params.TimeLimit = time_limit
            model.Params.MIPGap = mip_gap
            model.Params.Seed = seed
            model.Params.Threads = threads
            model.Params.FeasibilityTol = feasibility_tol
            model.Params.IntFeasTol = int_feas_tol

            x = model.addVars(
                arcs,
                vtype=GRB.BINARY,
                name="arc",
            )
            z = model.addVars(
                list(pairs),
                vtype=GRB.BINARY,
                name="direction",
            )
            departure = model.addVars(
                n,
                lb=0,
                ub=horizon,
                name="departure",
            )
            wait = model.addVars(
                n,
                lb=0,
                ub=horizon,
                name="wait",
            )
            onboard = model.addVars(
                n,
                lb=0,
                ub=drones,
                vtype=GRB.INTEGER,
                name="onboard",
            )
            order = model.addVars(
                n,
                lb=0,
                ub=n - 1,
                name="order",
            )

            tight_m = bool(big_m and comm.get("tight_bigm"))
            if tight_m:
                # Limites por evento (validos): o UGV chega a i em >= d(0,i)
                # e ainda precisa de >= d(i,fim) ate o fim, com d a
                # distancia de caminho minimo (fecho de Floyd de ugv_times).
                d = [list(r) for r in travel.ugv_times]
                for m in range(n):
                    for i in range(n):
                        for j in range(n):
                            if d[i][m] + d[m][j] < d[i][j]:
                                d[i][j] = d[i][m] + d[m][j]
                lo = [d[start][i] for i in range(n)]
                hi = [max(horizon - d[i][end], lo[i]) for i in range(n)]
                for i in range(n):
                    departure[i].LB = lo[i]
                    departure[i].UB = hi[i]
                    wait[i].UB = max(hi[i] - lo[i], 0.0)

            model.addConstr(departure[start] == 0)
            model.addConstr(wait[start] == 0)
            model.addConstr(wait[end] == 0)
            model.addConstr(order[start] == 0)
            model.addConstr(order[end] == n - 1)
            model.addConstr(onboard[start] == drones)
            model.addConstr(onboard[end] == drones)

            for i in range(n - 1):
                model.addConstr(x.sum(i, "*") == 1)

            for j in range(1, n):
                model.addConstr(x.sum("*", j) == 1)

            change = {end: 0}

            for route, (a, b) in pairs.items():
                # z=1: A launches, B recovers.
                change[a] = 1 - 2 * z[route]
                change[b] = 2 * z[route] - 1
                duration = travel.flight_durations[route]

                if big_m:
                    m_ab = m_ba = horizon
                    if tight_m:
                        m_ab = max(0.0, duration + hi[a] - lo[b])
                        m_ba = max(0.0, duration + hi[b] - lo[a])
                    model.addConstr(
                        departure[b]
                        >= departure[a] + duration
                        - m_ab * (1 - z[route])
                    )
                    model.addConstr(
                        departure[a]
                        >= departure[b] + duration
                        - m_ba * z[route]
                    )
                else:
                    model.addConstr(
                        (z[route] == 1)
                        >> (
                            departure[b]
                            >= departure[a] + duration
                        )
                    )
                    model.addConstr(
                        (z[route] == 0)
                        >> (
                            departure[a]
                            >= departure[b] + duration
                        )
                    )
                if big_m:
                    model.addConstr(
                        order[b] >= order[a] + 1 - n * (1 - z[route])
                    )
                    model.addConstr(
                        order[a] >= order[b] + 1 - n * z[route]
                    )
                else:
                    model.addConstr(
                        (z[route] == 1)
                        >> (order[b] >= order[a] + 1)
                    )
                    model.addConstr(
                        (z[route] == 0)
                        >> (order[a] >= order[b] + 1)
                    )

            for i, j in arcs:
                if big_m:
                    off = 1 - x[i, j]
                    gap = (
                        departure[j]
                        - departure[i]
                        - travel.ugv_times[i][j]
                        - wait[j]
                    )
                    m_lo = m_up = horizon
                    if tight_m:
                        tij = travel.ugv_times[i][j]
                        m_up = max(0.0, hi[j] - lo[i] - tij)
                        m_lo = max(
                            0.0, hi[i] + tij + (hi[j] - lo[j]) - lo[j]
                        )
                    model.addConstr(gap >= -m_lo * off)
                    model.addConstr(gap <= m_up * off)
                    jump = onboard[j] - onboard[i] - change[j]
                    model.addConstr(jump >= -(drones + 2) * off)
                    model.addConstr(jump <= (drones + 2) * off)
                    model.addConstr(order[j] >= order[i] + 1 - n * off)
                    continue
                model.addConstr(
                    (x[i, j] == 1)
                    >> (
                        departure[j]
                        == departure[i]
                        + travel.ugv_times[i][j]
                        + wait[j]
                    )
                )
                model.addConstr(
                    (x[i, j] == 1)
                    >> (
                        onboard[j]
                        == onboard[i] + change[j]
                    )
                )
                model.addConstr(
                    (x[i, j] == 1)
                    >> (order[j] >= order[i] + 1)
                )

            w_vars = {}
            if plan is not None:
                if comm.get("encoding", "legacy") == "linear":
                    from tcc_task_allocation.comm import (
                        add_comm_constraints_linear,
                    )

                    w_vars, _eta = add_comm_constraints_linear(
                        model, plan, travel, pairs, x, z, order,
                        force_direct=comm.get("mode") == "direct",
                    )
                    if comm.get("bound_cut"):
                        _add_direct_flight_cut(
                            model, travel, pairs, w_vars, departure[end]
                        )
                else:
                    from tcc_task_allocation.comm import (
                        add_comm_constraints,
                    )

                    add_comm_constraints(
                        model, plan, travel, pairs, x, z, order
                    )

            # Valid global lower bounds strengthen the relaxation.
            lower_bounds = [
                travel.ugv_times[start][i]
                + travel.ugv_times[i][end]
                for i in range(1, end)
            ]

            for route, (a, b) in pairs.items():
                duration = travel.flight_durations[route]
                lower_bounds.append(
                    min(
                        travel.ugv_times[start][a]
                        + duration
                        + travel.ugv_times[b][end],
                        travel.ugv_times[start][b]
                        + duration
                        + travel.ugv_times[a][end],
                    )
                )

            lower_bounds.append(
                sum(travel.flight_durations.values()) / drones
            )
            model.addConstr(
                departure[end] >= max(lower_bounds)
            )
            model.setObjective(
                departure[end],
                GRB.MINIMIZE,
            )

            # Complete feasible MIP start from the stage-3 reference.
            # Com a restricao de enlace a referencia pode ser inviavel.
            selected = set(
                zip(
                    range(n - 1),
                    range(1, n),
                )
            )

            if plan is None:
                for arc in arcs:
                    x[arc].Start = int(arc in selected)

                for route in pairs:
                    z[route].Start = 1

                count = drones
                for i, visit in enumerate(baseline.visits):
                    event = travel.events[i]
                    if event.kind == "endpoint_a":
                        count -= 1
                    elif event.kind == "endpoint_b":
                        count += 1

                    departure[i].Start = visit.departure
                    wait[i].Start = visit.departure - visit.arrival
                    order[i].Start = i
                    onboard[i].Start = count
            elif warm_start is not None:
                # MIP start completo: plano viavel conhecido (visitas em
                # ordem: event_id, arrival, departure), por ex. o do
                # Filtered-Direct. Viavel tambem no modo hibrido (w=1).
                ids = [v["event_id"] for v in warm_start]
                sequence = [travel.index(e) for e in ids]
                assert sequence[0] == start and sequence[-1] == end
                consecutive = set(zip(sequence, sequence[1:]))
                for arc in arcs:
                    x[arc].Start = int(arc in consecutive)
                position_of = {e: k for k, e in enumerate(sequence)}
                for route, (a, b) in pairs.items():
                    z[route].Start = int(position_of[a] < position_of[b])
                    if route in w_vars:
                        w_vars[route].Start = 1
                count = drones
                seen = set()
                for position, e in enumerate(sequence):
                    v = warm_start[position]
                    event = travel.events[e]
                    if event.route_id is not None:
                        if event.route_id in seen:
                            count += 1
                        else:
                            seen.add(event.route_id)
                            count -= 1
                    departure[e].Start = v["departure"]
                    wait[e].Start = v["departure"] - v["arrival"]
                    order[e].Start = position
                    onboard[e].Start = count
            elif all(
                any(fc.direct_ok.values())
                for fc in plan.flights.values()
            ):
                # Partida viavel para o enlace: cada voo em sequencia,
                # lancamento seguido da recuperacao (deslocamento direto
                # verificado), no sentido que mantem o enlace.
                sequence = [start]
                direction = {}
                for route, (a, b) in pairs.items():
                    up = plan.flights[route].direct_ok[True]
                    direction[route] = int(up)
                    sequence.extend((a, b) if up else (b, a))
                sequence.append(end)

                consecutive = set(zip(sequence, sequence[1:]))
                for arc in arcs:
                    x[arc].Start = int(arc in consecutive)
                for route in pairs:
                    z[route].Start = direction[route]

                clock = 0.0
                count = drones
                launched = {}
                for position, e in enumerate(sequence):
                    event = travel.events[e]
                    if position:
                        arrive = clock + travel.ugv_times[
                            sequence[position - 1]
                        ][e]
                    else:
                        arrive = 0.0
                    leave = arrive
                    if event.route_id is not None:
                        if event.route_id not in launched:
                            launched[event.route_id] = leave
                            count -= 1
                        else:
                            leave = max(
                                arrive,
                                launched[event.route_id]
                                + travel.flight_durations[
                                    event.route_id
                                ],
                            )
                            count += 1
                    clock = leave
                    departure[e].Start = leave
                    wait[e].Start = leave - arrive
                    order[e].Start = position
                    onboard[e].Start = count

            model.optimize()

            objective, gap = _solution_stats(model)
            bound = _finite(model.ObjBound)

            schedule = None
            report = None
            comm_info = None

            if model.SolCount > 0:
                sequence = _extract_sequence(x, n)
                positions = {
                    event: index
                    for index, event in enumerate(sequence)
                }

                for route, (a, b) in pairs.items():
                    if (
                        (positions[a] < positions[b])
                        != (z[route].X > 0.5)
                    ):
                        raise RuntimeError(
                            "Direction and selected tour disagree."
                        )

                schedule = _reconstruct(
                    data,
                    travel,
                    sequence,
                )
                report = validate_schedule(data, schedule)

                tolerance = 1e-4 + 1e-8 * horizon

                if (
                    objective is None
                    or report.makespan > objective + tolerance
                ):
                    raise RuntimeError(
                        "Reconstructed makespan exceeds "
                        "the solver objective."
                    )

                if plan is not None:
                    from tcc_task_allocation.comm import (
                        CHECK_TOL,
                        check_schedule,
                    )

                    comm_info = check_schedule(
                        data, schedule, plan.radius
                    )
                    if (
                        comm_info["max_distance"]
                        > plan.radius + CHECK_TOL
                    ):
                        raise RuntimeError(
                            "Schedule violates the communication "
                            f"radius: {comm_info}"
                        )

            return MilpResult(
                status=_status_name(model.Status),
                status_code=model.Status,
                runtime=model.Runtime,
                solution_count=model.SolCount,
                objective=objective,
                lower_bound=bound,
                mip_gap=gap,
                baseline_makespan=baseline_report.makespan,
                schedule=schedule,
                report=report,
                comm=comm_info,
            )