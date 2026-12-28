"""Runner em lote da campanha CROS (unconstrained / direct / proposed).

Cada execucao roda em subprocesso (``--worker``) com timeout duro; a linha de
``results.csv`` e anexada na hora (fsync). Retomada: pula run_id com status
final e descarta linha truncada no fim do CSV. Ver docs/cros_runner.md.
"""
import argparse
import csv
import glob
import inspect
import json
import os
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
INSTR = ROOT / "controle"

FIELDS = [
    "run_id", "scenario", "seed", "method", "Rcom", "L", "D", "vG", "vA",
    "status", "feasible", "makespan", "lower_bound", "gap", "runtime_s",
    "n_flights", "n_points", "served_points", "dropped_points", "max_dist",
    "frac_above_R", "violating_flights", "phase1_s", "git_commit",
    "timestamp",
    # rede (redes arbitrarias; ver docs/cros_redes_gerais.md)
    "depot_node", "net_nodes", "net_edges", "net_is_tree",
]
METHODS = ("unconstrained", "direct", "proposed")
# filtered_direct (baseline FD1): Fase 2 so em modo direto sobre os voos do
# Proposed (nao entra no METHODS padrao; --methods filtered_direct)
BLOCK = {"unconstrained": 1, "direct": 2, "proposed": 3,
         "filtered_direct": 4, "proposed_ws": 5}
FINAL = {"OPTIMAL", "TIME_LIMIT", "INFEASIBLE_COMM", "INFEASIBLE",
         "ROUTING_FAILED"}  # ERROR e repetido na retomada
FROZEN = dict(time_limit=100.0, mip_gap=0.01, seed=0, routing_seconds=5,
              strategy="path_cheapest_arc_guided_local_search", D=4,
              vG=15.0, vA=15.0, L=1400.0, depot_node=16)
RADII = (400, 500, 600, 800)
POSTHOC_RADII = RADII


# --------------------------------------------------------------------------
# Plano de execucoes e CSV (sem Gurobi)
# --------------------------------------------------------------------------
def run_id(method, scenario, rcom):
    return f"{method}_{scenario}_R{'none' if rcom is None else _r(rcom)}"


def _r(x):
    return str(int(x)) if float(x) == int(x) else str(x)


def plan_runs(scenarios, methods, radii):
    """Lista ordenada (bloco, cenario, R) de execucoes."""
    runs = []
    for m in sorted(methods, key=BLOCK.get):
        for s in scenarios:
            for r in ([None] if m == "unconstrained" else radii):
                runs.append((m, s, r))
    return runs


def read_results(path):
    """Le o CSV; descarta (e remove do disco) uma linha final truncada."""
    path = Path(path)
    if not path.exists():
        return []
    raw = path.read_bytes()
    cut = raw.rfind(b"\n") + 1  # tudo apos o ultimo \n e incompleto
    lines = raw[:cut].decode("utf-8", errors="replace").splitlines()
    # ultima linha terminada em \n mas com campos faltando tambem e descartada
    while len(lines) > 1 and len(next(csv.reader([lines[-1]]))) != len(
            next(csv.reader([lines[0]]))):
        lines.pop()
    good = ("\n".join(lines) + "\n").encode("utf-8") if lines else b""
    if good != raw:
        with path.open("wb") as f:
            f.write(good)
    return list(csv.DictReader(lines))


def append_row(path, row):
    path = Path(path)
    new = not path.exists() or path.stat().st_size == 0
    import io
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=FIELDS, lineterminator="\n")
    if new:
        w.writeheader()
    w.writerow({k: row.get(k, "") for k in FIELDS})
    with path.open("a", encoding="utf-8", newline="") as f:
        f.write(buf.getvalue())
        f.flush()
        os.fsync(f.fileno())


def commit_row(path, row):
    """Anexa a linha; se o run_id ja existe (ERROR retentado), substitui a
    linha antiga por reescrita atomica (tmp + fsync + os.replace)."""
    path = Path(path)
    old = read_results(path)
    if not any(r["run_id"] == row["run_id"] for r in old):
        return append_row(path, row)
    import io
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=FIELDS, lineterminator="\n")
    w.writeheader()
    for r in old:
        if r["run_id"] != row["run_id"]:
            w.writerow({k: r.get(k, "") for k in FIELDS})
    w.writerow({k: row.get(k, "") for k in FIELDS})
    tmp = path.with_suffix(".csv.tmp")
    with tmp.open("w", encoding="utf-8", newline="") as f:
        f.write(buf.getvalue())
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def done_ids(path):
    return {r["run_id"] for r in read_results(path)
            if r.get("status") in FINAL}


# --------------------------------------------------------------------------
# Cenarios
# --------------------------------------------------------------------------
def find_scenarios(spec, pattern="cros_s*.json"):
    p = Path(spec)
    if p.is_dir():
        files = sorted(p.glob(pattern))
    else:
        files = sorted(Path(f) for f in glob.glob(spec))
    return [f for f in files if f.suffix == ".json"]


def scenario_depot(path, default):
    """No do deposito de um cenario: ``meta.depot_node`` do JSON se existir
    e ``default`` for ``auto`` (ou None); senao ``default`` (int)."""
    if default not in (None, "auto"):
        return int(default)
    try:
        d = json.loads(Path(path).read_text())
        return int(d["meta"]["depot_node"])
    except Exception:  # noqa: BLE001
        return FROZEN["depot_node"]


def depot_check(path, node, degree=3):
    """Erro (str) ou None. ``degree=None`` nao exige grau (redes gerais)."""
    try:
        d = json.loads(Path(path).read_text())
        d["road"]["nodes"], d["road"]["edges"]
    except Exception as e:  # noqa: BLE001
        return f"cenario ilegivel ({type(e).__name__}: {e})"
    ids = {n["id"] for n in d["road"]["nodes"]}
    if node not in ids:
        return f"no {node} inexistente"
    deg = sum((e["start_node"] == node) + (e["end_node"] == node)
              for e in d["road"]["edges"])
    if deg == 0:
        return f"no {node} isolado (grau 0)"
    return (None if degree is None or deg == degree
            else f"no {node} tem grau {deg} (esperado {degree})")


def preflight(files, depot_arg, degree):
    """Confere cada cenario (rede arbitraria) antes de gastar CPU.
    Retorna (erros, infos); ``infos[stem]`` = dict da rede + deposito."""
    sys.path.insert(0, str(ROOT / "src"))
    from tcc_routing.network_check import check_network
    errors, infos = [], {}
    for f in files:
        node = scenario_depot(f, depot_arg)
        bad = depot_check(f, node, degree)
        if bad:
            errors.append((f.name, bad))
            continue
        info, errs, warns = check_network(json.loads(f.read_text()), node)
        errors += [(f.name, e) for e in errs]
        for w in warns:
            print(f"  aviso {f.name}: {w}", flush=True)
        infos[f.stem] = info
    return errors, infos


def git_commit():
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    except Exception:
        return ""


# --------------------------------------------------------------------------
# Worker: uma execucao (importa Gurobi/OR-Tools aqui apenas)
# --------------------------------------------------------------------------
def comm_filter_arg(rcom, vA, vG, ugv_path_check=False):
    """Argumento ``comm_filter`` da A2 (dict, nao float)."""
    arg = {"radius": float(rcom), "uav_speed": float(vA),
           "ugv_speed": float(vG)}
    if ugv_path_check:  # diagnostico A11; padrao desligado
        arg["ugv_path_check"] = True
    return arg


def worker(spec):
    sys.path.insert(0, str(ROOT / "src"))
    from tcc_routing.experiments import run_single_experiment
    from tcc_task_allocation.comm import check_schedule
    from tcc_task_allocation.milp import solve_allocation
    from tcc_task_allocation.models import MissionConfig
    from tcc_task_allocation.pipeline import save_allocation, save_routing
    from tcc_task_allocation.pipeline_config import load_pipeline_config
    from tcc_task_allocation.preparation import prepare_allocation_input

    method, rcom = spec["method"], spec["Rcom"]
    out = Path(spec["folder"])
    row = {k: "" for k in FIELDS}
    row.update(run_id=spec["run_id"], scenario=spec["scenario"],
               seed=spec["seed"], method=method,
               Rcom="" if rcom is None else _r(rcom), L=spec["L"],
               D=spec["D"], vG=spec["vG"], vA=spec["vA"],
               git_commit=spec["git_commit"])

    config = load_pipeline_config(ROOT / "params.yaml")
    config["routing"]["time_limit_seconds"] = spec["routing_seconds"]
    config["routing"]["strategy"] = spec["strategy"]
    config["exports"]["routing_plot"] = False
    config["exports"]["allocation_plots"] = False
    alloc = config["allocation"]
    alloc.update(time_limit_seconds=spec["time_limit"],
                 threads=spec["threads"], mip_gap=spec["mip_gap"],
                 seed=spec["seed_gurobi"], log=False)

    row.update(depot_node=spec["depot_node"],
               net_nodes=spec.get("net_nodes", ""),
               net_edges=spec.get("net_edges", ""),
               net_is_tree=spec.get("net_is_tree", ""))
    t0 = time.time()
    if method in ("filtered_direct", "proposed_ws"):
        return worker_filtered_direct(spec, row, config, alloc, out, rcom,
                                      warm=(method == "proposed_ws"))
    kwargs = {}
    if method == "proposed":
        # Ponto de ligacao com a A2 (filtro de comunicacao na Fase 1).
        if "comm_filter" in inspect.signature(run_single_experiment).parameters:
            kwargs["comm_filter"] = comm_filter_arg(
                rcom, spec["vA"], spec["vG"],
                spec.get("ugv_path_check", False))
        elif not spec["allow_no_filter"]:
            row.update(status="ERROR", feasible=0,
                       error="routing.comm_filter ainda nao existe (A2)")
            return row
    experiment = run_single_experiment(
        Path(spec["scenario_path"]), spec["strategy"], spec["L"],
        config["routing"]["distance_scale"], spec["routing_seconds"], 1,
        **kwargs)
    row["phase1_s"] = round(time.time() - t0, 3)
    out.mkdir(parents=True, exist_ok=True)
    record = save_routing(experiment, out / "routing", config)
    if experiment["result"] is None:
        row.update(status="ROUTING_FAILED", feasible=0,
                   error=str(experiment.get("error")))
        return row

    sc = experiment["scenario"]
    # n_points = pontos do cenario original (o filtro da A2 pode descarta-los)
    row["n_points"] = len(json.loads(
        Path(spec["scenario_path"]).read_text())["waypoints"])
    depot = sc.road.nodes[spec["depot_node"]].position
    data = prepare_allocation_input(
        sc, record,
        MissionConfig(spec["D"], spec["vA"], spec["vG"], depot),
        source_scenario=str(out / "routing" / "scenario.json"),
        source_result=str(out / "routing" / "routes.json"))
    row["n_flights"] = len(data.flights)
    served = sum(len(f.waypoint_ids) for f in data.flights)
    row["served_points"] = served
    row["dropped_points"] = row["n_points"] - served

    options = dict(alloc)
    options["time_limit"] = options.pop("time_limit_seconds")
    if method != "unconstrained":
        comm = {"enabled": True, "radius": float(rcom),
                "mode": "direct" if method == "direct" else "hybrid"}
        if spec["encoding"] != "legacy":  # ponto de ligacao com a A10
            comm["encoding"] = spec["encoding"]
        if spec.get("bound_cut"):  # A12; padrao desligado
            comm["bound_cut"] = True
        if spec.get("tight_bigm"):
            comm["tight_bigm"] = True
        options["comm"] = comm

    result = solve_allocation(data, **options)
    save_allocation(data, result, out / "allocation", config)
    row.update(status=result.status, runtime_s=round(result.runtime, 3),
               lower_bound=result.lower_bound, gap=result.mip_gap)
    if result.schedule is None:
        row["feasible"] = 0
        return row
    row.update(feasible=1, makespan=result.report.makespan)

    ref = float(rcom) if rcom is not None else spec["posthoc_radius"]
    post = {_r(r): check_schedule(data, result.schedule, r)
            for r in sorted(set(POSTHOC_RADII) | {ref})}
    (out / "posthoc.json").write_text(json.dumps(post, indent=1))
    p = post[_r(ref)]
    row.update(max_dist=round(p["max_distance"], 4),
               frac_above_R=round(p["fraction_above"], 6),
               violating_flights=p["flights_violating"])
    return row


def fd_source_dir(src_root, scenario, rcom):
    """Pasta da execucao Proposed cujos voos o Filtered-Direct reutiliza."""
    return Path(src_root) / f"proposed_{scenario}_R{_r(rcom)}"


def routes_sha(path):
    """Hash dos voos (ordem dos waypoints, extremos, distancias) de um
    input.json da Fase 2; usado para provar voos identicos ao Proposed."""
    import hashlib
    d = json.loads(Path(path).read_text())
    return hashlib.sha256(json.dumps(
        [d["mission"], d["routes"]], sort_keys=True).encode()).hexdigest()


def worker_filtered_direct(spec, row, config, alloc, out, rcom, warm=False):
    """Filtered-Direct: le o input.json exato da Fase 1 do Proposed (sem
    refazer a Fase 1) e roda a Fase 2 com modo direto forcado. A politica de
    MIP start e a do Direct: sequencia de voos diretos (milp.py), calculada
    so a partir dos voos; nada da solucao do Proposed e usado."""
    from tcc_task_allocation.comm import check_schedule
    from tcc_task_allocation.io import load_allocation_input
    from tcc_task_allocation.milp import solve_allocation
    from tcc_task_allocation.pipeline import save_allocation

    src = fd_source_dir(spec["fd_source"], spec["scenario"], rcom)
    src_input = src / "allocation" / "input.json"
    if not src_input.exists():
        row.update(status="ERROR", feasible=0,
                   error=f"input do Proposed ausente: {src_input}")
        return row
    out.mkdir(parents=True, exist_ok=True)
    data = load_allocation_input(src_input)
    row["phase1_s"] = 0.0
    row["n_points"] = len(json.loads(
        Path(spec["scenario_path"]).read_text())["waypoints"])
    row["n_flights"] = len(data.flights)
    served = sum(len(f.waypoint_ids) for f in data.flights)
    row["served_points"] = served
    row["dropped_points"] = row["n_points"] - served
    (out / "source.json").write_text(json.dumps(
        {"proposed_folder": str(src), "routes_sha256": routes_sha(src_input)},
        indent=1))

    options = dict(alloc)
    options["time_limit"] = options.pop("time_limit_seconds")
    comm = {"enabled": True, "radius": float(rcom),
            "mode": "hybrid" if warm else "direct"}
    if spec["encoding"] != "legacy":
        comm["encoding"] = spec["encoding"]
    if spec.get("bound_cut"):
        comm["bound_cut"] = True
    if spec.get("tight_bigm"):
        comm["tight_bigm"] = True
    options["comm"] = comm
    if warm:
        # MIP start = plano do Filtered-Direct (mesmos voos, ja resolvido);
        # o modelo continua o hibrido completo do Proposed.
        fdres = (Path(spec["ws_fd"]) / f"filtered_direct_{spec['scenario']}_R{_r(rcom)}"
                 / "allocation" / "result.json")
        visits = json.loads(fdres.read_text())["schedule"]["visits"]
        options["warm_start"] = visits
        (out / "source.json").write_text(json.dumps(
            {"proposed_folder": str(src), "fd_plan": str(fdres),
             "routes_sha256": routes_sha(src_input)}, indent=1))
    result = solve_allocation(data, **options)
    save_allocation(data, result, out / "allocation", config)
    row.update(status=result.status, runtime_s=round(result.runtime, 3),
               lower_bound=result.lower_bound, gap=result.mip_gap)
    if result.schedule is None:
        row["feasible"] = 0
        return row
    row.update(feasible=1, makespan=result.report.makespan)
    post = {_r(r): check_schedule(data, result.schedule, r)
            for r in sorted(set(POSTHOC_RADII) | {float(rcom)})}
    (out / "posthoc.json").write_text(json.dumps(post, indent=1))
    p = post[_r(rcom)]
    row.update(max_dist=round(p["max_distance"], 4),
               frac_above_R=round(p["fraction_above"], 6),
               violating_flights=p["flights_violating"])
    return row


def _die_with_parent():
    """Se o runner morrer (kill -9), o worker e morto junto (Linux)."""
    try:
        import ctypes
        ctypes.CDLL("libc.so.6").prctl(1, signal.SIGKILL)  # PR_SET_PDEATHSIG
    except Exception:  # noqa: BLE001
        pass


def worker_main(spec_path):
    _die_with_parent()
    spec = json.loads(Path(spec_path).read_text())
    out = Path(spec["folder"])
    if spec.get("fake_seconds") is not None:  # testes, sem Gurobi
        time.sleep(spec["fake_seconds"])
        out.mkdir(parents=True, exist_ok=True)
        (out / "row.json").write_text(json.dumps(
            {"status": "OPTIMAL", "feasible": 1, "makespan": 1.0,
             "runtime_s": spec["fake_seconds"]}))
        return
    try:
        row = worker(spec)
    except Exception as e:  # noqa: BLE001
        row = {"run_id": spec["run_id"], "status": "ERROR", "feasible": 0,
               "error": f"{type(e).__name__}: {e}"}
    out.mkdir(parents=True, exist_ok=True)
    (out / "row.json").write_text(json.dumps(row))


# --------------------------------------------------------------------------
# Orquestracao, controle e estado vivo
# --------------------------------------------------------------------------
CONTROL_WORDS = {"RUN", "PAUSE_AFTER", "PAUSE_NOW", "STOP_AFTER", "STOP_NOW"}
POLL_S = 2.0  # consulta a CONTROLE e grava o estado a cada ~2 s


def read_control(path):
    """Palavra de CONTROLE normalizada (PAUSE = PAUSE_AFTER; invalida = RUN)."""
    try:
        w = Path(path).read_text().strip().upper()
    except OSError:
        return "RUN"
    if w == "PAUSE":
        w = "PAUSE_AFTER"
    return w if w in CONTROL_WORDS else "RUN"


def atomic_write_json(path, data):
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(data, f)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def log_interrupted(out, rid, elapsed, motivo):
    path = Path(out) / "interrompidas.csv"
    new = not path.exists() or path.stat().st_size == 0
    with path.open("a", encoding="utf-8", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        if new:
            w.writerow(["run_id", "decorrido_s", "timestamp", "motivo"])
        w.writerow([rid, round(elapsed, 1),
                    datetime.now(timezone.utc).isoformat(timespec="seconds"),
                    motivo])
        f.flush()
        os.fsync(f.fileno())


def kill_group(proc, grace=3.0):
    """Mata todo o grupo de processos da execucao (SIGTERM, depois SIGKILL)."""
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        try:
            proc.wait(timeout=grace)
            break
        except subprocess.TimeoutExpired:
            continue
    try:
        proc.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        pass


class StopCampaign(Exception):
    def __init__(self, code=0):
        self.code = code


class Campaign:
    def __init__(self, args, total, done_count, state_path):
        self.args, self.total = args, total
        self.feitas = done_count
        self.state_path = state_path
        self.tl = args.time_limit + args.routing_seconds
        self.cur = None  # (rid, method, scenario, rcom, t_start)
        self.estado = "rodando"
        self.sig = None
        self.bloco = None

    # -- estado vivo ---------------------------------------------------
    def write_state(self, estado=None):
        if estado:
            self.estado = estado
        now = time.time()
        d = dict(estado=self.estado, run_id="", method="", scenario="",
                 Rcom="", inicio_epoch=None, tempo_limite_s=self.tl,
                 decorrido_s=0.0, restante_s=0.0, feitas=self.feitas,
                 total=self.total, restante_total_est_s=0.0,
                 atualizado_epoch=now, pid=os.getpid(), bloco=self.bloco,
                 controle=read_control(self.args.control))
        el = 0.0
        if self.cur:
            rid, m, sc, r, t0 = self.cur
            el = now - t0
            d.update(run_id=rid, method=m, scenario=sc,
                     Rcom="" if r is None else _r(r), inicio_epoch=t0,
                     decorrido_s=round(el, 1),
                     restante_s=round(max(0.0, self.tl - el), 1),
                     bloco=BLOCK[m])
        d["restante_total_est_s"] = round(
            max(0.0, (self.total - self.feitas) * self.tl - el), 1)
        try:
            atomic_write_json(self.state_path, d)
        except OSError:
            pass

    def install_signals(self):
        def handler(signum, _frame):
            self.sig = signum
        for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sg, handler)

    def check_signal(self):
        if self.sig is not None:
            raise StopCampaign(128 + self.sig)

    # -- portao entre execucoes ----------------------------------------
    def gate(self):
        """Espera enquanto CONTROLE pedir pausa; sai em STOP_*."""
        announced = False
        while True:
            self.check_signal()
            c = read_control(self.args.control)
            if c in ("STOP_AFTER", "STOP_NOW"):
                raise StopCampaign(0)
            if c == "RUN":
                if announced:
                    print("CONTROLE=RUN: retomando", flush=True)
                self.write_state("rodando")
                return
            if not announced:
                print(f"CONTROLE={c}: pausado, aguardando RUN...", flush=True)
                announced = True
            self.write_state("pausado")
            time.sleep(min(POLL_S, 1.0))

    # -- uma execucao --------------------------------------------------
    def execute(self, rid, method, scen, rcom, spec_path):
        """Retorna ('done'|'cancelled', motivo)."""
        args = self.args
        proc = subprocess.Popen(
            [sys.executable, __file__, "--worker", str(spec_path)],
            start_new_session=True,
            env={**os.environ, "PYTHONPATH": str(ROOT / "src")})
        t0 = time.time()
        self.cur = (rid, method, scen, rcom, t0)
        self.write_state("rodando")
        last = 0.0
        hard = args.time_limit + 60
        try:
            while True:
                try:
                    proc.wait(timeout=0.2)
                    return "done", ""
                except subprocess.TimeoutExpired:
                    pass
                now = time.time()
                if self.sig is not None:
                    kill_group(proc)
                    return "cancelled", f"sinal {self.sig}"
                if now - t0 > hard:
                    kill_group(proc)
                    return "timeout", "hard timeout"
                if now - last >= POLL_S:
                    last = now
                    c = read_control(args.control)
                    if c in ("PAUSE_NOW", "STOP_NOW"):
                        kill_group(proc)
                        return "cancelled", c
                    self.write_state()
        finally:
            self.elapsed = time.time() - t0
            if proc.poll() is None:
                kill_group(proc)


def other_instance_running(state_path):
    try:
        d = json.loads(Path(state_path).read_text())
        pid = int(d["pid"])
        if d.get("estado") in ("rodando", "pausado") and pid != os.getpid():
            cmd = Path(f"/proc/{pid}/cmdline").read_bytes()
            return pid if b"run_cros_campaign" in cmd else None
    except Exception:  # noqa: BLE001
        pass
    return None


def panel(args, pct, text, eta):
    if not args.panel:
        return
    subprocess.run([sys.executable, str(INSTR / "status.py"), "set",
                    "campanha", str(int(pct)), text, "--eta", str(int(eta))],
                   check=False)


def prepare_run(args, method, scen_path, rcom, commit, net=None):
    scen = scen_path.stem
    rid = run_id(method, scen, rcom)
    folder = Path(args.out) / rid
    if folder.exists():
        import shutil
        shutil.rmtree(folder)
    folder.mkdir(parents=True)
    seed = int("".join(c for c in scen if c.isdigit()) or 0)
    spec = dict(run_id=rid, scenario=scen, seed=seed, method=method,
                Rcom=rcom, L=args.L, D=args.D, vG=args.vg, vA=args.va,
                scenario_path=str(scen_path), folder=str(folder),
                time_limit=args.time_limit, threads=args.threads,
                mip_gap=args.mip_gap, seed_gurobi=args.gurobi_seed,
                routing_seconds=args.routing_seconds,
                strategy=args.strategy,
                depot_node=scenario_depot(scen_path, args.depot_node),
                net_nodes=(net or {}).get("n_nodes", ""),
                net_edges=(net or {}).get("n_edges", ""),
                net_is_tree=int(bool((net or {}).get("is_tree")))
                if net else "",
                encoding=args.encoding, git_commit=commit,
                posthoc_radius=args.posthoc_radius,
                allow_no_filter=args.allow_no_filter,
                ugv_path_check=args.ugv_path_check,
                bound_cut=args.bound_cut, tight_bigm=args.tight_bigm,
                fake_seconds=args.fake_worker_seconds,
                fd_source=args.fd_source, ws_fd=args.ws_fd)
    (folder / "spec.json").write_text(json.dumps(spec, indent=1))
    return rid, folder, spec


def finish_row(args, spec, folder, rcom, commit, outcome, t0):
    if outcome == "timeout":
        row = {"status": "ERROR", "feasible": 0, "error": "hard timeout"}
    else:
        try:
            row = json.loads((folder / "row.json").read_text())
        except Exception as e:  # noqa: BLE001
            row = {"status": "ERROR", "feasible": 0,
                   "error": f"worker sem resultado: {e}"}
    base = {k: spec[k] for k in ("run_id", "scenario", "seed", "method",
                                 "L", "D")}
    base.update(depot_node=spec["depot_node"], net_nodes=spec["net_nodes"],
                net_edges=spec["net_edges"], net_is_tree=spec["net_is_tree"])
    base.update(Rcom="" if rcom is None else _r(rcom), vG=args.vg,
                vA=args.va, git_commit=commit)
    row = {**base, **{k: v for k, v in row.items() if v != "" or k not in base}}
    row["timestamp"] = datetime.now(timezone.utc).isoformat(
        timespec="seconds")
    if row.get("runtime_s", "") == "":
        row["runtime_s"] = round(time.time() - t0, 3)
    if row.get("error"):
        (folder / "error.txt").write_text(str(row["error"]))
        print(f"  {spec['run_id']}: {row['status']} ({row['error']})",
              flush=True)
    return row


def parse():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--scenarios", default="data/scenarios/cros",
                   help="pasta ou glob de cros_s*.json")
    p.add_argument("--methods", nargs="+", default=list(METHODS),
                   choices=tuple(BLOCK))
    p.add_argument("--radii", nargs="+", type=float, default=list(RADII))
    p.add_argument("--out", default="data/cros_runs")
    p.add_argument("--time-limit", type=float, default=FROZEN["time_limit"])
    p.add_argument("--threads", type=int, default=16)
    p.add_argument("--only-block", type=int, choices=(1, 2, 3, 4))
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--resume", action=argparse.BooleanOptionalAction,
                   default=True)
    p.add_argument("--L", type=float, default=FROZEN["L"])
    p.add_argument("--D", type=int, default=FROZEN["D"])
    p.add_argument("--vg", type=float, default=FROZEN["vG"])
    p.add_argument("--va", type=float, default=FROZEN["vA"])
    p.add_argument("--mip-gap", type=float, default=FROZEN["mip_gap"])
    p.add_argument("--gurobi-seed", type=int, default=FROZEN["seed"])
    p.add_argument("--routing-seconds", type=int,
                   default=FROZEN["routing_seconds"])
    p.add_argument("--strategy", default=FROZEN["strategy"])
    p.add_argument("--depot-node", default=str(FROZEN["depot_node"]),
                   help="no do deposito (int) ou 'auto' = meta.depot_node "
                        "de cada cenario (padrao: 16)")
    p.add_argument("--depot-degree", default="3",
                   help="grau exigido do deposito (int) ou 'any'")
    p.add_argument("--pattern", default="cros_s*.json",
                   help="glob dos cenarios dentro da pasta (ex.: cros_*.json)")
    p.add_argument("--check-only", action="store_true",
                   help="so verifica as redes (preflight) e sai")
    p.add_argument("--encoding", choices=("legacy", "linear"),
                   default="legacy")
    p.add_argument("--posthoc-radius", type=float, default=600.0,
                   help="R de referencia do pos-hoc em 'unconstrained'")
    p.add_argument("--allow-no-filter", action="store_true",
                   help="teste: 'proposed' sem o filtro da A2 (invalido)")
    p.add_argument("--ugv-path-check", action="store_true",
                   help="filtro A2: voo estatico exige caminho a->b em C_k "
                        "(correcao A11; padrao desligado)")
    p.add_argument("--bound-cut", action="store_true",
                   help="A12: corte T >= soma dos voos diretos (linear)")
    p.add_argument("--tight-bigm", action="store_true",
                   help="A12: M_t = makespan da sequencia direta viavel")
    p.add_argument("--panel", action="store_true",
                   help="atualizar progresso.json (so na campanha real)")
    p.add_argument("--control", default=str(INSTR / "CONTROLE"),
                   help="RUN|PAUSE_AFTER|PAUSE_NOW|STOP_AFTER|STOP_NOW")
    p.add_argument("--state", default=str(INSTR / "campanha_estado.json"))
    p.add_argument("--fake-worker-seconds", type=float, default=None,
                   help="teste sem Gurobi: worker falso que dorme N s")
    p.add_argument("--ws-fd", default="",
                   help="proposed_ws: pasta com as execucoes filtered_direct_*")
    p.add_argument("--fd-source", default="",
                   help="filtered_direct: pasta com as execucoes proposed_* "
                        "(le allocation/input.json; somente leitura)")
    p.add_argument("--worker", metavar="SPEC", help=argparse.SUPPRESS)
    return p.parse_args()


def main():
    args = parse()
    if args.worker:
        return worker_main(args.worker)

    files = find_scenarios(args.scenarios if Path(args.scenarios).is_absolute()
                           else str(ROOT / args.scenarios), args.pattern)
    if not files:
        sys.exit(f"nenhum cenario em {args.scenarios}")
    if args.depot_node != "auto":
        args.depot_node = int(args.depot_node)
    degree = None if args.depot_degree == "any" else int(args.depot_degree)
    bad, nets = preflight(files, args.depot_node, degree)
    if bad:
        sys.exit(f"cenario/rede invalido: {bad[:5]} (+{max(0, len(bad)-5)})")
    n_tree = sum(bool(i.get("is_tree")) for i in nets.values())
    print(f"redes: {len(nets)} cenarios; arvores {n_tree}, com ciclo "
          f"{len(nets) - n_tree}", flush=True)
    if args.check_only:
        return
    if ("filtered_direct" in args.methods or "proposed_ws" in args.methods) and not (
            args.fd_source and Path(args.fd_source).is_dir()):
        sys.exit("filtered_direct exige --fd-source (pasta dos proposed_*)")
    methods = [m for m in args.methods
               if args.only_block in (None, BLOCK[m])]
    by_name = {f.stem: f for f in files}
    runs = plan_runs(list(by_name), methods, args.radii)

    counts = {m: sum(1 for r in runs if r[0] == m) for m in methods}
    worst = sum(args.time_limit + FROZEN["routing_seconds"] for _ in runs)
    print("execucoes por bloco:",
          {f"{BLOCK[m]}:{m}": c for m, c in counts.items()},
          "total", len(runs))
    print(f"tempo maximo: {worst/3600:.2f} h "
          f"({args.time_limit:g} s + {FROZEN['routing_seconds']} s por exec.)")
    if args.dry_run:
        return

    out = Path(args.out) if Path(args.out).is_absolute() else ROOT / args.out
    args.out = str(out)
    out.mkdir(parents=True, exist_ok=True)
    results = out / "results.csv"
    commit = git_commit()
    meta = dict(git_commit=commit, frozen=FROZEN, args=vars(args),
                n_runs=len(runs), n_scenarios=len(files),
                started=datetime.now(timezone.utc).isoformat(),
                comm_filter_available="comm_filter" in inspect.signature(
                    __import__("tcc_routing.experiments", fromlist=["x"])
                    .run_single_experiment).parameters
                if args.fake_worker_seconds is None and _can_import()
                else None)
    meta_file = out / "campaign_meta.json"
    if meta_file.exists():  # retomada: preserva o meta original
        meta_file = out / ("campaign_meta_resume_"
                           + datetime.now().strftime("%Y%m%dT%H%M%S")
                           + ".json")
    meta_file.write_text(json.dumps(meta, indent=1, default=str))

    done = done_ids(results) if args.resume else set()
    todo = [r for r in runs if run_id(r[0], r[1], r[2]) not in done]
    print(f"{len(done & {run_id(*r) for r in runs})} ja feitas; "
          f"{len(todo)} a executar", flush=True)
    camp = Campaign(args, len(runs), len(runs) - len(todo), args.state)
    other = other_instance_running(args.state)
    if other:
        sys.exit(f"outra campanha ja esta rodando (pid {other})")
    camp.install_signals()
    t_start, n_done = time.time(), 0
    code = 0
    try:
        for m, s, r in todo:
            while True:  # repete a mesma execucao se cancelada por PAUSE_NOW
                camp.gate()
                rid, folder, spec = prepare_run(args, m, by_name[s], r,
                                                commit, nets.get(s))
                t0 = time.time()
                outcome, why = camp.execute(rid, m, s, r,
                                            folder / "spec.json")
                camp.cur = None
                if outcome == "cancelled":
                    log_interrupted(out, rid, camp.elapsed, why)
                    print(f"  {rid}: cancelada ({why}) apos "
                          f"{camp.elapsed:.0f} s; recomeca do zero",
                          flush=True)
                    camp.check_signal()
                    if why == "STOP_NOW":
                        raise StopCampaign(0)
                    continue  # PAUSE_NOW: o gate espera o RUN
                break
            row = finish_row(args, spec, folder, r, commit, outcome, t0)
            commit_row(results, row)
            camp.feitas += 1
            n_done += 1
            print(f"[{n_done}/{len(todo)}] {row['run_id']} {row['status']} "
                  f"makespan={row.get('makespan', '')}", flush=True)
            camp.write_state()
            if n_done % 10 == 0 or n_done == len(todo):
                el = time.time() - t_start
                eta = el / n_done * (len(todo) - n_done) / 60
                panel(args, 100 * camp.feitas / len(runs),
                      f"{n_done}/{len(todo)} execucoes", eta)
        camp.write_state("concluido")
    except StopCampaign as e:
        code = e.code
        camp.cur = None
        camp.write_state("parado")
        print(f"campanha parada (codigo {code}); retome com o mesmo "
              "comando (--resume)", flush=True)
    sys.exit(code)


def _can_import():
    sys.path.insert(0, str(ROOT / "src"))
    try:
        import tcc_routing.experiments  # noqa: F401
        return True
    except Exception:
        return False


if __name__ == "__main__":
    main()
