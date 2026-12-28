"""Testes do baseline Filtered-Direct (FD1).

Rodam sobre as saidas existentes (FD_DIRS = pastas separadas por ':';
padrao: as pastas da campanha, se existirem). Cada pasta de FD e pareada com
a pasta do Proposed correspondente (somente leitura). Sem saidas, os testes
sao ignorados (skip).
"""
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    "cros", ROOT / "scripts" / "run_cros_campaign.py")
cros = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cros)

SOURCES = {  # sufixo do cenario -> pasta dos proposed_*
    "s": ROOT / "runs" / "simple" / "cros_runs",
    "k": ROOT / "runs" / "complex" / "cros_runs_c11",
}
DEFAULT = [ROOT / "runs" / "simple" / "cros_runs_fd_simple",
           ROOT / "runs" / "complex" / "cros_runs_fd_complex"]
DIRS = [Path(p) for p in os.environ.get("FD_DIRS", "").split(":") if p] or \
    [d for d in DEFAULT if (d / "results.csv").exists()]


def pairs():
    out = []
    for d in DIRS:
        for r in csv.DictReader(open(d / "results.csv")):
            src = SOURCES[r["scenario"][len("cros_")]]
            out.append((d / r["run_id"], r, cros.fd_source_dir(
                src, r["scenario"], r["Rcom"])))
    return out


PAIRS = pairs()
pytestmark = pytest.mark.skipif(not PAIRS, reason="sem saidas do FD")
IDS = [p[1]["run_id"] for p in PAIRS]


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@pytest.mark.parametrize("fd,row,prop", PAIRS, ids=IDS)
def test_1_voos_identicos_ao_proposed(fd, row, prop):
    if row["status"] == "ERROR":
        pytest.fail("ERROR")
    a, b = fd / "allocation" / "input.json", prop / "allocation" / "input.json"
    assert sha(a) == sha(b)  # input.json byte a byte
    assert cros.routes_sha(a) == cros.routes_sha(b)
    src = json.loads((fd / "source.json").read_text())
    assert src["routes_sha256"] == cros.routes_sha(b)
    ra = json.loads(b.read_text())["routes"]
    assert [r["waypoint_ids"] for r in ra] == \
        [r["waypoint_ids"] for r in json.loads(a.read_text())["routes"]]


@pytest.mark.parametrize("fd,row,prop", PAIRS, ids=IDS)
def test_2_todos_os_voos_diretos(fd, row, prop):
    if row["status"] == "INFEASIBLE_COMM":
        pytest.skip("sem plano (algum voo sem modo direto)")
    from tcc_task_allocation.results import load_run
    run = load_run(fd / "allocation")
    ids = [v.event_id for v in run.schedule.visits]
    # modo direto (w_k=1): lancamento e recuperacao do voo sao consecutivos
    # na rota do UGV (nenhuma regiao estatica / evento intermediario)
    for f in run.data.flights:
        i, j = ids.index(f.event_a_id), ids.index(f.event_b_id)
        assert abs(i - j) == 1, (f.route_id, i, j)
    assert row["violating_flights"] == "0"
    assert float(row["max_dist"]) <= float(row["Rcom"]) + 1e-3
    assert json.loads((fd / "spec.json").read_text())["method"] == \
        "filtered_direct"


@pytest.mark.parametrize("fd,row,prop", PAIRS, ids=IDS)
def test_3_plano_valido(fd, row, prop):
    if row["feasible"] != "1":
        pytest.skip("sem plano")
    from tcc_task_allocation.results import load_run
    run = load_run(fd / "allocation")  # revalida plano (0 erros) e metricas
    assert abs(run.report.makespan - float(row["makespan"])) < 1e-6


@pytest.mark.parametrize("fd,row,prop", PAIRS, ids=IDS)
def test_4_makespan_ge_proposed_quando_ambos_otimos(fd, row, prop):
    pr = json.loads((prop / "row.json").read_text())
    if row["status"] == pr["status"] == "OPTIMAL":
        # otimos com gap 1%: tolerancia de 1% (cada um pode estar 1% acima)
        assert float(row["makespan"]) >= float(pr["makespan"]) * 0.99 - 1e-6
    else:
        print("registro:", row["run_id"], row["status"], row["makespan"],
              "| proposed", pr["status"], pr.get("makespan"))


@pytest.mark.parametrize("fd,row,prop", PAIRS, ids=IDS)
def test_5_parametros_fixos(fd, row, prop):
    s = json.loads((fd / "spec.json").read_text())
    assert (s["time_limit"], s["mip_gap"], s["seed_gurobi"], s["threads"],
            s["encoding"]) == (100.0, 0.01, 0, 16, "linear")
    assert s["bound_cut"] and s["tight_bigm"]


def test_5b_reproduz_com_a_semente(tmp_path):
    """Repete uma execucao OPTIMAL pelo worker (mesma semente): o makespan
    coincide dentro do gap de 1%."""
    cand = [p for p in PAIRS if p[1]["status"] == "OPTIMAL"]
    if not cand:
        pytest.skip("nenhuma execucao OPTIMAL")
    fd, row, prop = cand[0]
    s = json.loads((fd / "spec.json").read_text())
    s["folder"] = str(tmp_path / "rep")
    cros.sys.path.insert(0, str(ROOT / "src"))
    from tcc_task_allocation.pipeline_config import load_pipeline_config
    cfg = load_pipeline_config(ROOT / "params.yaml")
    cfg["exports"]["routing_plot"] = False
    cfg["exports"]["allocation_plots"] = False
    alloc = cfg["allocation"]
    alloc.update(time_limit_seconds=s["time_limit"], threads=s["threads"],
                 mip_gap=s["mip_gap"], seed=s["seed_gurobi"], log=False)
    new = cros.worker_filtered_direct(
        s, {k: "" for k in cros.FIELDS}, cfg, alloc,
        Path(s["folder"]), s["Rcom"])
    assert new["status"] == "OPTIMAL"
    assert abs(new["makespan"] - float(row["makespan"])) \
        <= 0.01 * float(row["makespan"]) + 1e-6
