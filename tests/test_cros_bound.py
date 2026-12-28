"""A12: corte de voos diretos e big-M justo nao alteram o otimo."""

import pytest

from tcc_task_allocation.comm import build_comm_plan
from tcc_task_allocation.milp import solve_allocation
from tcc_task_allocation.travel import build_travel_data

from test_comm_linear import feasible_radius, instance

OPTS = dict(log=False, time_limit=40, threads=2, mip_gap=0.0)
CONFIGS = {
    "base": {},
    "cut": {"bound_cut": True},
    "bigm": {"tight_bigm": True},
    "both": {"bound_cut": True, "tight_bigm": True},
}
# 18 instancias (exclui as que o hibrido nao fecha em poucos segundos)
SEEDS = [s for s in range(102, 125) if s not in (104, 110, 116, 119, 122)]


def run(data, radius, mode, **extra):
    comm = {"enabled": True, "radius": radius, "encoding": "linear",
            "mode": mode, **extra}
    return solve_allocation(data, comm=comm, **OPTS)


@pytest.mark.parametrize("mode", ["hybrid", "direct"])
@pytest.mark.parametrize("seed", SEEDS)
def test_bound_features_keep_optimum(seed, mode):
    data = instance(seed, n_flights=3 + seed % 3, n_points=10 + seed % 4)
    radius = feasible_radius(data, seed)
    if radius is None:
        pytest.skip("sem raio viavel na grade")
    res = {k: run(data, radius, mode, **v) for k, v in CONFIGS.items()}
    if res["base"].status == "INFEASIBLE_COMM":
        for r in res.values():
            assert r.status == "INFEASIBLE_COMM"
        return
    for k, r in res.items():
        assert r.status == res["base"].status, k
    if res["base"].status != "OPTIMAL":
        pytest.skip("base sem otimo")
    for k, r in res.items():
        assert r.objective == pytest.approx(
            res["base"].objective, abs=1e-6
        ), k


def test_flags_default_off_equivalent():
    """Sem as chaves o comportamento e o da v3 (mesma otimo e bound)."""
    data = instance(7)
    radius = feasible_radius(data, 7)
    a = run(data, radius, "hybrid")
    b = run(data, radius, "hybrid", bound_cut=False, tight_bigm=False)
    assert a.objective == b.objective
    assert a.lower_bound == b.lower_bound


def test_config_validation():
    from tcc_task_allocation.pipeline_config import load_pipeline_config
    import pathlib

    cfg = load_pipeline_config(pathlib.Path(__file__).parents[1] / "params.yaml")
    assert cfg["comm"]["bound_cut"] is False
    assert cfg["comm"]["tight_bigm"] is False
