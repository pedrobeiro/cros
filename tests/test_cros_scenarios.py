import csv
import hashlib
from pathlib import Path

import numpy as np
import pytest

from tcc_routing.cost_matrix import build_cost_matrix
from tcc_routing.io import load_scenario
from tcc_routing.routing import ORToolsDroneRoutingSolver

DIR = Path(__file__).resolve().parents[1] / "data" / "scenarios" / "cros"
FILES = sorted(DIR.glob("cros_s*.json"))


def test_count_and_manifest():
    assert len(FILES) == 33
    rows = list(csv.DictReader((DIR / "manifest.csv").open()))
    assert len(rows) == 33
    for r in rows:
        f = DIR / f"{r['scenario']}.json"
        assert hashlib.sha256(f.read_bytes()).hexdigest().startswith(r["sha256"])
        assert int(r["n_points"]) == 50
        assert int(r["above_400"]) == 0


@pytest.mark.parametrize("f", FILES, ids=lambda p: p.stem)
def test_load_bounds(f):
    s = load_scenario(f)
    assert len(s.waypoints) == 50
    for w in s.waypoints.values() if isinstance(s.waypoints, dict) else s.waypoints:
        x, y = w.position
        assert 0 <= x <= 1500 and 0 <= y <= 1500


@pytest.mark.parametrize("f", FILES, ids=lambda p: p.stem)
def test_phase1_L1400(f):
    s = load_scenario(f)
    costs = build_cost_matrix(s)
    res = ORToolsDroneRoutingSolver(max_range=1400.0, time_limit_seconds=5).solve(s, costs)
    covered = sorted(w for r in res.routes for w in r.waypoint_ids)
    assert covered == list(range(50)) or len(covered) == 50


def test_generator_deterministic_and_matches(tmp_path):
    import subprocess, sys
    script = Path(__file__).resolve().parents[1] / "scripts" / "gerar_cros_cenarios.py"
    a, b = tmp_path / "a", tmp_path / "b"
    for o in (a, b):
        subprocess.run([sys.executable, str(script), "--out", str(o)], check=True, capture_output=True)
    names = [f.name for f in sorted(a.iterdir())]
    assert len(names) == 34
    for n in names:
        assert (a / n).read_bytes() == (b / n).read_bytes()
    for f in FILES:
        assert (a / f.name).read_bytes() == f.read_bytes()
    assert (a / "manifest.csv").read_bytes() == (DIR / "manifest.csv").read_bytes()
