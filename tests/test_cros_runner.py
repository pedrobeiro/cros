import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location(
    "cros", Path(__file__).resolve().parents[1] / "scripts" / "run_cros_campaign.py")
cros = importlib.util.module_from_spec(spec)
spec.loader.exec_module(cros)


def row(rid, status="OPTIMAL"):
    return {"run_id": rid, "status": status, "method": "direct"}


def test_append_resume_and_truncated(tmp_path):
    f = tmp_path / "results.csv"
    cros.append_row(f, row("a"))
    cros.append_row(f, row("b", "ERROR"))
    assert cros.done_ids(f) == {"a"}  # ERROR nao e final
    with f.open("a") as fh:
        fh.write("c,cros_s03,3,dir")  # truncada, sem \n
    assert [r["run_id"] for r in cros.read_results(f)] == ["a", "b"]
    assert f.read_bytes().endswith(b"\n")
    cros.append_row(f, row("c", "TIME_LIMIT"))
    assert cros.done_ids(f) == {"a", "c"}


def test_truncated_with_newline(tmp_path):
    f = tmp_path / "r.csv"
    cros.append_row(f, row("a"))
    with f.open("a") as fh:
        fh.write("b,x\n")
    assert [r["run_id"] for r in cros.read_results(f)] == ["a"]


def test_plan_counts():
    sc = [f"cros_s{i:02d}" for i in range(1, 34)]
    runs = cros.plan_runs(sc, cros.METHODS, cros.RADII)
    n = {m: sum(r[0] == m for r in runs) for m in cros.METHODS}
    assert n == {"unconstrained": 33, "direct": 132, "proposed": 132}
    assert len({cros.run_id(*r) for r in runs}) == 297


def test_error_retry_replaces_row(tmp_path):
    f = tmp_path / "r.csv"
    cros.commit_row(f, row("a"))
    cros.commit_row(f, row("b", "ERROR"))
    cros.commit_row(f, row("b", "OPTIMAL"))
    rows = cros.read_results(f)
    assert [r["run_id"] for r in rows] == ["a", "b"]
    assert rows[1]["status"] == "OPTIMAL"
    assert not (tmp_path / "r.csv.tmp").exists()


def test_comm_filter_arg_is_dict():
    assert cros.comm_filter_arg(600, 15, 15) == {
        "radius": 600.0, "uav_speed": 15.0, "ugv_speed": 15.0}


def test_depot_check_bad_json(tmp_path):
    f = tmp_path / "x.json"
    f.write_text("{")
    assert "ilegivel" in cros.depot_check(f, 16)


# Nota: a equivalencia proposed(R=5000) ~ unconstrained foi inconclusiva em
# 20 s (gap ~0,6 nos dois); sera checada pelo Integrador com tempo maior.


# --------------------------------------------------------------------------
# Controle, estado vivo e retomada (worker falso, sem Gurobi)
# --------------------------------------------------------------------------
import json
import os
import signal
import subprocess
import sys
import time

SCRIPT = Path(cros.__file__)


def _make_scenarios(d, n=3):
    d.mkdir()
    nodes = [{"id": i, "x": i, "y": 0} for i in range(18)]
    edges = [{"id": 0, "start_node": 16, "end_node": 0},
             {"id": 1, "start_node": 16, "end_node": 1},
             {"id": 2, "start_node": 16, "end_node": 17}]
    for i in range(1, n + 1):
        (d / f"cros_s{i:02d}.json").write_text(json.dumps(
            {"road": {"nodes": nodes, "edges": edges}, "waypoints": []}))
    return d


class Camp:
    def __init__(self, tmp, secs=5, n=3):
        self.tmp = tmp
        self.sc = _make_scenarios(tmp / "sc", n)
        self.ctl = tmp / "CONTROLE"
        self.ctl.write_text("RUN")
        self.state = tmp / "state.json"
        self.out = tmp / "out"
        self.secs = secs
        self.p = None

    def start(self):
        self.p = subprocess.Popen(
            [sys.executable, str(SCRIPT), "--scenarios", str(self.sc),
             "--methods", "direct", "--radii", "400", "--out", str(self.out),
             "--control", str(self.ctl), "--state", str(self.state),
             "--fake-worker-seconds", str(self.secs)],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return self.p

    def st(self):
        try:
            return json.loads(self.state.read_text())
        except Exception:
            return {}

    def wait_for(self, cond, timeout=30):
        t = time.time()
        while time.time() - t < timeout:
            if cond(self.st()):
                return self.st()
            time.sleep(0.2)
        raise AssertionError(f"timeout; estado={self.st()}")

    def ids(self):
        f = self.out / "results.csv"
        return [r["run_id"] for r in cros.read_results(f)] if f.exists() else []

    def cleanup(self):
        if self.p and self.p.poll() is None:
            self.p.kill()


def test_state_and_pause_after(tmp_path):
    c = Camp(tmp_path, secs=9)
    c.start()
    try:
        s = c.wait_for(lambda s: s.get("run_id") and s["decorrido_s"] > 1)
        assert s["estado"] == "rodando" and s["total"] == 3
        assert s["tempo_limite_s"] == 105
        assert abs(s["decorrido_s"] + s["restante_s"] - 105) < 0.2
        assert s["restante_total_est_s"] <= 3 * 105
        c.ctl.write_text("PAUSE_AFTER")
        s = c.wait_for(lambda s: s.get("estado") == "pausado")
        assert c.ids() == ["direct_cros_s01_R400"]  # terminou a em curso
        assert s["run_id"] == "" and s["feitas"] == 1
        time.sleep(3)
        assert len(c.ids()) == 1  # segue pausado
        c.ctl.write_text("RUN")
        assert c.p.wait(timeout=30) == 0
        assert len(c.ids()) == 3 and len(set(c.ids())) == 3
        assert c.st()["estado"] == "concluido"
        assert not (c.out / "interrompidas.csv").exists()
    finally:
        c.cleanup()


def test_pause_now_discards_and_restarts(tmp_path):
    c = Camp(tmp_path, secs=10, n=2)
    c.start()
    try:
        c.wait_for(lambda s: s.get("run_id") and s["decorrido_s"] > 1)
        c.ctl.write_text("PAUSE_NOW")
        c.wait_for(lambda s: s.get("estado") == "pausado")
        assert c.ids() == []  # nada gravado
        lines = (c.out / "interrompidas.csv").read_text().splitlines()
        assert lines[0] == "run_id,decorrido_s,timestamp,motivo"
        assert lines[1].startswith("direct_cros_s01_R400,") and "PAUSE_NOW" in lines[1]
        c.ctl.write_text("RUN")
        assert c.p.wait(timeout=40) == 0
        assert c.ids() == ["direct_cros_s01_R400", "direct_cros_s02_R400"]
    finally:
        c.cleanup()


def test_stop_now_exits_0_and_resume(tmp_path):
    c = Camp(tmp_path, secs=9)
    c.start()
    try:
        c.wait_for(lambda s: s.get("run_id") and s["decorrido_s"] > 1)
        c.ctl.write_text("STOP_NOW")
        assert c.p.wait(timeout=20) == 0
        assert c.st()["estado"] == "parado" and c.ids() == []
        assert "STOP_NOW" in (c.out / "interrompidas.csv").read_text()
        c.ctl.write_text("RUN")
        c.secs = 1
        assert c.start().wait(timeout=40) == 0
        assert len(c.ids()) == 3 and len(set(c.ids())) == 3
    finally:
        c.cleanup()


def test_stop_after(tmp_path):
    c = Camp(tmp_path, secs=3)
    c.start()
    try:
        c.wait_for(lambda s: s.get("run_id"))
        c.ctl.write_text("STOP_AFTER")
        assert c.p.wait(timeout=30) == 0
        assert c.ids() == ["direct_cros_s01_R400"]
        assert c.st()["estado"] == "parado"
    finally:
        c.cleanup()


def test_sigterm_clean(tmp_path):
    c = Camp(tmp_path, secs=10)
    c.start()
    try:
        c.wait_for(lambda s: s.get("run_id") and s["decorrido_s"] > 1)
        c.p.send_signal(signal.SIGTERM)
        assert c.p.wait(timeout=20) == 128 + signal.SIGTERM
        assert c.st()["estado"] == "parado" and c.ids() == []
        assert "sinal" in (c.out / "interrompidas.csv").read_text()
    finally:
        c.cleanup()


def test_kill9_and_resume(tmp_path):
    c = Camp(tmp_path, secs=2)
    c.start()
    try:
        c.wait_for(lambda s: s.get("feitas", 0) >= 1 and s.get("run_id"))
        c.p.kill()
        c.p.wait()
        time.sleep(0.5)
        done = c.ids()
        assert 1 <= len(done) < 3
        assert c.start().wait(timeout=40) == 0
        assert len(c.ids()) == 3 and len(set(c.ids())) == 3
    finally:
        c.cleanup()
