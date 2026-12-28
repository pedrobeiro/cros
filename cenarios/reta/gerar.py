#!/usr/bin/env python3
"""Gera as 33 instancias do cenario Simple-alternativo "reta" -> cros_r01..r33.json + manifest.csv + rede_reta.json.

Rede: UMA rua reta horizontal em y=750, x=0..1500 (pontas na borda). Discretizada em 16 trechos de 93.75 m
(17 nos, ids 0..16, ~100 m; poucos nos). No central = id 8 (x=750), grau 2. A rede e uma arvore (is_tree=true),
logo o limite inferior LB2 vale.
Deposito = no 8 (grau 2): exige `--depot-degree any` no runner (`--depot-node auto`, le meta.depot_node).
50 waypoints/instancia, semente k (k=1..33): 3 clusters gaussianos de 8 (sigma=75), um por regiao
(esquerda-acima x[150,450], centro-acima x[600,900], direita-abaixo x[1050,1350]; centro do cluster a 80-300 da rua)
+ 26 uniformes. Distancia a rua 25-380 (dois lados), separacao >= 20, margem 10, todos alcancaveis com Rcom>=400.
Parametros (fixos no runner): D=4, L=1400, vG=vA=15. Deterministico. Uso: python3 gerar.py
"""
import json, hashlib
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
W, YR = 1500.0, 750.0
NSEG = 16
DMIN, DMAX, MARGEM, SEP, SIGMA = 25.0, 380.0, 10.0, 20.0, 75.0
N_CL, N_TOTAL = 8, 50
# (xmin, xmax, sinal: +1 acima da rua, -1 abaixo)
REGIOES = [(150, 450, +1), (600, 900, +1), (1050, 1350, -1)]


def rede():
    xs = np.linspace(0, W, NSEG + 1)
    nodes = [{"id": i, "x": float(x), "y": YR} for i, x in enumerate(xs)]
    edges = [{"id": i, "start_node": i, "end_node": i + 1} for i in range(NSEG)]
    return {"workspace": {"x_min": 0.0, "x_max": W, "y_min": 0.0, "y_max": W},
            "road": {"nodes": nodes, "edges": edges}}, NSEG // 2


def dist(q):
    return abs(q[1] - YR)  # x sempre dentro de [0,1500] -> projecao cai na rua


def gen_points(seed):
    rng = np.random.default_rng(seed)
    ok = lambda q: DMIN <= dist(q) <= DMAX and MARGEM <= q[0] <= W - MARGEM and MARGEM <= q[1] <= W - MARGEM
    pts, tags = [], []
    free = lambda q: all(np.linalg.norm(q - p) >= SEP for p in pts)
    for reg, (x0, x1, s) in enumerate(REGIOES):
        c = np.array([rng.uniform(x0, x1), YR + s * rng.uniform(80, 300)])
        got = 0
        while got < N_CL:
            q = c + rng.normal(0, SIGMA, 2)
            if ok(q) and free(q):
                pts.append(q); tags.append(f"cluster{reg}"); got += 1
    while len(pts) < N_TOTAL:
        q = rng.uniform(0, W, 2)
        if ok(q) and free(q):
            pts.append(q); tags.append("uniform")
    return np.array(pts), tags


def main(out=HERE):
    base, depot = rede()
    (Path(out) / "rede_reta.json").write_text(json.dumps(
        {**base, "waypoints": [], "meta": {"scenario": "reta", "depot_node": depot, "is_tree": True}}, indent=2))
    lines = ["scenario,seed,n_points,n_cluster,dist_min,dist_median,dist_max,above_400,above_500,above_600,above_800,distribution,sha256"]
    for k in range(1, 34):
        pts, tags = gen_points(k)
        name = f"cros_r{k:02d}"
        d = {**base,
             "waypoints": [{"id": i, "x": float(x), "y": float(y)} for i, (x, y) in enumerate(pts)],
             "meta": {"scenario": "simple_reta", "instance": k, "seed": k, "depot_node": depot,
                      "is_tree": True, "distribution": "mixed_3clusters_uniform", "generator_version": "reta-1"}}
        p = Path(out) / f"{name}.json"; p.write_text(json.dumps(d, indent=2))
        dd = np.abs(pts[:, 1] - YR)
        h = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
        nc = sum(t.startswith("cluster") for t in tags)
        lines.append(f"{name},{k},{len(pts)},{nc},{dd.min():.1f},{np.median(dd):.1f},{dd.max():.1f},{int((dd>400).sum())},{int((dd>500).sum())},{int((dd>600).sum())},{int((dd>800).sum())},mixed_3clusters_uniform,{h}")
    (Path(out) / "manifest.csv").write_text("\n".join(lines) + "\n")
    print(len(lines) - 1, "instancias")


if __name__ == "__main__":
    main()
