#!/usr/bin/env python3
"""Gera as 33 instancias do cenario Complex (rede da c27_organica_suave) -> cros_c01..c33.json + manifest.csv.

Rede: identica a cenarios_candidatos/c27_organica_suave/cros_c27.json (copiada em rede_c27.json). Depot = meta.depot_node da c27.
50 waypoints/instancia, semente 3100+k (k=1..33): 3 clusters de 8 (sigma=75), um em cada uma de 3 REGIOES
+ 26 uniformes; distancia a rede 25-380; separacao >= 20; margem 10.
Regioes: a rede (grade organica) nao tem 3 regioes obvias; usa-se 3 faixas verticais espacadas do mapa
(x em [150,500], [550,950], [1000,1350]); o centro de cada cluster cai na faixa e a 80-300 da rede.
Determinístico. Uso: python3 gerar.py
"""
import json, hashlib
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
W = 1500.0
DMIN, DMAX, MARGEM, SEP, SIGMA = 25.0, 380.0, 10.0, 20.0, 75.0
N_CL, N_TOTAL = 8, 50
BANDS = [(150, 500), (550, 950), (1000, 1350)]


def dist_to_net(P, nodes, edges):
    P = np.atleast_2d(P); best = np.full(len(P), np.inf)
    for a, b in edges:
        A, B = nodes[a], nodes[b]; AB = B - A
        t = np.clip(((P - A) @ AB) / (AB @ AB), 0, 1)
        best = np.minimum(best, np.linalg.norm(P - (A + t[:, None] * AB), axis=1))
    return best


def gen_points(seed, nodes, edges):
    rng = np.random.default_rng(seed)
    ok = lambda q: DMIN <= dist_to_net(q, nodes, edges)[0] <= DMAX and MARGEM <= q[0] <= W - MARGEM and MARGEM <= q[1] <= W - MARGEM
    pts, tags = [], []
    free = lambda q: all(np.linalg.norm(q - p) >= SEP for p in pts)
    for reg, (x0, x1) in enumerate(BANDS):
        for _ in range(200000):
            c = np.array([rng.uniform(x0, x1), rng.uniform(150, W - 150)])
            if 80 <= dist_to_net(c, nodes, edges)[0] <= 300: break
        else:
            raise RuntimeError("sem centro de cluster")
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
    base = json.load(open(HERE / "rede_c27.json"))
    nodes = np.array([[n["x"], n["y"]] for n in base["road"]["nodes"]])
    edges = [(e["start_node"], e["end_node"]) for e in base["road"]["edges"]]
    depot = base["meta"]["depot_node"]
    lines = ["scenario,seed,n_points,n_cluster,dist_min,dist_median,dist_max,above_400,above_500,above_600,above_800,distribution,sha256"]
    for k in range(1, 34):
        seed = 3100 + k
        pts, tags = gen_points(seed, nodes, edges)
        name = f"cros_c{k:02d}"
        d = {"workspace": base["workspace"], "road": base["road"],
             "waypoints": [{"id": i, "x": float(x), "y": float(y)} for i, (x, y) in enumerate(pts)],
             "meta": {"scenario": "complex_c27_organica_suave", "instance": k, "seed": seed, "depot_node": int(depot),
                      "is_tree": False, "distribution": "mixed_3clusters_uniform", "generator_version": "complex-1"}}
        p = Path(out) / f"{name}.json"; p.write_text(json.dumps(d, indent=2))
        dd = dist_to_net(pts, nodes, edges)
        h = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
        nc = sum(t.startswith("cluster") for t in tags)
        lines.append(f"{name},{seed},{len(pts)},{nc},{dd.min():.1f},{np.median(dd):.1f},{dd.max():.1f},{int((dd>400).sum())},{int((dd>500).sum())},{int((dd>600).sum())},{int((dd>800).sum())},mixed_3clusters_uniform,{h}")
    (Path(out) / "manifest.csv").write_text("\n".join(lines) + "\n")
    print(len(lines) - 1, "instancias")


if __name__ == "__main__":
    main()
