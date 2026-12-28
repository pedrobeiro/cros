#!/usr/bin/env python3
"""Gera os 33 cenarios finais do artigo CROS (layout R3).

Mapa 1500x1500. Rua principal diagonal (sup. esq. -> inf. dir., um apex) + ramo do meio ao canto sup. direito.
+ 26 uniformes, todos entre DMIN e DMAX da rede viaria. Deposito = no 0 (ponta oeste).
Uso: python gerar.py   (determinístico por semente)
"""
import json, math
from pathlib import Path
import numpy as np

OUT = Path(__file__).resolve().parent  # --out muda o destino
W = 1500.0
DMIN, DMAX = 25.0, 380.0
MARGEM = 10.0         # distancia minima dos pontos a borda do mapa (so visual)
N_CLUSTER, N_CLUSTERS, N_TOTAL = 8, 3, 50
SIGMA = 75.0          # espalhamento dos clusters
SEP = 20.0            # separacao minima entre pontos


def bezier(p0, p1, p2, n):
    t = np.linspace(0, 1, n)[:, None]
    return (1 - t) ** 2 * p0 + 2 * (1 - t) * t * p1 + t ** 2 * p2


def make_road(cfg):
    """Rua principal diagonal (canto superior esquerdo -> inferior direito) com um unico apex
    (Bezier quadratica) + ramo curvo saindo da rua em direcao ao canto superior direito."""
    p0, p2 = np.array(cfg["start"], float), np.array(cfg["end"], float)
    mid = (p0 + p2) / 2
    d = p2 - p0
    normal = np.array([-d[1], d[0]]) / np.linalg.norm(d)
    main = bezier(p0, mid + normal * cfg["bend"], p2, 31)
    j = int(round(cfg["junc"] * (len(main) - 1)))
    q0, q2 = main[j], np.array(cfg["bend_end"], float)
    dq = q2 - q0
    nq = np.array([-dq[1], dq[0]]) / np.linalg.norm(dq)
    branch = bezier(q0, (q0 + q2) / 2 + nq * cfg["bbend"], q2, 24)[1:]
    nodes = [tuple(p) for p in main] + [tuple(p) for p in branch]
    n_m = len(main)
    edges = [(i, i + 1) for i in range(n_m - 1)]
    edges.append((j, n_m))
    edges += [(n_m + k, n_m + k + 1) for k in range(len(branch) - 1)]
    nodes = np.array(nodes)
    assert nodes.min() >= -1e-6 and nodes.max() <= W + 1e-6, 'rua fora do mapa'
    return nodes, edges, j, n_m


def dist_to_net(P, nodes, edges):
    P = np.atleast_2d(P)
    best = np.full(len(P), np.inf)
    for a, b in edges:
        A, B = nodes[a], nodes[b]
        AB = B - A
        t = np.clip(((P - A) @ AB) / (AB @ AB), 0, 1)
        proj = A + t[:, None] * AB
        best = np.minimum(best, np.linalg.norm(P - proj, axis=1))
    return best


def _side(p, poly):
    d = np.linalg.norm(poly - p, axis=1)
    k = min(int(np.argmin(d)), len(poly) - 2)
    v = poly[k + 1] - poly[k]
    return v[0] * (p[1] - poly[k][1]) - v[1] * (p[0] - poly[k][0])


def region(P, nodes, edges, j, n_m):
    """0 = lado inferior esquerdo da rua principal; 1 = lado superior, a esquerda do ramo;
    2 = lado superior, a direita do ramo."""
    p = np.asarray(P)
    main, branch = nodes[:n_m], np.vstack([nodes[j], nodes[n_m:]])
    if _side(p, main) <= 0:
        return 0
    return 1 if _side(p, branch) > 0 else 2


def gen_points(seed, nodes, edges, j, n_h):  # n_h = n_m
    rng = np.random.default_rng(seed)
    ok = lambda q: DMIN <= dist_to_net(q, nodes, edges)[0] <= DMAX and MARGEM <= q[0] <= W - MARGEM and MARGEM <= q[1] <= W - MARGEM
    pts, tags = [], []

    def free(q):
        return all(np.linalg.norm(q - np.array(p)) >= SEP for p in pts)

    # clusters: um em cada regiao
    for reg in range(N_CLUSTERS):
        for _ in range(20000):
            c = rng.uniform(0, W, 2)
            dc = dist_to_net(c, nodes, edges)[0]
            if 120 <= dc <= DMAX - 40 and region(c, nodes, edges, j, n_h) == reg:
                break
        else:
            raise RuntimeError(f"sem centro de cluster na regiao {reg}")
        got = 0
        while got < N_CLUSTER:
            q = c + rng.normal(0, SIGMA, 2)
            if ok(q) and free(q):
                pts.append(tuple(q)); tags.append(f"cluster{reg}"); got += 1
    while len(pts) < N_TOTAL:
        q = rng.uniform(0, W, 2)
        if ok(q) and free(q):
            pts.append(tuple(q)); tags.append("uniform")
    return np.array(pts), tags


LAYOUTS = {
    # start/end: pontas da rua principal; bend: flecha do arco (apex unico); junc: fracao do ramo;
    # bend_end: fim do ramo; bbend: curvatura do ramo. Todas as pontas ficam na BORDA do mapa.
    "R3": dict(start=(0, 1200), end=(1500, 300), bend=-200, junc=0.55, bend_end=(1500, 1300), bbend=-80),
}
# Layout escolhido: R3 (rua principal diagonal, um apex; ramo do meio ate a borda direita).


def save(name, nodes, edges, pts):
    d = {
        "workspace": {"x_min": 0.0, "x_max": W, "y_min": 0.0, "y_max": W},
        "road": {
            "nodes": [{"id": i, "x": float(x), "y": float(y)} for i, (x, y) in enumerate(nodes)],
            "edges": [{"id": i, "start_node": a, "end_node": b} for i, (a, b) in enumerate(edges)],
        },
        "waypoints": [{"id": i, "x": float(x), "y": float(y)} for i, (x, y) in enumerate(pts)],
    }
    (OUT / f"{name}.json").write_text(json.dumps(d, indent=2))


def plot(name, nodes, edges, pts, tags, ax=None, title=None):
    import matplotlib; matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    own = ax is None
    if own:
        fig, ax = plt.subplots(figsize=(5, 5))
    g = np.linspace(0, W, 200)
    X, Y = np.meshgrid(g, g)
    D = dist_to_net(np.stack([X.ravel(), Y.ravel()], 1), nodes, edges).reshape(X.shape)
    ax.contourf(X, Y, D, levels=[0, DMAX], colors=["#dce9f7"])
    for a, b in edges:
        ax.plot([nodes[a][0], nodes[b][0]], [nodes[a][1], nodes[b][1]], color="#333", lw=2.2)
    col = {"uniform": "#777", "cluster0": "#d1495b", "cluster1": "#2e86ab", "cluster2": "#e8a33d"}
    for t in col:
        m = [i for i, x in enumerate(tags) if x == t]
        ax.scatter(pts[m, 0], pts[m, 1], s=14, c=col[t], zorder=3)
    ax.scatter(*nodes[0], marker="s", s=60, c="k", zorder=4)
    ax.set_xlim(0, W); ax.set_ylim(0, W); ax.set_aspect("equal")
    ax.set_title(title or name, fontsize=9)
    ax.tick_params(labelsize=6)
    if own:
        fig.tight_layout(); fig.savefig(OUT / f"{name}.png", dpi=110); plt.close(fig)


def main():
    """33 cenarios finais: layout R3, 50 pontos, sementes 1..33 -> cros_s01.json ... + manifest.csv."""
    global N_TOTAL
    import argparse, hashlib
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=N_TOTAL)
    ap.add_argument("--seeds", type=int, default=33)
    ap.add_argument("--out", default=None, help="pasta de saida (padrao: data/scenarios/cros na raiz do repo, ou a pasta do script se fora do repo)")
    ap.add_argument("--png", action="store_true", help="gera PNG de cada cenario (opcional)")
    a = ap.parse_args()
    N_TOTAL = a.n
    global OUT
    if a.out:
        OUT = Path(a.out)
    elif OUT.name == "scripts":
        OUT = OUT.parent / "data" / "scenarios" / "cros"
    OUT.mkdir(parents=True, exist_ok=True)
    nodes, edges, j, n_m = make_road(LAYOUTS["R3"])
    lines = ["scenario,seed,n_points,n_cluster,dist_min,dist_median,dist_max,above_400,above_500,above_600,above_800,distribution,sha256"]
    for k in range(1, a.seeds + 1):
        seed = 3000 + k
        pts, tags = gen_points(seed, nodes, edges, j, n_m)
        name = f"cros_s{k:02d}"
        save(name, nodes, edges, pts)
        if a.png:
            plot(name, nodes, edges, pts, tags)
        d = dist_to_net(pts, nodes, edges)
        h = hashlib.sha256((OUT / f"{name}.json").read_bytes()).hexdigest()[:16]
        nc = sum(t.startswith("cluster") for t in tags)
        lines.append(f"{name},{seed},{len(pts)},{nc},{d.min():.1f},{np.median(d):.1f},{d.max():.1f},{int((d > 400).sum())},{int((d > 500).sum())},{int((d > 600).sum())},{int((d > 800).sum())},mixed_3clusters_uniform,{h}")
    (OUT / "manifest.csv").write_text("\n".join(lines) + "\n")
    print("\n".join(lines[:4]), "...", len(lines) - 1, "cenarios")


if __name__ == "__main__":
    main()
