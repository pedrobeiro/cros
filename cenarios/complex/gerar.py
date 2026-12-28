#!/usr/bin/env python3
"""33 instancias do cenario Complex (rede c11_assimetrica, arvore, depot_node da c11) -> cros_k01..k33.json + manifest.csv + previa.png.
Mesmo gen_points de cenarios_candidatos/gerar_candidatos.py (esquema do T-C em cenarios_teste_redes/gerar.py); sementes 1..33.
50 waypoints: 3 clusters de 8 (sigma 75) + 26 uniformes; dist 25-380; sep>=20; margem 10. Deterministico."""
import json, hashlib, importlib.util
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
CAND = HERE.parent / "cenarios_candidatos"
spec = importlib.util.spec_from_file_location("gc", CAND / "gerar_candidatos.py")
gc = importlib.util.module_from_spec(spec); spec.loader.exec_module(gc)
base = json.load(open(CAND / "c11_assimetrica" / "cros_c11.json"))
nodes = np.array([[n["x"], n["y"]] for n in base["road"]["nodes"]])
edges = [(e["start_node"], e["end_node"]) for e in base["road"]["edges"]]
lines = ["scenario,seed,n_points,dist_min,dist_median,dist_max,above_400,above_500,above_600,above_800,sha256"]
allp = []
for k in range(1, 34):
    pts, tags = gc.gen_points(k, nodes, edges)
    dd = gc.dist_to_net(pts, nodes, edges)
    d = {"workspace": base["workspace"], "road": base["road"],
         "waypoints": [{"id": i, "x": float(x), "y": float(y)} for i, (x, y) in enumerate(pts)],
         "meta": {**base["meta"], "scenario": "complex_c11_assimetrica", "seed": k, "instance": k, "generator_version": "complex-c11-1"}}
    p = HERE / f"cros_k{k:02d}.json"; p.write_text(json.dumps(d, indent=2))
    h = hashlib.sha256(p.read_bytes()).hexdigest()[:16]
    lines.append(f"cros_k{k:02d},{k},{len(pts)},{dd.min():.1f},{np.median(dd):.1f},{dd.max():.1f},{int((dd>400).sum())},{int((dd>500).sum())},{int((dd>600).sum())},{int((dd>800).sum())},{h}")
    allp.append(pts)
(HERE / "manifest.csv").write_text("\n".join(lines) + "\n")
try:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6, 6))
    for a, b in edges: ax.plot(*zip(nodes[a], nodes[b]), "k-", lw=1.5)
    P = allp[0]; ax.scatter(P[:, 0], P[:, 1], s=14, c="C1")
    dn = nodes[base["meta"]["depot_node"]]; ax.plot(*dn, "r^", ms=10)
    ax.set_aspect("equal"); ax.set_title("c11 assimetrica, k01 (50 waypoints)"); fig.savefig(HERE / "previa.png", dpi=110)
except Exception as e: print("sem PNG:", e)
print(len(lines) - 1, "instancias")
