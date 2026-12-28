"""Verificacao pre-campanha de um cenario em rede viaria arbitraria.

Trabalha direto sobre o JSON (sem Gurobi/OR-Tools). Confere o que o codigo
da Fase 1/Fase 2 supoe de qualquer rede (nao so da rede R3):

* nos referenciados existem; sem aresta de comprimento zero ou duplicada;
* nenhum cruzamento de arestas sem no compartilhado (``travel._build_graph``
  recusa um evento ancorado em mais de uma aresta);
* cada waypoint tem projecao unica na rede (no ou interior de uma aresta) e
  ela esta na mesma componente conexa do deposito;
* o deposito existe e fica numa aresta/no da rede;
* informa: nos, arestas, componentes, ciclos, ``is_tree`` e grau do deposito.

``is_tree`` aqui significa: a componente do deposito tem |E| = |V| - 1 (e a
rede toda e conexa nos nos usados). So o limite inferior LB2 depende disso
(ver ``tcc_task_allocation.bounds``).
"""
from math import hypot

from tcc_routing.geometry import closest_point_on_segment

TOL = 1e-6


def _components(nodes, edges):
    parent = {n: n for n in nodes}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a, b in edges:
        parent[find(a)] = find(b)
    return {n: find(n) for n in nodes}


def _orient(p, q, r):
    return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])


def _segments_cross(a, b, c, d):
    """Cruzamento ou toque que NAO e um extremo comum (ja tratado fora)."""
    o1, o2 = _orient(a, b, c), _orient(a, b, d)
    o3, o4 = _orient(c, d, a), _orient(c, d, b)
    if o1 * o2 < -TOL and o3 * o4 < -TOL:
        return True  # cruzamento proprio
    # toque: um extremo de um segmento cai no interior do outro
    for p, (s, e) in ((c, (a, b)), (d, (a, b)), (a, (c, d)), (b, (c, d))):
        q = closest_point_on_segment(p, s, e)
        if hypot(p[0] - q[0], p[1] - q[1]) <= TOL and \
                hypot(p[0] - s[0], p[1] - s[1]) > TOL and \
                hypot(p[0] - e[0], p[1] - e[1]) > TOL:
            return True
    return False


def check_network(data, depot_node=None):
    """``data``: dict do JSON do cenario. Retorna (info, erros, avisos)."""
    errors, warnings = [], []
    nodes = {int(n["id"]): (float(n["x"]), float(n["y"]))
             for n in data["road"]["nodes"]}
    edges = [(int(e["start_node"]), int(e["end_node"]))
             for e in data["road"]["edges"]]
    deg = {n: 0 for n in nodes}
    seen = set()
    for a, b in edges:
        if a not in nodes or b not in nodes:
            errors.append(f"aresta ({a},{b}) com no inexistente")
            continue
        if nodes[a] == nodes[b]:
            errors.append(f"aresta ({a},{b}) com comprimento zero")
        key = frozenset((a, b))
        if key in seen:
            errors.append(f"aresta duplicada ({a},{b})")
        seen.add(key)
        deg[a] += 1
        deg[b] += 1
    if errors:
        return {}, errors, warnings

    comp = _components(nodes, edges)
    used = {comp[n] for n, d in deg.items() if d > 0}
    n_used = sum(1 for n, d in deg.items() if d > 0)
    # cruzamentos sem no (O(E^2); E ~ 200)
    for i in range(len(edges)):
        a, b = edges[i]
        for j in range(i + 1, len(edges)):
            c, d = edges[j]
            if len({a, b, c, d}) < 4:
                continue  # compartilham no: topologia explicita
            if _segments_cross(nodes[a], nodes[b], nodes[c], nodes[d]):
                errors.append(
                    f"arestas {edges[i]} e {edges[j]} se cruzam sem no "
                    "compartilhado (dividir no cruzamento)")
    info = dict(
        n_nodes=n_used, n_edges=len(edges), n_components=len(used),
        cycles=len(edges) - n_used + len(used),
        is_tree=len(used) == 1 and len(edges) == n_used - 1,
        depot_node=depot_node,
        depot_degree=deg.get(depot_node) if depot_node is not None else None)
    if len(used) > 1:
        warnings.append(f"rede com {len(used)} componentes conexas")

    if depot_node is not None:
        if depot_node not in nodes:
            errors.append(f"deposito: no {depot_node} inexistente")
        elif deg[depot_node] == 0:
            errors.append(f"deposito: no {depot_node} isolado (grau 0)")

    segs = [(nodes[a], nodes[b], a) for a, b in edges]
    dcomp = comp.get(depot_node) if depot_node in nodes else None
    for w in data.get("waypoints", []):
        p = (float(w["x"]), float(w["y"]))
        best = None
        for s, e, a in segs:
            q = closest_point_on_segment(p, s, e)
            d = hypot(p[0] - q[0], p[1] - q[1])
            best = (d, a, q, s, e) if best is None or d < best[0] else best
        d, a, q, s, e = best
        ties = [1 for s2, e2, _ in segs
                if abs(hypot(p[0] - (qq := closest_point_on_segment(
                    p, s2, e2))[0], p[1] - qq[1]) - d) <= 1e-9
                and hypot(qq[0] - q[0], qq[1] - q[1]) > 1e-6]
        if ties:
            warnings.append(f"waypoint {w['id']}: projecoes empatadas")
        if dcomp is not None and comp[a] != dcomp:
            errors.append(
                f"waypoint {w['id']}: projecao fora da componente do deposito")
    return info, errors, warnings
