"""Limite inferior combinatorio (LB1/LB2 do artigo) para redes arbitrarias.

``LB1 = 2|H|/vG`` (H = menor subarvore que liga deposito e eventos) so vale se
a rede e uma arvore: com ciclo, o UGV pode percorrer um circuito de comprimento
menor que 2|H|. Para redes com ciclo ha dois modos (flag ``cycle_lb``):

* ``fallback`` (padrao): bound valido em qualquer grafo. Um passeio fechado do
  UGV por todos os eventos tem comprimento >= MST do fecho metrico dos eventos
  (retirando um salto sobra um caminho geradora) e >= 2 * max_i d(x0, e_i).
  ``C1 = max(MST, 2 max d) / vG``.
* ``off``: sem bound combinatorio; so o do solver (``C1 = C2 = None``).

A parcela de espera dos voos diretos, ``sum_k max(0, f_k - tau_ab)``, vale em
qualquer grafo (no MILP o UGV viaja a_k -> b_k pelo caminho minimo tau_ab).

``mode`` devolvido (gravar no CSV): ``steiner_tree`` | ``cycle_fallback_mst``
| ``off_cycle``.
"""
from tcc_task_allocation.travel import _build_graph

MODES = ("fallback", "off")


def steiner_length(road, events):
    """(comprimento da subarvore minima que liga os eventos, e_arvore).

    ``e_arvore``: a componente conexa dos eventos e uma arvore (|E|=|V|-1);
    componentes sem evento sao ignoradas. Se os eventos estiverem em mais de
    uma componente, devolve ``(0.0, False)`` (nao ha bound valido aqui).
    """
    g, _ = _build_graph(road, events)
    term = {("event", e.event_id) for e in events}
    start = next(iter(term))
    seen, stack = {start}, [start]
    while stack:
        u = stack.pop()
        for v in g[u]:
            if v not in seen:
                seen.add(v)
                stack.append(v)
    if not term <= seen:
        return 0.0, False
    adj = {u: dict(g[u]) for u in seen}
    is_tree = sum(len(a) for a in adj.values()) // 2 == len(adj) - 1
    changed = True
    while changed:  # poda folhas que nao sao eventos
        changed = False
        for u in list(adj):
            if u not in term and len(adj[u]) <= 1:
                for v in adj[u]:
                    del adj[v][u]
                del adj[u]
                changed = True
    return sum(w for a in adj.values() for w in a.values()) / 2, is_tree


def metric_mst_length(dist, idx):
    """Prim no fecho metrico (matriz ``dist``) sobre os indices ``idx``."""
    idx = list(idx)
    best = {i: dist[idx[0]][i] for i in idx[1:]}
    total = 0.0
    while best:
        j = min(best, key=best.get)
        total += best.pop(j)
        for i in best:
            best[i] = min(best[i], dist[j][i])
    return total


def combinatorial_bound(data, travel, cycle_lb="fallback"):
    """Retorna ``(C1_segundos | None, mode, is_tree)``.

    ``travel``: ``TravelData`` (eventos e distancias minimas). C1 e o termo
    de percurso; some a ele as esperas diretas para obter C2.
    """
    if cycle_lb not in MODES:
        raise ValueError(f"cycle_lb deve ser um de {MODES}")
    vg = data.mission.ugv_speed
    length, is_tree = steiner_length(data.scenario.road, travel.events)
    if is_tree:
        return 2 * length / vg, "steiner_tree", True
    if cycle_lb == "off":
        return None, "off_cycle", False
    n = len(travel.events)
    d = travel.ugv_distances
    mst = metric_mst_length(d, range(n))
    far = max(max(d[0][i], d[i][0]) for i in range(n))
    return max(mst, 2 * far) / vg, "cycle_fallback_mst", False
