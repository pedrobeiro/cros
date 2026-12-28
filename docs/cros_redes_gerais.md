# Redes viarias arbitrarias (cenario Complex) - auditoria e mudancas

Base: tag `cros-run-v4`. Branch `cros/complex` (worktree `pfc-wt/cros-complex`).

## O que assume arvore / 1 juncao / indices fixos (auditoria)
| Ponto | Onde (arquivo:linha na v4) | Situacao |
|---|---|---|
| LB1 = 2|H|/vG (Steiner) so vale em arvore; com ciclo pode SUPERESTIMAR | `cros/analise_real/bound_posthoc.py` (steiner_time, v4:~28-45); o artigo, Sec. IV-C | **Corrigido**: `tcc_task_allocation/bounds.py`; ciclo -> `cycle_fallback_mst` (valido) ou `off_cycle`; colunas `network_is_tree`, `lb_mode` no CSV do bound |
| Deposito fixo = no 16 e grau exatamente 3 | `scripts/run_cros_campaign.py` FROZEN:36, `depot_check`:136-147, `--depot-node` default 16, worker:227 | **Corrigido**: `--depot-node auto` le `meta.depot_node` de cada JSON; `--depot-degree any` |
| So `cros_s*.json` | `find_scenarios`:127-133 | **Corrigido**: `--pattern` |
| Evento ancorado em 2+ arestas (cruzamento sem no, T sem no) aborta a execucao | `tcc_task_allocation/travel.py:223` (`ambiguous or missing road attachment`) | Detectado antes: `tcc_routing/network_check.py` (preflight; erro se cruzamento sem no, aresta duplicada/zero, waypoint fora da componente do deposito) |
| Rede conexa so entre eventos; componentes extras permitidas | `travel.py` build_travel_data | OK (aviso no preflight) |
| Caminho mais curto unico (arvore) vs. varios caminhos (ciclo) | `travel.py:_dijkstra`, `ugv_paths`; `comm.py:143-145,305,337`; `comm_filter.py:150-185` | OK e **conservador** em ciclo: o UGV usa sempre o caminho minimo; um arco i->j cujo caminho minimo sai de C_k e marcado "bad" mesmo que exista outro caminho dentro de C_k (valido, so pessimista). Mesma regra no MILP, no filtro (A11) e no pos-hoc/replay, portanto consistentes |
| Regiao C_k intersecao rede (nao precisa ser conexa) | `comm.py:build_comm_plan` (checa evento e caminho a caminho, nao assume conexidade) ; `comm_filter.py:reach_intervals` (uniao de intervalos por aresta) | OK em qualquer grafo |
| Nº de nos/arestas/pontos/indices | `big = n` (n = 2F+2 eventos) `comm.py:372,438`; Fase 1 `routing.py:208` (deposito 0 = no fantasma do OR-Tools, nao o no 16) | OK; sem 50/16/17 fixos no codigo (so em FROZEN) |
| Cortes A12 (`bound_cut`, `tight_bigm`) | `milp.py:211-240`, `_direct_sequence_makespan` | Validos em qualquer grafo (usam tau = caminho minimo) |
| Bounds triviais do MILP (deposito->evento->deposito etc.) | `milp.py:568-592` | Validos em qualquer grafo |
| Avaliacao a posteriori, validador de cronograma | `comm.py:check_schedule`, `schedule_validation.py` | Genericos (replay por `ugv_paths`) |
| Tempo de Fase 1/preflight com ~190 arestas | `comm_filter.py` (50 x E) | Desprezivel |

## Bound combinatorio por tipo de rede
- Arvore: `C1 = 2*Steiner/vG` (identico a v4; verificado nos 297 resultados da v4: diferenca zero).
- Ciclo, `--cycle-lb fallback` (padrao): `C1 = max(MST do fecho metrico dos eventos, 2*max d(x0,e))/vG` (todo passeio fechado do UGV tem pelo menos esse comprimento). A parcela de espera `sum max(0, f_k - tau_ab)` continua valida (UGV segue o caminho minimo).
- Ciclo, `--cycle-lb off`: sem bound combinatorio (`LB* = bound do Gurobi`).
- CSV `bound_posthoc.csv`: colunas `network_is_tree` (0/1) e `lb_mode` (`steiner_tree` | `cycle_fallback_mst` | `off_cycle`). Ao citar LB2 no artigo para o Complex com ciclo, dizer que e o bound de fallback.

## results.csv
Colunas novas no fim: `depot_node, net_nodes, net_edges, net_is_tree` (as demais iguais ao CONTRATOS §5).

## Uso
`python scripts/run_cros_campaign.py --scenarios DIR --pattern 'cros_*.json' --depot-node auto --depot-degree any --check-only` (so verifica).
Campanha: `cros/instrucoes/retomar_complex.sh`.
