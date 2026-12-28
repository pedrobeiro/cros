# Formulação linear da comunicação (A10): legacy x linear

Chave: `comm.encoding: legacy | linear` (padrão `legacy`; sem a chave nada muda). `comm.mode: direct` com `linear` fixa w_k = 1 (hook para a A3).

## Recomendação: usar `legacy` na campanha
Tempo 20 s, Threads=2 (regra de teste; 100 s não foi usado), sem filtro da A2, gap 1 %. Dados: `docs/cros_milp_linear_bench.csv`. Todos TIME_LIMIT (gaps 0,6 a 0,75 nos dois), `violating = 0` sempre. R=500 inviável (INFEASIBLE_COMM) em s02 e s03; R=600 também em s03. Menor makespan:

| cenário | R | legacy | linear | melhor |
|---|---|---|---|---|
| s02 | 600 | 609,2 | 601,7 | linear |
| s02 | 800 | 626,3 | 706,8 | legacy |
| s03 | 800 | 470,8 | 553,4 | legacy |
| s04 | 500 | 655,9 | 704,4 | legacy |
| s04 | 600 | 747,0 | 717,1 | linear |
| s04 | 800 | 659,0 | 683,2 | legacy |

Linear é melhor em 2 de 6 casos comparáveis e não é "não pior" em ≥ 2 de 3 cenários (s03 pior; s04 pior em 2 de 3). Com 20 s o resultado é limitado por tempo (ruído); a diferença é consistente com a relaxação mais fraca do big-M. Nas instâncias pequenas resolvidas até o ótimo (`tests/test_comm_linear.py`, 14 sementes, mip_gap 0) o ótimo do linear é ≤ o do legacy e sem violação. Regra do contrato: `legacy`.

## Equivalência
Testes: 14 instâncias de 7-10 pontos, 3-4 voos: makespan linear ≤ legacy; igual quando o modo é forçado pelos dados (σ_k = 0 em todos os voos); `check_schedule` sem violação; `mode=direct` nunca melhor que o modo livre. Suíte inteira: 260 passam.

## Conferência das equações (root.tex, 16-23)
Sem erro de sinal ou índice (verificadas as 4 combinações z, w, η, x). Observações para o texto (A7):
1. u_i no código é `order` ∈ {0..n-1}, n = 2F+2 (inclui as cópias do depósito); o big-M usado é n, não 2F (2F só vale para u ∈ {1..2F}). Qualquer valor ≥ 2F-1 serve.
2. A_k^out deve incluir arcos que tocam eventos fora de C_k (não só caminhos que saem de C_k com extremos dentro). Implementado assim (`FlightComm.out_arcs`).
3. Se σ_k = 0 então w_k = 1 por (mode_stat), e as eqs. 20-23 são vazias para esse voo (o código nem cria η).
4. Arcos do depósito não entram em A_k^out (ocorrem antes do primeiro lançamento / depois da última recuperação).
5. Com w_k = 1, (dir_ab/dir_ba) obrigam x consecutivo; outro voo pode estar no ar durante o deslocamento, coberto pelas eqs. desse outro voo.

## M_t (pedido do A7)
O texto usa M_t = makespan de uma solução inicial viável. No código, com `encoding=linear` as restrições de indicador do Gurobi (tempo do arco, sincronização, frota, ordem) viram big-M (`milp.py`, flag `big_m`): M_t = `horizon` (ub de `departure`/`wait`). Com comunicação o makespan sequencial pode violar o enlace e deixa de ser cota válida; `horizon` = n·max τ + Σ f_k + 1 (cota conservadora, bem maior que o makespan inicial). Logo M_t do código é uma cota válida, não o makespan de uma solução inicial (não há solução inicial viável com enlace garantida). Frota usa big-M D+2 e a ordem usa n. O texto deve dizer "M_t is a valid upper bound on the makespan". Isso (big-M mais frouxo) é uma das causas prováveis do desempenho pior.

## Mapeamento equação → código
`src/tcc_task_allocation/comm.py::add_comm_constraints_linear`: σ_k=`fc.static_valid`, δ±=`fc.direct_ok[True/False]`, A_k^out=`fc.out_arcs` (calculado em `build_comm_plan`), u=`order`.

| Eq. | Nome | Trecho |
|---|---|---|
| mode_stat | 1-w ≤ σ | `mode_stat[k]` |
| mode_dir | w ≤ δ⁺z+δ⁻(1-z) | `mode_dir[k]` |
| dir_ab / dir_ba | x_ab ≥ w+z-1; x_ba ≥ w-z | `dir_ab[k]`, `dir_ba[k]` |
| stat_ab1, stat_ab2 | z=1 | 1ª e 2ª restrições do laço de `out_arcs` |
| stat_ba1, stat_ba2 | z=0 | 3ª e 4ª restrições do laço |
| (modo direct) | w=1 | `force_direct[k]` |
| tempo, sync, ordem, frota (eqs. 8-15) | big-M | `milp.py`, ramos `if big_m:` |

Reprodução: `PYTHONPATH=src .venv/bin/python scripts/bench_milp_linear.py cros_s02,cros_s03,cros_s04 20 docs/cros_milp_linear_bench.csv`.
