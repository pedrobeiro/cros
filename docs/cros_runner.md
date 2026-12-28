# Runner da campanha CROS

`scripts/run_cros_campaign.py` roda unconstrained (bloco 1, 33), direct (bloco 2, 132) e proposed (bloco 3, 132).
Saida: `data/cros_runs/results.csv` (esquema em CONTRATOS 5), `data/cros_runs/<run_id>/` (rotas, alocacao, `posthoc.json`, `spec.json`, `row.json`) e `campaign_meta.json` (commit e parametros).

Notas:
- Cada execucao e um subprocesso com timeout duro de `time_limit + 60 s`; falha vira `ERROR` (reexecutada na retomada; os demais status sao finais).
- Retomada (padrao): pula `run_id` final; linha truncada no fim do CSV e descartada.
- `unconstrained`: linha com Rcom vazio; `max_dist/frac_above_R/violating_flights` usam `--posthoc-radius` (600); todos os R (400,500,600,800) ficam em `<run_id>/posthoc.json`.
- `direct`: `comm.mode: direct` (so deslocamento direto, um UAV por vez). `comm.mode` padrao `hybrid`.
- Pontos de ligacao: `proposed` passa `comm_filter=Rcom` a `run_single_experiment` quando a A2 o implementar; sem isso o worker devolve ERROR (use `--allow-no-filter` so em teste). `--encoding legacy|linear` repassa `comm.encoding` (A10).
- Deposito: `--depot-node 16` (conferido: grau 3 em cada cenario).
- Controle: le `cros/instrucoes/CONTROLE` entre execucoes (PAUSE espera RUN). `--panel` atualiza o painel a cada 10 execucoes.

## Dry-run
    export PYTHONPATH=$(pwd)/src
    .venv/bin/python scripts/run_cros_campaign.py --scenarios data/scenarios/cros --dry-run

## Campanha (16 threads, nada pesado em paralelo, sem taskset)
    export PYTHONPATH=$(pwd)/src
    nohup .venv/bin/python scripts/run_cros_campaign.py --scenarios data/scenarios/cros \
      --out data/cros_runs --threads 16 --time-limit 100 --panel > campanha.log 2>&1 &
    # tmux alternativo: tmux new -s cros '...mesmo comando...'
Retomar: repetir o mesmo comando. Blocos: `--only-block 1|2|3`.

## Smoke (Threads=2)
    .venv/bin/python scripts/run_cros_campaign.py --scenarios <dir com 2 cenarios> --radii 600 \
      --time-limit 10 --threads 2 --out /tmp/smoke --allow-no-filter

## Pausa, parada e retomada (cros/pausa)
`cros/instrucoes/CONTROLE` (uma palavra; consultado a cada ~2 s, inclusive durante uma execucao):

| Palavra | Efeito |
|---|---|
| `RUN` | segue (e sai da pausa sozinho) |
| `PAUSE_AFTER` (ou `PAUSE`) | termina a execucao em curso e espera |
| `PAUSE_NOW` | mata o grupo de processos da execucao em curso, NAO grava em `results.csv`, registra em `<out>/interrompidas.csv` (`run_id,decorrido_s,timestamp,motivo`) e espera; com `RUN` a execucao recomeca do zero |
| `STOP_AFTER` / `STOP_NOW` | como acima, mas o processo sai com codigo 0 (estado `parado`) |

- Estado vivo: `cros/instrucoes/campanha_estado.json` (`--state`), atomico, a cada ~2 s e a cada mudanca. Chaves: estado (rodando|pausado|parado|concluido), run_id (vazio sem execucao), method, scenario, Rcom, inicio_epoch, tempo_limite_s (100+5), decorrido_s, restante_s, feitas, total, restante_total_est_s (restantes x 105 s menos o decorrido), atualizado_epoch, pid, bloco, controle.
- SIGINT/SIGTERM/SIGHUP: mata a execucao em curso, registra em `interrompidas.csv`, estado `parado`, sai com 128+sinal. Uma segunda campanha e recusada se `pid` do estado estiver vivo.
- Queda abrupta (kill -9, falta de energia): as linhas ja tem fsync; o worker morre junto com o runner (PDEATHSIG); basta repetir o mesmo comando (`--resume`), que refaz so a execucao em curso.
- Uma execucao cancelada recomeca do ZERO: o Gurobi nao retoma otimizacao parcial, entao o tempo ja gasto nela e perdido. Rode uma unica invocacao (sem laco de `--only-block`): STOP_* sai com 0 e um laco de blocos seguiria para o proximo.
- Testes sem Gurobi: `--fake-worker-seconds N` (worker falso que dorme N s).
