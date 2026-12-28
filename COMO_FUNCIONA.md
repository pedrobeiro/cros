# Como funciona

Um veículo terrestre (UGV) anda pela rede viária e leva D drones (UAVs), que
visitam pontos fora da estrada. O objetivo é minimizar o tempo total da missão
(makespan). Com restrição de comunicação, cada UAV em voo precisa ficar a no
máximo `Rcom` do UGV.

## Fluxo

```
cenário JSON (estrada + pontos)
  └─ Fase 1: monta os voos (OR-Tools)        src/tcc_routing/
       └─ Fase 2: agenda UGV e UAVs (Gurobi) src/tcc_task_allocation/
            └─ results.csv + rotas e cronograma por execução
```

Quem encadeia tudo é `scripts/run_cros_campaign.py`, na função `worker()`.
**Comece a leitura por ela.**

## Hipóteses

- Velocidades constantes e voos em linha reta entre pontos.
- Cada voo sai de um ponto da estrada e volta a um ponto da estrada, com
  comprimento até `L` (alcance).
- Lançamento, recuperação e troca de bateria são instantâneos.
- O UGV segue sempre o menor caminho pela estrada.
- Um UAV que chega antes do UGV espera pousado; pousado, não há restrição de
  comunicação.

Parâmetros da campanha: `L`=1400, `D`=4, velocidades 15 (UGV e UAV),
`Rcom` = 400, 500, 600, 800.

## Fase 1: voos

Um roteamento de veículos com limite de distância (`routing.py`): cobre todos os
pontos com voos de comprimento até `L`, minimizando a distância total. O custo
de sair ou voltar é a distância do ponto até a estrada (`cost_matrix.py`).
Busca: *guided local search*, 5 s.

No método proposto há um **filtro de comunicação** (`comm_filter.py`):

1. descarta pontos a mais de `Rcom` de toda a estrada;
2. proíbe visitar em sequência dois pontos que nenhum trecho da estrada cobre
   ao mesmo tempo;
3. divide os voos que não passam em nenhum dos dois modos abaixo.

## Fase 2: cronograma (MILP)

Cada voo `k` gera dois eventos, suas extremidades `a` e `b`. O UGV passa por
todos os eventos uma vez, saindo do depósito e voltando a ele. Código:
`milp.py`, função `solve_allocation`.

| Variável no código | Significado |
|---|---|
| `x[i,j]` | o UGV vai do evento i direto ao j |
| `z[k]` | sentido do voo: 1 lança em `a`, recupera em `b` |
| `departure[i]`, `wait[i]` | instante de saída e espera no evento |
| `order[i]` | posição do evento na rota |
| `onboard[i]` | drones a bordo depois do evento |

Objetivo: minimizar `departure[fim]`. Restrições:

- cada evento tem um antecessor e um sucessor;
- se `x[i,j]`: `departure[j] = departure[i] + tempo_UGV(i,j) + wait[j]`;
- a recuperação vem depois do lançamento e espera a duração do voo;
- o número de drones a bordo fica entre 0 e `D`.

Os tempos de estrada entre eventos vêm de Dijkstra (`travel.py`). A campanha usa
a versão linear (big-M), com um corte e um big-M mais justo para fortalecer o
limite inferior.

## Restrição de comunicação (`comm.py`)

Cada voo precisa usar um de dois modos, escolhido por `w[k]`:

- **Região estática (`w=0`).** `C_k` é o conjunto de posições a até `Rcom` de
  todo o trajeto do voo. Vale se `a` e `b` estão em `C_k`. Durante o voo o UGV
  pode atender outros eventos, sem sair de `C_k`.
- **Deslocamento direto (`w=1`).** O UGV vai do lançamento à recuperação sem
  paradas. Vale se a distância UAV–UGV, calculada ao longo do tempo, nunca passa
  de `Rcom`.

- `build_comm_plan` calcula, para cada voo, quais modos são possíveis.
- `add_comm_constraints_linear` acrescenta as restrições ao MILP.
- `check_schedule` reconfere a solução; se violar o raio, a execução dá erro.

A regra é conservadora: um cronograma que só respeitasse o raio de outra forma
não é considerado.

## Métodos comparados

| Método | Fase 1 | Fase 2 |
|---|---|---|
| `unconstrained` | sem filtro | sem comunicação (referência) |
| `direct` | sem filtro | só deslocamento direto (um UAV por vez) |
| `proposed` | **com filtro** | região estática ou direto |
| `filtered_direct` | voos do `proposed` | só deslocamento direto |

O `filtered_direct` separa o efeito das duas partes: com os mesmos voos, a
diferença para o `proposed` vem só da Fase 2.

## Como ler o resultado

| `status` | Significado |
|---|---|
| `OPTIMAL` | resolvido dentro do gap de 1% |
| `TIME_LIMIT` | parou no tempo limite; vale a melhor solução, se houver |
| `INFEASIBLE_COMM` | algum voo não cabe em nenhum dos dois modos |
| `ERROR` | falha; é repetida na retomada |

Confira sempre a coluna `feasible`. `makespan` é o tempo da missão, `gap` mostra
quão longe o limite inferior está da solução, `served_points` e
`dropped_points` contam os pontos atendidos e descartados.

## Onde está cada coisa

| Arquivo | Conteúdo |
|---|---|
| `src/tcc_routing/io.py`, `models.py`, `geometry.py` | cenários e geometria |
| `src/tcc_routing/network_check.py` | validação da rede antes de rodar |
| `src/tcc_task_allocation/preparation.py` | liga a Fase 1 à Fase 2 |
| `src/tcc_task_allocation/schedule.py`, `schedule_validation.py` | cronograma e validação |
| `src/tcc_task_allocation/replay.py` | posição de UGV e UAVs em cada instante |
| `src/tcc_task_allocation/bounds.py` | limite inferior combinatório |

`docs/` tem notas de desenvolvimento mais detalhadas. Elas registram o momento
em que foram escritas: caminhos, recomendações e medições podem estar
desatualizados. Para a configuração da campanha, vale `campanha.sh`. Os scripts
de estatística e figuras do artigo não estão neste repositório.
