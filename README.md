# Roteamento UGV/UAV com restrição de comunicação (CROS 2027)

Código, cenários e execuções salvas da campanha de testes.

Para entender o método, leia [COMO_FUNCIONA.md](COMO_FUNCIONA.md).

## Requisitos

- [uv](https://docs.astral.sh/uv/) e Python 3.11 ou superior
- Gurobi 13.0.3 com licença completa

## Instalação e testes unitários

```bash
uv sync
uv run pytest -q      # cerca de 4 min
```

## Rodar a campanha

```bash
./campanha.sh simple                       # ou: reta, complex
TL=200 ./campanha.sh complex saidas/c200   # outro limite de tempo e pasta
```

| Variável | Padrão | Significado |
|---|---|---|
| `TL` | 100 | limite de tempo do Gurobi por execução (s) |
| `THREADS` | 16 | threads do Gurobi |
| `PADRAO` | todos | filtro de cenários, ex.: `PADRAO=cros_s01.json` |

A saída vai para `saidas/<cenario>/`, se nenhuma pasta for informada.

Cada cenário tem 33 instâncias e 429 execuções (com `TL=100`, várias horas):

| Método | Execuções | Descrição |
|---|---|---|
| `unconstrained` | 33 | sem restrição de comunicação |
| `direct` | 132 | deslocamento direto, um UAV por vez |
| `proposed` | 132 | método proposto |
| `filtered_direct` | 132 | modo direto sobre os voos do `proposed` |

Os métodos com restrição usam Rcom = 400, 500, 600 e 800.

**Pausar e retomar:** `echo PAUSE > controle/CONTROLE` pausa; `RUN` continua;
`STOP_AFTER` para após a execução atual; `STOP_NOW` para imediatamente.
Rodar o mesmo comando de novo retoma de onde parou.

## Estrutura

```
src/             pacotes tcc_routing (rotas) e tcc_task_allocation (MILP)
scripts/         runner da campanha e scripts usados pelos testes
tests/           testes unitários
cenarios/        instâncias (JSON) de cada cenário
data/scenarios/  cenários usados pelos testes
runs/            execuções já salvas
params.yaml      parâmetros do planejador
```

| Cenário | Instâncias | Arquivos |
|---|---|---|
| `simple` | `cenarios/simple` | `cros_s*.json` |
| `reta` | `cenarios/reta` | `cros_r*.json` |
| `complex` | `cenarios/complex` | `cros_k*.json` |

`cenarios/complex_descartado` é uma rede candidata que não foi adotada.

## Execuções salvas

| Pasta em `runs/` | Conteúdo | Limite |
|---|---|---|
| `simple/cros_runs` | unconstrained, direct, proposed | 100 s |
| `simple/cros_runs_fd_simple` | filtered_direct | 100 s |
| `reta/cros_runs_reta` | unconstrained, direct, proposed | 100 s |
| `complex/cros_runs_c11` | unconstrained, direct, proposed | 100 s |
| `complex/cros_runs_fd_complex` | filtered_direct | 100 s |
| `complex/cros_runs_200b_complex` | proposed, unconstrained e 3 filtered_direct | 200 s |
| `complex/cros_runs_200_complex` | direct, proposed, filtered_direct (ver nota) | 200 s |
| `complex_descartado/cros_runs_complex` | rede não adotada | 100 s |

**Nota:** em `cros_runs_200_complex`, o `proposed` rodou sem `--ugv-path-check`.
Para 200 s, use o `proposed` de `cros_runs_200b_complex` e o `direct` de
`cros_runs_200_complex`. No `filtered_direct`, valem as 3 execuções refeitas em
`200b` (voos que mudaram) e, para as demais, as de `200_complex`.

Outras pastas em `runs/` são testes complementares.

Cada pasta tem um `results.csv` (uma linha por execução) e uma subpasta por
execução, com as rotas (`routing/`) e o escalonamento (`allocation/`).
Principais colunas: `scenario`, `method`, `Rcom`, `status`, `feasible`,
`makespan`, `lower_bound`, `gap`, `runtime_s`.
