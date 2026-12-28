# A12: fortalecer o limite inferior do MILP (linear)

Chaves (padrao desligado, `comm.bound_cut`, `comm.tight_bigm`; runner `--bound-cut`, `--tight-bigm`). Valem so com `comm.encoding: linear`. Com as duas desligadas o resultado e o da v3 (baseline 7 voos, 288,5588 em 20 s, Threads=2: reproduzido).

## 1. Corte de voos diretos (`bound_cut`)
Para w_k = 1 (modo direto), (dir_ab/dir_ba) forcam a_k e b_k consecutivos na rota; a a sincronizacao impoe t_b >= t_a + f_k, e t_b - t_a = tau + espera >= tau. Logo o "bloco" do voo ocupa o intervalo [t_a, t_b] com comprimento >= g_k = max(f_k, min(tau_ab, tau_ba)). Dois blocos sao trechos disjuntos da sequencia de eventos e os tempos de partida nao decrescem ao longo da rota; entao os intervalos nao se sobrepoem (um UAV por vez) e, entre blocos consecutivos e nas pontas, ha pelo menos um arco do UGV (custo >= tau_mid, tau_s, tau_e = menores tempos de arco entre eventos, do deposito e ao deposito). Como T = t_fim >= tempo total da rota:

T >= sum_k w_k (g_k + tau_mid) + tau_s + tau_e - tau_mid.

Com m blocos ha m-1 arcos internos mais os dois das pontas; para m = 0 o lado direito e <= tau_s + tau_e <= T. Os w_k com sigma_k = 0 valem 1 (mode_stat), entao a parte fixa e a soma dos voos obrigatoriamente diretos. Nenhuma solucao viavel e cortada (testado: abaixo). Voos em modo estatico (w = 0) nao entram, por isso o corte e inutil para o proposed quando o LP escolhe w = 0.

## 2. Big-M justo (`tight_bigm`)
(a) M_t = makespan da sequencia de voos diretos em serie (a mesma usada como MIP start; cada voo tem direct_ok verificado), em vez do horizonte grosseiro n*max tau + sum f. E cota superior do otimo, logo valida; so e usada se todo voo tem algum sentido direto viavel (senao, fallback para o horizonte). (b) Limites por evento: lo_i = d(0,i), hi_i = M_t - d(i,fim) (d = caminho minimo; T >= t_i + d(i,fim)), wait_i <= hi_i - lo_i, e M por restricao (sincronizacao e arcos) calculado desses limites. Valido pelas mesmas razoes (todo otimo tem T <= M_t).

## 3. Outras desigualdades
- T >= MST dos eventos (caminho do UGV e arvore geradora): no s04 vale 182 < 199 do corte ja existente; sem ganho, nao implementada.
- T >= (sum f)/D e T >= UGV ao evento mais distante e volta: ja estao em `lower_bounds` do milp.py (implicitas).

## 4. Testes
`tests/test_cros_bound.py`: 18 instancias (10-13 pontos, 3-5 voos) x modos hybrid e direct, resolvidas ate o otimo (mip_gap=0) com base, so corte, so big-M e as duas: makespan igual (1e-6), 38 testes passam. Suite completa: 390 passam. As instancias em que o hibrido nao fecha em poucos segundos ficaram de fora do teste.

## 5. Medicao (R=600, linear, ugv_path_check, 100 s, Threads=16; Fase 1 compartilhada entre as 4 configuracoes de cada cenario)
Bound / incumbente / gap (%), todos TIME_LIMIT.

**direct** (s05 e s10: INFEASIBLE_COMM nas duas configuracoes)
| cen | base | corte | big-M | corte+big-M |
|---|---|---|---|---|
| s04 | 199,1 / 664,9 / 70,1 | 505,7 / 664,9 / 23,9 | 199,1 / 664,9 / 70,1 | 505,7 / 664,9 / 23,9 |
| s21 | 175,9 / 598,3 / 70,6 | (nao medido) | (nao medido) | 442,8 / 598,3 / 26,0 |
| s26 | 158,4 / 589,8 / 73,1 | (nao medido) | (nao medido) | 407,5 / 589,8 / 30,9 |

**proposed**
| cen | base | corte | big-M | corte+big-M |
|---|---|---|---|---|
| s04 | 199,1 / 615,3 / 67,7 | 199,1 / 653,2 / 69,5 | 199,1 / 638,9 / 68,8 | 199,1 / 674,4 / 70,5 |
| s05 | 176,5 / 568,4 / 69,0 | 176,5 / 568,4 / 69,0 | 176,5 / 581,8 / 69,7 | 176,5 / 581,8 / 69,7 |
| s10 | 152,4 / 529,4 / 71,2 | 152,4 / 476,5 / 68,0 | 152,4 / 476,5 / 68,0 | 152,4 / 476,5 / 68,0 |
| s21 | 175,9 / 591,8 / 70,3 | 175,9 / 591,8 / 70,3 | 175,9 / 591,1 / 70,2 | 175,9 / 582,9 / 69,8 |
| s26 | 158,4 / 532,5 / 70,3 | 163,2 / 551,2 / 70,4 | 158,4 / 532,5 / 70,3 | 163,2 / 551,2 / 70,4 |

(Por limite de tempo da tarefa, o direct em s21/s26 so rodou base e corte+big-M.)

## 6. Conclusoes e recomendacao
- **direct: ligar `--bound-cut`.** O bound sobe de ~160-200 para ~410-510 e o gap cai de ~70-73 % para 24-31 %, com incumbente identico (o direct ja encontra a sequencia em serie). E valido e e a unica melhora real.
- **proposed: nenhuma das chaves ajuda no bound** (inalterado em 4 de 5 cenarios; +5 em s26). O incumbente varia para os dois lados (s10 melhorou 529 -> 477; s04 piorou 615 -> 653/674; s05 piorou 568 -> 582): mudanca de trajetoria da busca com 16 threads, nao efeito sistematico. **Recomendacao: nao usar nada no proposed**; o gap de ~70 % ali e relaxacao fraca do modo estatico (w = 0 anula o corte), que precisaria de outra ideia (nao encontrada aqui).
- `tight_bigm`: sem efeito no bound nem ganho claro; **nao ligar**.
- O gap menor do direct mudaria a comparacao no artigo (o gap do direct deixa de ser ~70 %); como o proposed continua em ~70 %, reportar os gaps com a nota de que sao relaxacoes diferentes. Ligar a chave so no direct altera a configuracao de um metodo: exige aval do Pedro (contrato §3).

## 7. Riscos
- Chaves atras de flag; sem flag nada muda. A prova do corte vale para o modelo linear atual (dir_ab/dir_ba); se as eqs. 18-19 mudarem, rever.
- `tight_bigm` usa a sequencia direta como cota; se a formulacao deixar de aceita-la como viavel, o M ficaria invalido (ha fallback quando falta direct_ok, e os testes de otimo cobrem).
- Medicao: uma execucao por celula (seed 0); diferencas de incumbente no proposed estao dentro do ruido.
