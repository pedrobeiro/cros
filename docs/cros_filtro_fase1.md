# Filtro de comunicação na Fase 1

Código: `src/tcc_routing/comm_filter.py`. Chave: `routing.comm_filter` (padrão `false`), usa `comm.radius`. Com a chave desligada o roteamento é idêntico ao baseline.

## Algoritmo
Entrada: cenário, R = R_com, L, vA, vG. Margem numérica 1e-6, a mesma de `comm.py`.

1. **Alcance.** Para cada ponto p e cada aresta da estrada, a interseção do segmento com o disco de raio R centrado em p é um intervalo do parâmetro t (equação do 2º grau). B(p,R) ∩ S é a união desses intervalos. Ponto com conjunto vazio é **inalcançável** e é descartado antes do roteamento (convenção `dropped_points` de `sweep.py`); o cenário efetivo devolvido não o contém.
2. **Pares proibidos.** (p, q) é proibido como transição consecutiva se B(p,R) ∩ B(q,R) ∩ S = ∅ (intervalos de p e q disjuntos em toda aresta). Implementação: `NextVar(p).RemoveValue(q)` no OR-Tools. Escolhido em vez de custo infinito porque poda o domínio sem distorcer o custo (a escala inteira da matriz e a função objetivo ficam intactas); com nenhum par proibido o modelo é o original.
3. **Validação do voo.** Para cada voo, com a e b as projeções do primeiro e do último ponto, o voo é aceito se (i) região estática: a e b estão a ≤ R de todos os vértices do voo, ou (ii) deslocamento direto: o UGV vai de a a b (ou de b a a) pelo menor caminho na estrada e o máximo exato de |UAV(t) − UGV(t)| ≤ R. São as mesmas condições de `comm.build_comm_plan` (`static_valid`, `direct_ok`).
4. **Reparo.** Voo recusado é dividido no maior prefixo válido, repetidamente. Voo de um ponto alcançável é sempre válido (a = b = projeção, distância ≤ R). Termina em, no máximo, |voo| passos. Registra-se `routes_repaired`.

Saída: mesmo `RoutingResult`; `prepare_allocation_input` continua funcionando. As estatísticas (`FilterStats`: pontos descartados, pares proibidos, voos reparados) vão em `experiment["comm_filter"]`.

## Complexidade
Passos 1–2: O(N²·E) com N pontos e E arestas (vetorizado). Passo 3: Dijkstra por ponto, O(N·(V+E)log V), uma vez; cada teste de voo é O(m²) para m pontos do voo (memorizado). O custo extra medido é desprezível frente aos 5 s do OR-Tools.

## O que garante
- Todo voo entregue passa nas pré-verificações de `comm.py` (nenhum `INFEASIBLE_COMM` por voo isolado), exceto os pontos descartados.
- Com R grande (nada excluído) o resultado é igual ao baseline.

## O que não garante
- É conservador: "par compatível" é só condição necessária; a validação do passo 3 usa o caminho mais curto do UGV entre a e b e o lançamento em a ou b, como `comm.py`. Um escalonamento não coberto por esses dois modos (região estática ou deslocamento direto) não é considerado.
- Viabilidade por voo não implica viabilidade global: a Fase 2 ainda pode falhar por D, tempo ou ordem de eventos.
- Não é ótimo: a divisão gulosa (maior prefixo) pode aumentar o número de voos e a distância total; os pares proibidos podem piorar a solução da Fase 1.
- Pontos descartados não são atendidos (reportar `dropped_points`/`served_points`).

## Medição (33 cenários CROS, GLS 2 s, L=1400, vA=vG=15; teste, não vale como resultado final)
| R_com | voos base → filtro | voos do baseline com enlace impossível | voos reparados | pontos descartados | `INFEASIBLE_COMM` após filtro |
|---|---|---|---|---|---|
| 400 | 284 → 344 | 62 | 56 | 0 | 0 |
| 500 | 284 → 299 | 15 | 15 | 0 | 0 |
| 600 | 284 → 291 | 7 | 7 | 0 | 0 |
| 800 | 284 → 284 | 0 | 0 | 0 | 0 |
