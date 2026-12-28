# Verificação V1h — cenário reta (cros_r01..r33)
Script independente (python -I, sem Gurobi). Resultado global: PASS (8/8).

1. PASS: 33 arquivos, 50 waypoints, ids 0..49, sem duplicatas, coordenadas em [11,1488] (dentro de [10,1490]).
2. PASS: 17 nós (x=93,75·i, y=750), 16 arestas, conexo, depot_node=8 (x=750), workspace 1500x1500.
3. PASS: distância à rua 25,1–379,3 (nenhum >400); separação mínima 20,05 m.
4. PASS: lados representados em todas (acima 23–35, abaixo 15–27 pts; média 29,1/20,9). Clusters (3x8, 1ª parte da lista): desvio por eixo médio 67 (min 40, max 103; truncagem e n=8 reduzem σ=75, coerente). Centros: 1 acima-esq, 1 acima-centro, 1 abaixo-dir em todas as 33 (|dy| médio 188).
   Observação: a estrutura de clusters é fixa (mesmas 3 regiões/lados); lado "acima" sempre majoritário (~58%).
5. PASS: seeds 1..33, 33 instâncias distintas, zero pontos idênticos entre pares.
6. PASS: sha256 do manifest bate com os 33 arquivos; gerar.py (rodado em diretório temporário) reproduz os 33 JSON + manifest.csv + rede_reta.json byte a byte.
7. PASS: mesmas chaves de cros_c01 (workspace, road{nodes,edges}, waypoints{id,x,y}, meta com as mesmas 7 chaves). `run_cros_campaign.py --pattern "cros_r*.json" --depot-node auto --depot-degree any --check-only`: "redes: 33 cenarios; arvores 33, com ciclo 0".
8. Comparação com Simple (cros_s*, n=33, distância à rede recalculada ponto-segmento):
   - dist. média à rede: Simple 195,6 vs reta 192,5 m
   - % >200 m: Simple 48,4% vs reta 46,0%
   - pontos por lado: não se aplica ao Simple (rede em malha, sem "lados"); reta: 29,1 acima / 20,9 abaixo.
   Distribuições comparáveis (dist máx 380,0 vs 379,3).

Problemas: nenhum bloqueante. Notas: clusters sempre nas mesmas 3 regiões; assimetria acima/abaixo (clusters 2 acima, 1 abaixo); rede é árvore (LB2 vale; depot grau 2 exige --depot-degree any).
