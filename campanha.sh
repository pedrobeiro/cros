#!/usr/bin/env bash
# Roda/retoma a campanha de um cenario (--resume pula o que ja foi feito).
# Uso: ./campanha.sh simple|reta|complex [pasta_saida]
# Variaveis: TL=100 (segundos por execucao)  THREADS=16
# Pausar/parar: echo PAUSE|STOP_AFTER|STOP_NOW > controle/CONTROLE
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
C=${1:?uso: ./campanha.sh simple|reta|complex [pasta_saida]}
case "$C" in
  simple) PAT='cros_s*.json' ;;
  reta) PAT='cros_r*.json' ;;
  complex) PAT='cros_k*.json' ;;
  *) echo "cenario invalido: $C"; exit 1 ;;
esac
PAT=${PADRAO:-$PAT}
OUT=$(realpath -m "${2:-saidas/$C}")
export PYTHONPATH="$PWD/src"
echo RUN > controle/CONTROLE
roda() {
  uv run python scripts/run_cros_campaign.py --scenarios "cenarios/$C" --pattern "$PAT" \
    --depot-node auto --depot-degree any --out "$OUT" --threads "${THREADS:-16}" \
    --time-limit "${TL:-100}" --mip-gap 0.01 --gurobi-seed 0 --encoding linear \
    --bound-cut --tight-bigm --resume "$@"
  if grep -q STOP controle/CONTROLE; then exit 0; fi
}
roda --ugv-path-check --methods unconstrained
roda --ugv-path-check --methods direct
roda --ugv-path-check --methods proposed
roda --methods filtered_direct --fd-source "$OUT"
