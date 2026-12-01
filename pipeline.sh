#!/bin/sh
# 学習の全工程（ビルドマシン用。w64devkit の sh で実行）: 見え方 A と B それぞれ
#   BC 用データ → 学習 → DAgger を ITERS 回 → 評価
# 使い方: sh pipeline.sh [ITERS] [PROCS] [MODES]
set -e
ITERS=${1:-3}
P=${2:-20}
MODES=${3:-"A B"}
PY=${PY:-python}
g++ -O2 -march=native -std=c++17 -Icpp tools/walk_tool.cpp -o build/walk_tool.exe
./build/walk_tool.exe texts model/texts.tsv
mkdir -p data out
log() { echo "[$(date +%H:%M:%S)] $*"; }
for M in $MODES; do
  if [ $M = A ]; then H=64; W=64; else H=64; W=128; fi
  if [ ! -f model/p${M}0.bin ]; then
    log "$M: BC data"
    i=0; while [ $i -lt $P ]; do ./build/walk_tool.exe gen data/city.txt $M data/${M}0_$i 30 $((100 + i)) > out/gen${M}0_$i.log & i=$((i + 1)); done; wait
    cat out/gen${M}0_*.log | awk '{s += $2; f += $6} END {print "samples", s, "left the road", f}'
    log "$M: BC train"
    "$PY" python/train.py model/p${M}0.bin model/texts.tsv $H $W data/${M}0_* --epochs 15 --lr 2e-3 > out/train${M}0.log 2>&1
    tail -2 out/train${M}0.log
  fi
  k=1
  while [ $k -le $ITERS ]; do
    if [ ! -f model/p$M$k.bin ]; then
      prev=model/p$M$((k - 1)).bin
      log "$M: DAgger $k"
      i=0; while [ $i -lt $P ]; do ./build/walk_tool.exe gen data/city.txt $M data/${M}${k}_$i 15 $((1000 * k + i)) $prev 0.8 > out/gen$M${k}_$i.log & i=$((i + 1)); done; wait
      cat out/gen$M${k}_*.log | awk '{s += $2; f += $6} END {print "samples", s, "left the road", f}'
      "$PY" python/train.py model/p$M$k.bin model/texts.tsv $H $W data/${M}[0-9]*_* --epochs 6 --lr 1e-3 --init $prev > out/train$M$k.log 2>&1
      tail -2 out/train$M$k.log
    fi
    k=$((k + 1))
  done
  last=model/p$M$ITERS.bin
  log "$M: eval $last"
  ./build/walk_tool.exe eval data/city.txt $M $last 30 train > out/eval${M}_train.txt &
  ./build/walk_tool.exe eval data/city.txt $M $last 30 test > out/eval${M}_test.txt &
  ./build/walk_tool.exe eval data/city.txt $M $last 30 hard > out/eval${M}_hard.txt &
  wait
  for s in train test hard; do echo "== $M $s"; cat out/eval${M}_$s.txt; done
done
./build/walk_tool.exe eval data/city.txt A expert 30 train > out/eval_expert.txt
echo "== expert"; cat out/eval_expert.txt
log "done"
