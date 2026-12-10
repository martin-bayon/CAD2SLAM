#!/bin/bash
# Headless CAD2SLAM demo: for each environment in $ENVS run cad2slam_demo
# (graph build + optimisation + Experiment 1 P2P + Experiment 3 timing) and
# print [demo] RESULT: PASS|FAIL.
#   ENVS  space-separated list from: demo diag eiii-0 eiii-3 mic   (default: demo)
#   RUNS  number of stored start/goal runs per environment, or "all" (default: 2)
#   GRAPH ours (default: the graph optimised in this container) | bundled (authors' optimized graph)
#   OUT   output folder (default /out)
set -o pipefail
source /home/martin/workspace/devel/setup.bash
ENVS=${ENVS:-demo}; RUNS=${RUNS:-2}; OUT=${OUT:-/out}; GRAPH=${GRAPH:-ours}
mkdir -p "$OUT"
cd /home/martin/workspace/src/cad2slam/config
export LD_PRELOAD=/opt/cad2slam_demo/libcv_gui_stub.so
status=0
for e in $ENVS; do
  echo "[demo] ===== environment $e (runs=$RUNS, graph=$GRAPH) ====="
  # mic: stored Experiment-1 endpoints only fit a 1500x1500 resize (mic.conf says 1200); MIC_RESIZE=upstream keeps 1200
  unset CAD2SLAM_RESIZE
  if [ "$e" = mic ] && [ "${MIC_RESIZE:-1500}" != upstream ]; then export CAD2SLAM_RESIZE=${MIC_RESIZE:-1500}; fi
  /opt/cad2slam_demo/cad2slam_demo "$e.conf" "$RUNS" "$OUT" "$GRAPH" 2> "$OUT/$e.stderr.log" | tee "$OUT/$e.summary.txt"
  rc=$?
  if [ $rc -ne 0 ] || ! grep -q "DONE env=$e" "$OUT/$e.summary.txt"; then
    echo "[demo] environment $e FAILED (rc=$rc), last stderr lines:"; tail -5 "$OUT/$e.stderr.log"; status=1; continue
  fi
  # sanity: at threshold 0.1 m the mean P2P must be finite and below the threshold
  v=$(grep "SUMMARY env=$e .*threshold=0.1000" "$OUT/$e.summary.txt" | sed 's/.*P2P_mean=\([^ ]*\).*/\1/')
  if [ -z "$v" ] || ! awk -v v="$v" 'BEGIN{exit !(v>0 && v<0.1)}'; then
    echo "[demo] environment $e: unexpected P2P at 0.1 m threshold ($v)"; status=1
  fi
  # sanity: when rebuilding the graph, it must reproduce the authors' optimized graph
  d=$(grep "optimized vs bundled" "$OUT/$e.summary.txt" | sed 's/.*max |dt| = \([^ ]*\) m.*/\1/')
  if [ -z "$d" ] || ! awk -v d="$d" 'BEGIN{exit !(d<0.01)}'; then
    echo "[demo] environment $e: optimized graph differs from the bundled one (max |dt|=$d)"; status=1
  fi
done
echo "[demo] summaries:"; grep -h "SUMMARY\|SKIPPED\|runs evaluated\|anchors:\|overridden\|optimized vs bundled\|experiment 3" "$OUT"/*.summary.txt
if [ $status -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $status
