#!/bin/bash
# Headless AgriColMap demo: register UGV soybean rows onto the UAV soybean map from a
# perturbed initial guess (random direction, fixed magnitude; seeded by time like upstream),
# then compare every result with the ground-truth affine transform (docker/evaluate.py).
# Env: ROWS   (default "3 4 5")
#      NOISE  (scale%  transl-cm  yaw-deg*10; default "10 100 50" = README example:
#              10% scale, 1 m translation, 5 deg heading)
#      TRIALS (registrations per row, default 3)
# Prints per-run errors, the success rate under the paper's criterion
# (e_t <= 0.05 m, e_R <= 0.1 rad, e_s <= 2.5 %) and the repo's compute_errors.m criterion,
# and "[demo] RESULT: PASS" when every run produced a result and >= 50% pass the paper criterion.
set -u
cd /agricolmap
ROWS=${ROWS:-"3 4 5"}
NOISE=${NOISE:-"10 100 50"}
TRIALS=${TRIALS:-3}

/agricolmap/docker/fetch_data.sh || { echo "[demo] RESULT: FAIL (no data)"; exit 1; }
mkdir -p params/output/results params/output/dense_optical_flow
rm -f params/output/results/*.txt

missing=0; files_all=()
for r in $ROWS; do
  mov=20180524-mavic-ugv-soybean-eschikon-row$r
  for k in $(seq 1 $TRIALS); do
    id="demo${k}"
    echo "[demo] ===== row $r trial $k: registration_node row$r noise '$NOISE' ====="
    t0=$(date +%s)
    ./bin/registration_node_headless docker/params/aligner_soybean_params_row${r}_headless.yaml $NOISE $id 2>&1 \
      | sed -u 's/\x1b\[[0-9;]*m//g' \
      | grep -E 'Correctly Imported|Translational Noise|Yaw Rotational|Scale Noise|Total correspondences|Time Elapsed|too few|rror|Final Translation' 
    t1=$(date +%s)
    res=$(ls params/output/results/${mov}_AffineGroundTruth_${id}_*.txt 2>/dev/null | head -1)
    if [ -z "$res" ]; then echo "[demo] row $r trial $k: NO RESULT FILE"; missing=$((missing+1)); continue; fi
    echo "[demo] row $r trial $k: registration took $((t1-t0)) s"
    files_all+=("$res")
    python3 docker/evaluate.py params/output/${mov}_AffineGroundTruth.txt "$res" | grep -v 'success'
    sleep 1   # upstream seeds rand() with time(NULL)
  done
done
echo "[demo] ===== summary (noise '$NOISE') ====="
for r in $ROWS; do
  mov=20180524-mavic-ugv-soybean-eschikon-row$r
  fs=$(ls params/output/results/${mov}_AffineGroundTruth_demo*.txt 2>/dev/null)
  [ -z "$fs" ] && continue
  python3 docker/evaluate.py params/output/${mov}_AffineGroundTruth.txt $fs | tail -1 | sed "s/^\[eval\]/[demo] row $r:/"
done
total=$((${#files_all[@]}+missing))
paper_ok=$(for f in "${files_all[@]}"; do r=$(echo $f | sed 's/.*row\([0-9]\).*/\1/'); python3 docker/evaluate.py params/output/20180524-mavic-ugv-soybean-eschikon-row${r}_AffineGroundTruth.txt $f >/dev/null && echo ok; done | wc -l)
echo "[demo] paper-criterion success: $paper_ok/$total runs ($missing without result)"
if [ $missing -eq 0 ] && [ $((paper_ok*2)) -ge $total ] && [ $total -gt 0 ]; then echo "[demo] RESULT: PASS"; exit 0
else echo "[demo] RESULT: FAIL"; exit 1; fi
