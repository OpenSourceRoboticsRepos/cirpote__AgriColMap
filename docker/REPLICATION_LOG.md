---
venue: RAL
year: 2019
repo: cirpote__AgriColMap
url: https://github.com/cirpote/AgriColMap
commit: 3aa9c1d
paper: "AgriColMap: Aerial-Ground Collaborative 3D Mapping for Precision Farming"
languages: C++, MATLAB (evaluation scripts only)
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/fetch_data.sh, docker/evaluate.py, docker/registration_node_headless.cpp, docker/params/aligner_soybean_params_row{3,4,5}_headless.yaml
base_image: ubuntu:18.04
gpu_required: "no"
data: downloaded Soybean dataset (Soybean-AgriColMap.tar.xz from Google Drive, 203 MB; UAV map + UGV rows 3/4/5 + offsets)
demo: registers UGV soybean rows 3/4/5 onto the UAV map from a perturbed initial guess (10% scale, 1 m, 5 deg; 3 trials per row) and compares each result with the ground-truth affine transform
run_command: docker build --progress=plain -t osrr/cirpote__agricolmap:demo . && docker run --rm --name osrr_agricolmap osrr/cirpote__agricolmap:demo
result: partial
result_detail: "Soybean, noise 10%/1 m/5 deg, 9 registrations (32-73 s each): rows 4 and 5 6/6 within the paper criterion (e_t 0.012-0.038 m, e_R 0.9-4.9 deg, e_s 0.3-2.2 %); row 3 0/3 (e_t 0.02-0.03 m, but residual in-plane yaw 5.6-6.5 deg); RESULT: PASS (6/9); paper reports almost 100% success up to 25% scale error"
fixes: opencv_contrib xfeatures2d (DAISY) missing in Ubuntu 18.04 packages -> OpenCV 3.4.16+contrib from source; empty srrg_core submodule -> cloned at pinned commit 5c6ae0b; registration_node blocks in PCL viewer and cv::imshow -> headless node copy + yaml copies with show_dpf_correspondences false; params/output/results dirs created; Google Drive confirm URL for the dataset; evaluation ported from compute_errors.m with yaw-noise compensation sign corrected
image_size: 1.96 GB
build_minutes: 10
work_minutes: 50
date: "2026-12-05"
---

## Summary

AgriColMap builds and runs headless in an Ubuntu 18.04 image with PCL 1.8.1 and a source-built OpenCV 3.4.16 + contrib. The default container downloads the 203 MB Soybean dataset from the README's Google Drive link. It runs the paper's registration pipeline (ExG grid maps, CPM dense flow with DAISY, CPD affine, final refinement) on UGV rows 3, 4 and 5 against the UAV map, using the README's example noise (10% scale, 1 m translation, 5 deg heading), 3 trials per row. Each result is compared with the ground-truth affine transform shipped in `params/output/` using the paper's success criterion (e_t <= 0.05 m, e_R <= 0.1 rad, e_s <= 2.5 %).

Rows 4 and 5 succeed in all 6 trials, with translation errors of 1-4 cm and scale errors of 0.3-2.2 %. These are close to the paper's Table III (soybean, 10% scale: about 0.04 m / 0.05 deg / 2.0 %; our 3D rotation error is larger because of the z column, see notes). Row 3 fails in all 3 trials. Its translation error is still only 2-3 cm, but an in-plane rotation residual about the size of the injected yaw noise remains. The paper claims almost 100% success at this noise level, so the result is logged as partial.

## Repository

- C++11 CMake project with no ROS. `src/node/registration_node.cpp` is the entry point. The repo vendors CPM (dense matching), cpd (Coherent Point Drift) and Go-ICP, and has the srrg_core git submodule (only `kd_tree.hpp` is used).
- The README requires OpenCV > 3.2 "with extra modules" (`cv::xfeatures2d::DAISY`) and PCL >= 1.7 (or a custom PCL 1.8.0 fork via `pcl_configure.sh`).
- `params/*.yaml` holds the per-row parameters, `params/output/*_AffineGroundTruth.txt` the ground truth, and `params/output/*.m` the MATLAB evaluation (`compute_errors.m`: success-rate computation, row 5 hard-coded).
- Data paths are baked at configure time (`_package_path` = source dir): `maps/<dataset>/point_cloud.ply` + `offset.xyz`.

## Steps

1. Read the README, CMake files and the node/aligner sources. `registration_node` ends with `PCLVisualizer::spin` (it never returns), and `show_dpf_correspondences: true` in the yaml calls `cv::imshow` + `waitKey(0)`. Both block a headless run.
2. Dataset: the README Drive link returns a "virus scan warning" page. `https://drive.usercontent.google.com/download?id=1Bc1u1LZ8fGGhN1UyBvyJS-OGJt4XzMUS&export=download&confirm=t` gives the 203 MB tar.xz, which contains the UAV map, rows 3/4/5 and a large unused vegetation `.pcd`.
3. Wrote the `Dockerfile` (ubuntu:18.04, libpcl-dev 1.8.1, libopencv-contrib-dev). The srrg_core submodule is empty in the checkout, so it is cloned from gitlab at the pinned commit `5c6ae0b`. A headless copy of the node (same calls, no viewer) is appended to `src/node/CMakeLists.txt` inside the image only.
   - Build error: `CPM/CPM.cpp:4:10: fatal error: opencv2/xfeatures2d.hpp: No such file or directory`. Ubuntu's opencv-contrib 3.2 ships without xfeatures2d. Fix: build OpenCV 3.4.16 + opencv_contrib 3.4.16 from source with a reduced module list (about 4 min). After that, everything compiles with only warnings.
4. First run (row 3, `10 100 50`): about 30 s, a result file was written, and translation error was 0.022 m. My literal port of `compute_errors.m` reported a 15.7 deg angle error.
   - Diagnosis runs on row 3: zero noise gave 0.8 deg / 1.9 cm (success), scale + translation only also succeeded, and yaw only gave 0.29 deg in the literal port.
   - Row 4 with yaw-only noise of +5 and -5 deg: compensating the injected yaw with `Rz(-yn)` leaves 0.03-0.05 deg in-plane yaw error. `Rz(+yn)`, as in `compute_errors.m`, leaves about 2*yn. With combined scale + yaw noise, the scale must also be undone on the right (`A*diag(sn)`).
5. Wrote `docker/evaluate.py`:
   - It computes `C = A*diag(sn_x, sn_y, 1)*Rz(-yn)`, then e_t = ||t - t_gt||, e_R = the angle between the polar-decomposition rotations of C and G, and e_s = ||s./s_gt - 1|| in % (paper eq. 5-6 and the Sec. V criterion).
   - It also prints the in-plane yaw error and the literal `compute_errors.m` verdict.
6. `docker/run_demo.sh` runs rows x TRIALS, prints per-run errors and per-row success rates, and prints `[demo] RESULT: PASS` if every run produced a result and >= 50% meet the paper criterion. Full run: 9 registrations in about 9 min. The default path that downloads the dataset inside the container was also tested (row 4, 1 trial: e_t 0.005 m, e_R 0.37 deg, PASS).

## Result

```
[eval] ...row3..._demo1_0.100050_0.980726_5.124311.txt: noise(scale=0.100, transl=0.981 m, yaw=5.12 deg) -> e_t=0.0182 m  e_R=0.1849 rad (10.59 deg; in-plane yaw +5.62 deg)  e_s=1.46 %  -> paper-criterion FAIL
[eval] ...row3..._demo2_...: e_t=0.0341 m  e_R=0.2136 rad (12.24 deg; in-plane yaw +6.18 deg)  e_s=1.09 %  -> FAIL
[eval] ...row3..._demo3_...: e_t=0.0259 m  e_R=0.1524 rad (8.73 deg; in-plane yaw +6.46 deg)  e_s=0.65 %  -> FAIL
[eval] ...row4..._demo1_...: e_t=0.0233 m  e_R=0.0259 rad (1.48 deg; in-plane yaw +0.04 deg)  e_s=1.20 %  -> SUCCESS
[eval] ...row4..._demo2_...: e_t=0.0139 m  e_R=0.0860 rad (4.93 deg; in-plane yaw -0.05 deg)  e_s=0.54 %  -> SUCCESS
[eval] ...row4..._demo3_...: e_t=0.0136 m  e_R=0.0150 rad (0.86 deg; in-plane yaw +0.05 deg)  e_s=0.26 %  -> SUCCESS
[eval] ...row5..._demo1_...: e_t=0.0379 m  e_R=0.0689 rad (3.95 deg; in-plane yaw -0.55 deg)  e_s=2.20 %  -> SUCCESS
[eval] ...row5..._demo2_...: e_t=0.0123 m  e_R=0.0158 rad (0.91 deg; in-plane yaw -0.10 deg)  e_s=1.21 %  -> SUCCESS
[eval] ...row5..._demo3_...: e_t=0.0193 m  e_R=0.0202 rad (1.16 deg; in-plane yaw +0.16 deg)  e_s=1.05 %  -> SUCCESS
[demo] row 3: success 0/3 (paper criterion), 0/3 (literal compute_errors.m port)
[demo] row 4: success 3/3 (paper criterion), 3/3 (literal compute_errors.m port)
[demo] row 5: success 3/3 (paper criterion), 3/3 (literal compute_errors.m port)
[demo] paper-criterion success: 6/9 runs (0 without result)
[demo] RESULT: PASS
```

Registration time per run was 32-73 s on CPU, compared with the paper's Table V average of 79.8 s.

Paper comparison:

| | Success | Translation | Rotation | Scale |
|---|---|---|---|---|
| Paper (Fig. 4 / Tab. III), soybean, 10% scale | almost 100% | ~0.04 m | ~0.05 deg | ~2.0 % |
| Replication, rows 4/5 | 6/6 | 0.012-0.038 m | in-plane yaw 0.04-0.55 deg | 0.3-2.2 % |
| Replication, row 3 | 0/3 | 0.02-0.03 m | in-plane yaw 5.6-6.5 deg | 0.7-1.5 % |

The rows 4/5 in-plane yaw errors are comparable to the paper's rotation figures. Our full 3D e_R is 0.9-4.9 deg because the z column of the affine is poorly constrained (flat field).

## How to reproduce

```bash
git clone --recurse-submodules -b osrr-replication https://github.com/OpenSourceRoboticsRepos/cirpote__AgriColMap.git
cd cirpote__AgriColMap
docker build --progress=plain -t osrr/cirpote__agricolmap:demo .
docker run --rm --name osrr_agricolmap osrr/cirpote__agricolmap:demo            # downloads data, 3 rows x 3 trials (~10 min)
# reuse extracted data / keep result files, fewer runs:
docker run --rm --name osrr_agricolmap \
  -v /data/ecervera/replication_scratch/cirpote__AgriColMap/data/maps:/agricolmap/maps \
  -v /tmp/res:/agricolmap/params/output/results \
  -e ROWS="4" -e TRIALS=1 -e NOISE="10 100 50" osrr/cirpote__agricolmap:demo
```
Build log: `/data/ecervera/replication_scratch/cirpote__AgriColMap/build.log`. Demo log: `.../run_demo.log`. Result files: `.../results_final/`.

## Limitations / notes

- **Row 3 is unresolved.** It is consistently left with an in-plane rotation equal to roughly the injected yaw noise. Its zero-noise run succeeded (0.8 deg, 1.9 cm), and so did runs with scale + translation noise only. This could be a real failure of the noise recovery on row 3, or a different noise/rotation convention for that row. Row 3 is the only row whose `offset.xyz` has non-zero roll/pitch (45.86, -37.26), which the code ignores; only yaw is used. I could not tell these apart without the visualizer.
- **The evaluation is my own port.** Upstream `compute_errors.m` compensates yaw noise with `Rz(+yn)` and uses looser thresholds (0.2 rad, scale 2.5 absolute, 0.1 m). For rows 4/5 its verdicts agree with mine. Its angle is ~0.17 rad for every run because it includes the sign issue and the z-column shear. The paper's exact evaluation code for Fig. 4 is not in the repo, and Octave was not needed.
- **Runs are random.** Noise directions are seeded with `time(NULL)`, so results vary from run to run; the demo sleeps 1 s between runs.
- **Not run:** Only the Soybean dataset (the README tutorial) was used; Sugar Beet and Winter Wheat were not downloaded. The visualization nodes are built but not run.
- **Image details:** The image is built with `-march=native` (upstream CMake flag), so it may not run on other CPUs. GPU is not used.
