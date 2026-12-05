# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

AgriColMap (Potena et al., RA-L 2019) registers a 3D colored point cloud built by a ground robot (UGV) onto one built by an aerial robot (UAV) of the same crop field. Both clouds come from photogrammetry (Pix4D), with different, unknown scales and noisy GPS/heading initial guesses. The method:

1. Load both `.ply` clouds plus `offset.xyz` (UTM offset and roll/pitch/yaw) from `maps/<dataset>/`; optionally perturb the moving cloud's initial guess (scale, translation, yaw noise).
2. Fit a ground plane (RANSAC) and rotate it to z-up, apply the initial relative translation/scale.
3. Excess-Green (ExG) vegetation filtering, then build 2D grid maps ("environment representation") holding ExG/RGB/xyz per cell.
4. Dense matching between the two grids as a Large Displacement Optical Flow problem (CPM, Coarse-to-fine PatchMatch, with DAISY descriptors), filtered by a voting scheme.
5. Affine CPD (Coherent Point Drift) on the matched points gives the initial affine transform; a final refinement on downsampled clouds (srrg KD-tree) yields the 3x3 affine `_R` and `_t`.
6. The result is written to `params/output/results/<moving>_AffineGroundTruth_<id>_<scaleN>_<translN>_<yawN>.txt` (12 affine values, initial scale, scale noise, translation noise, yaw noise).

## Layout

- `src/node/registration_node.cpp` - main entry point: `registration_node <yaml> <scale%> <transl cm> <yaw deg*10> <exp_id>`; ends with a PCL visualizer (blocking). Other `visualization_node_*` show ground-truth-aligned clouds; `evaluation_node.cpp` is not built by CMake.
- `src/pointcloud_handler/` - `PointCloudHandler` (YAML params, loading, plane normalisation, ExG filter, downsampling) and `PointCloudAligner` (noise, Match, CPD, final refinement, output).
- `src/environment_model/` - grid-map environment representation; links Go-ICP (`src_GoICP/`).
- `CPM/` - dense matcher (GPL3), uses `cv::xfeatures2d::DAISY` (needs opencv_contrib).
- `cpd/` - vendored CPD library (GPL2).
- `include/uav_ugv_collaboration_module/` - `defs.h` (types, PCL/srrg includes), `utils`.
- `srrg_core/` - git submodule (gitlab.com/srrg-software/srrg_core @5c6ae0b); only `srrg_kdtree/kd_tree.hpp` is used.
- `params/*.yaml` - per-dataset/row parameters (`show_dpf_correspondences: true` opens a cv::imshow window and waits for a key). `params/output/*_AffineGroundTruth.txt` - ground-truth affine transforms; `params/output/*.m` - MATLAB evaluation (`compute_errors.m`).
- `maps/` - extract the datasets here. Paths are resolved via `_package_path` baked into `src/packageDir.h` at configure time (= source dir).

## Build

```bash
sudo apt-get install libyaml-cpp-dev libpcl-dev libopencv-dev libopencv-contrib-dev   # Ubuntu 18.04: PCL 1.8.1, OpenCV 3.2
git submodule update --init --recursive
mkdir build && cd build && cmake .. && make -j8          # binaries land in bin/
# (pcl_configure.sh + -DBUILD_WITH_PCL=true builds a custom PCL 1.8.0 fork instead)
```
Note `-march=native` in the top-level CMakeLists.

## Run

```bash
# extract Soybean-AgriColMap.tar.xz (Google Drive id 1Bc1u1LZ8fGGhN1UyBvyJS-OGJt4XzMUS) into maps/
mkdir -p params/output/results params/output/dense_optical_flow
cd bin && ./registration_node ../params/aligner_soybean_params_row3.yaml 10 100 50 2
```

## Docker (replication)

- `Dockerfile` (Ubuntu 18.04, PCL 1.8.1 from apt, OpenCV 3.4.16 + opencv_contrib built from source because bionic's libopencv-contrib-dev lacks xfeatures2d) clones srrg_core at the pinned commit and adds `docker/registration_node_headless.cpp` (same pipeline as registration_node, no viewer) to the build.
- `docker/run_demo.sh` (default CMD): fetches the 203 MB Soybean dataset (`docker/fetch_data.sh`) unless `maps/` is mounted, registers rows 3, 4, 5 `TRIALS` times each (default 3) with the README noise (10% scale, 1 m, 5 deg) using `docker/params/*_headless.yaml` (cv::imshow off), and evaluates every result with `docker/evaluate.py`.
- `docker/evaluate.py`: removes the injected noise (`C = A * diag(sn,1) * Rz(-yn)`, sign checked empirically on row 4 with +/-5 deg yaw-only noise) and applies the paper's criterion e_t <= 0.05 m, e_R <= 0.1 rad, e_s <= 2.5 %. It also prints a literal port of `params/output/compute_errors.m` (which compensates with Rz(+yn)). PASS if every run gives a result and >= 50% meet the paper criterion.
- Known: row 3 leaves a residual in-plane yaw about equal to the injected yaw noise (fails), rows 4/5 succeed (cm-level translation).

```bash
docker build --progress=plain -t osrr/cirpote__agricolmap:demo .
docker run --rm --name osrr_agricolmap [-v /path/maps:/agricolmap/maps] [-v /path/results:/agricolmap/params/output/results] \
    [-e ROWS="4" -e TRIALS=1 -e NOISE="10 100 50"] osrr/cirpote__agricolmap:demo
```
