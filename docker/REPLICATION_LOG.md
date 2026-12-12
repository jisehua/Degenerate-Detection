---
venue: ICRA
year: 2024
repo: jisehua__Degenerate-Detection
url: https://github.com/jisehua/Degenerate-Detection
commit: 610467a
paper: A Point-to-distribution Degeneracy Detection Factor for LiDAR SLAM using Local Geometric Models
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/demo.launch, docker/synthetic_lidar.py, docker/run_demo.sh, docker/run_bag.sh
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: synthetic (ray-cast VLP-16 hall + corridor); optional real check on hdl_graph_slam hdl_400.bag (first 32 s, 627 MB of the 978 MB tarball)
demo: upstream align node computes the NDT-Hessian degeneracy factor on synthetic scans of a feature-rich hall vs an endless corridor and checks that its magnitude collapses in the corridor
run_command: docker build -t osrr/jisehua__degenerate-detection:demo . && docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/jisehua__degenerate-detection:demo
result: partial
result_detail: "synthetic: hall mean |D| 92291 (7 scans) vs corridor 4202 (7 scans), ratio 0.046 -> PASS; hdl_400.bag 32 s: 325 registrations, 319 factors, median D -75343 (same range as authors' msg/D_ours.txt, -69k to -87k)"
fixes: no upstream data or headless launch (start.launch opens RViz, hard-coded save_path under /home/ji) -> added headless demo.launch + synthetic LiDAR publisher/evaluator and run_bag.sh; nothing in upstream code needed fixing
image_size: 3.97 GB
build_minutes: 1
work_minutes: 35
date: "2026-12-12"
---

## Summary

The repository is a partial release (the paper's voxel-segmentation step is not released, per the README) of a degeneracy detector for LiDAR SLAM, implemented as a modified koide3 `ndt_omp` inside a ROS 1 catkin package. The node `align` registers each scan to the previous one with OpenMP NDT; on the first Newton iteration it eigen-decomposes the 6x6 NDT score Hessian and writes the largest eigenvalue (the degeneracy factor, negative, near zero when degenerate) to the file given by `save_path`.

It builds unchanged on ROS Noetic (`ros:noetic-perception-focal`, about 25 s). No dataset is provided, so the default `docker run` ray-casts a synthetic 16-beam LiDAR in a feature-rich hall and then in an endless corridor. The factor drops from about -92k in the hall to about -4.2k in the corridor (ratio 0.046), and the run prints `[demo] RESULT: PASS`. A real-data check on the first 32 s of hdl_graph_slam's `hdl_400.bag` gives factors in the same range as the authors' sample output `msg/D_ours.txt`.

## Repository

- `src/align.cpp`: ROS node; subscribes `/velodyne_points`, 0.2 m voxel downsampling, NDT (DIRECT7) between consecutive scans; param `resolution_value`.
- `include/pclomp/ndt_omp_impl.hpp`: degeneracy factor in `computeTransformation()`; it prints all 6 eigenvalues and appends `eigenvalues[5]` to `save_path` if negative.
- `include/pclomp/voxel_grid_covariance_omp_impl.hpp`: voxel Gaussians, RViz marker publishing (`pub_mark`), point-to-distribution Mahalanobis term `D2` computed in `getNeighborhoodAtPoint` (computed but unused).
- `launch/start.launch` (node + RViz, save_path `/home/ji/...`), `scripts/chart.py` (incomplete live plot), `msg/D_ours.txt` (12 sample factors, -69k to -87k).
- No tests, no data, no Dockerfile.

## Steps

1. Read the README, CMake, launch and sources. The method is only the eigenvalue factor in `ndt_omp_impl.hpp`. CMake has a ROS 1 branch (builds `align`) and a ROS 2 branch (library only), so I used ROS 1 Noetic, which matches the author's `.vscode` paths (`/opt/ros/noetic`).
2. Wrote the `Dockerfile` (`ros:noetic-perception-focal` + `visualization_msgs`, `catkin_make`). The first build succeeded with no changes (only warnings).
3. Wrote `docker/synthetic_lidar.py`: a numpy ray caster for a VLP-16 (16 beams, ±15°, 0.4° azimuth, 1 cm noise). The hall is 24x14x4 m with pillars and a crate; the corridor is 3 m wide and unbounded along x. It publishes on `/velodyne_points`, waits for each new line in `save_path`, drops the pair that straddles the environment switch, and compares the mean |D|. `docker/demo.launch` starts the node and the publisher (required). `docker/run_demo.sh` is the default CMD.
4. First run, with 0.4 m/scan: in the hall the Hessian at the first iteration was often indefinite (largest eigenvalue positive, e.g. `33977.3`), and upstream writes only negative values. Only 2/7 hall factors were received, so the run gave FAIL. The ratio was still 0.136.
5. Lowered the step to 0.1 m/scan (1 m/s at 10 Hz, closer to real platform speeds): 7/7 hall factors around -87k to -97k, 7/7 corridor factors around -4.2k, ratio 0.046, PASS.
6. Real data: downloaded hdl_graph_slam's `hdl_400.bag.tar.gz` (978 MB, 300 kB/s to 1 MB/s). I stopped the download at 250 MB, extracted the truncated bag (627 MB) and ran `rosbag reindex`, which left 32 s and 326 `/velodyne_points` messages. `docker/run_bag.sh` (roscore + align + rosbag play at 0.5x) gave 325 registrations and 319 negative factors, PASS.

## Result

Synthetic demo (default `docker run`):
```
[demo] room scan 1 (14400 pts): degeneracy factor D=-86996.65161
...
[demo] room scan 7 (14400 pts): degeneracy factor D=-93959.15269
[demo] corridor scan 0 (14390 pts): transition pair, D=-846.20888 (ignored)
[demo] corridor scan 1 (14390 pts): degeneracy factor D=-4188.45579
...
[demo] corridor scan 7 (14390 pts): degeneracy factor D=-4153.58895
[demo] room     mean |D| = 92290.975 over 7 scans
[demo] corridor mean |D| = 4201.758 over 7 scans
[demo] |D| corridor / |D| room = 0.0455 (threshold 0.30)
[demo] RESULT: PASS
```
Example node output (corridor), all 6 Hessian eigenvalues:
```
degeneracy_factor:
-2.27549e+06
 -1.1432e+06
     -105643
    -52073.8
    -18162.6
    -4188.46
```
Real bag (hdl_400.bag, first 32 s):
```
[bag] registrations: 325; negative factors written: 319
[bag] D min/p10/median/p90/max: -131963.7 / -108729.6 / -75343.2 / -57076.0 / -12545.0
[bag] RESULT: PASS
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jisehua__Degenerate-Detection.git
cd jisehua__Degenerate-Detection
docker build --progress=plain -t osrr/jisehua__degenerate-detection:demo .
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void osrr/jisehua__degenerate-detection:demo
# options: ... osrr/jisehua__degenerate-detection:demo /catkin_ws/src/degeneracy_detection/docker/run_demo.sh step:=0.1 scans_per_env:=12 resolution:=1.0

# optional real data (978 MB): https://www.aisl.cs.tut.ac.jp/databases/hdl_graph_slam/hdl_400.bag.tar.gz -> <data>/hdl_400.bag
docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/jisehua__degenerate-detection:demo \
    /catkin_ws/src/degeneracy_detection/docker/run_bag.sh /data/hdl_400.bag /velodyne_points 0.5 40
```
The `-e NVIDIA_VISIBLE_DEVICES=void` flag only matters on hosts whose default Docker runtime is nvidia. No GPU is needed.

## Limitations / notes

- The paper's experiments (its own degenerate-scene datasets and comparisons with other detectors) are not reproduced: no data or evaluation scripts are released, and the voxel-segmentation part is not released either. The replication shows that the released factor behaves as claimed: it collapses in a geometrically degenerate corridor, and on real data its magnitudes match the authors' sample output.
- Upstream writes the factor only when it is negative. With large inter-scan motion the first-iteration Hessian can be indefinite, and those scans are silently skipped (seen with 0.4 m/scan in the synthetic hall). The demo therefore uses 0.1 m/scan.
- `getNeighborhoodAtPoint` dereferences `leaf_iter` before checking it against `leaves_.end()` (undefined behaviour). It did not crash here. The `D2` it computes is unused.
- `applyFilter` publishes RViz markers and sleeps 100 ms on every call, so each registration takes at least about 0.15 s. The bag is played at 0.5x and the node's queue of 100 buffers the scans.
- The ROS 2 branch of `CMakeLists.txt` builds only the library (the node is ROS 1 only), so it was not tried.
- `ROS_DOMAIN_ID` has no effect on ROS 1. Each container runs its own roscore on its private network, so it is isolated anyway.

**Result note (reviewer):** recorded as *partial*, not *success*: the released degeneracy factor behaves as claimed (collapses in a synthetic corridor, matches the authors' sample output on hdl_400.bag), but the release is partial (no voxel-segmentation step) and the paper's experiments and detector comparisons were not reproduced.
