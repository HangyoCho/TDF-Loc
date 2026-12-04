# TDF-Loc

<p align="center">
  <img src="docs/unicorn_racing_logo.png" width="55%" alt="Unicorn Racing"/>
</p>

<p align="center">
  <img src="docs/unicorn_racing.jpeg" width="85%" alt="Unicorn Racing — RoboRacer ICRA 2026"/>
</p>

<p align="center">
  🏆&nbsp;&nbsp;<b>1st Place — <a href="https://icra2026-race.roboracer.ai/">ICRA&nbsp;2026 · 27th Roboracer Autonomous Racing Competition</a></b><br/>
  <sub>Team <a href="https://hmcl-unist.github.io/unicorn-racing/aboutus/">Unicorn Racing</a></sub>
</p>

**TDF-Loc** (**T**runcated **D**istance **F**ield-anchored LiDAR-inertial **Loc**alization) is a tightly-coupled sliding-window LiDAR-inertial localization system on a 3D prior map. Scan-to-map, scan-to-scan, and IMU preintegration factors are jointly optimized in a single fixed-lag smoother — a factor-graph formulation due to **GLIL** (Koide et al., ICRA2024). By default, the scan-to-map factor is a point-to-TDF factor on a truncated distance field of the prior map with a robust kernel (Cauchy by default); the alternative VGICP scan-to-map mode uses per-correspondence GNC (Graduated Non-Convexity) weighting that down-weights individual outlier points (e.g. dynamic objects not present in the prior map). Together these form a single localization system.

---

## Pipeline

```mermaid
%%{init: {"theme":"base","themeVariables":{"fontSize":"14px","lineColor":"#94a3b8"}}}%%
flowchart TB
  LIDAR["LiDAR"] --> PRE["Preprocess"]
  IMU["IMU"] --> IMUF["IMU preintegration"]
  PRE --> S2S["Scan-to-scan VGICP"]
  PRE --> S2M["Scan-to-map TDF (default) / VGICP"]
  PRIOR[("3D prior map")] --> TDF["TDF (EDT)"]
  TDF --> S2M
  PRIOR --> S2M
  PRIOR --> KM["KISS-Matcher relocalization"]
  PRE --> KM
  S2S --> SM["Sliding-window smoother"]
  S2M --> SM
  IMUF --> SM
  KM -. "init / recovery" .-> SM
  SM --> OUT(["Pose / odometry on map"])

  classDef sensor fill:#eef2ff,stroke:#818cf8,color:#312e81;
  classDef fe fill:#ecfeff,stroke:#22d3ee,color:#0e7490;
  classDef be fill:#fff7ed,stroke:#fb923c,stroke-width:1.5px,color:#9a3412;
  classDef map fill:#f1f5f9,stroke:#94a3b8,color:#334155;
  classDef out fill:#ecfdf5,stroke:#34d399,stroke-width:1.5px,color:#065f46;
  class LIDAR,IMU sensor;
  class PRE,S2S,S2M,IMUF fe;
  class SM be;
  class PRIOR,TDF,KM map;
  class OUT out;
```

## Localization

<p align="center">
  <img src="docs/unicorn_racing_localization.gif" width="85%" alt="TDF-Loc localization on a 3D prior map"/>
</p>

---

## Method

TDF-Loc builds on the tightly-coupled sliding-window factor graph structure of GLIL (Koide et al., ICRA2024):

- **Scan-to-scan** VGICP factors between consecutive frames
- **Scan-to-map** factors against a fixed 3D prior map (point-to-TDF by default, or VGICP)
- **IMU preintegration** factors (GTSAM iSAM2 fixed-lag smoother)

The default scan-to-map factor is **point-to-TDF**. When the prior map is loaded, it is rasterized into a voxel grid and the exact Euclidean distance transform (EDT; Felzenszwalb & Huttenlocher) gives a truncated distance field (TDF) Φ: the distance to the nearest map point, clamped at `tdf_truncation`. Each scan point p contributes the residual Φ(T·p) for the pose T, evaluated by trilinear interpolation with its analytic gradient, so no correspondence search is needed. Residuals are weighted by 1/`tdf_sigma`² and a robust kernel (`tdf_robust_kernel`: `none` / `huber` / `cauchy` (default) / `dcs`). `scan_to_map` selects the factor: `tdf` (default), `vgicp` (VGICP against the prior-map voxelmap, with the GNC weighting below) or `tdf+vgicp` (both).

For the VGICP scan-to-map mode, TDF-Loc adds **per-correspondence GNC** weighting: each map correspondence is robustified with a Geman-McClure cost (minimized by Graduated Non-Convexity; Yang et al., RA-L 2020), so individual outlier points — e.g. dynamic objects not in the prior map — are down-weighted while map-consistent points keep full weight. The inlier/outlier threshold is **adaptive**, estimated per frame from the residual distribution rather than hand-tuned.

Global relocalization is handled by **KISS-Matcher** (MIT-SPARK) for initial alignment and recovery from large pose offsets.

---

## System Requirements

| Item | Version |
|------|---------|
| OS | Ubuntu 24.04 (Noble) |
| ROS | ROS 2 Jazzy |
| CMake | ≥ 3.22 |

> Build and run inside the provided Docker image — the host's GTSAM / TBB
> are not pinned and the node will crash at GTSAM static init on a bare host.

Two build flavors are provided (identical pipeline — 3-factor smoother, the same `scan_to_map`
options, KISS-Matcher / 2D-Pose / Nav-Goal relocalization, per-correspondence adaptive GNC for
VGICP scan-to-map; the GPU flavor runs the VGICP factors and the TDF lookups on the GPU):

| Flavor | Localization | Image |
|--------|--------------|-------|
| **CPU** (default) | `liblocalization_estimation_cpu.so` | `tdfloc:jazzy` |
| **GPU (CUDA)** | `liblocalization_estimation_gpu.so` (GPU VGICP + GPU TDF lookup) | `tdfloc:jazzy-cuda` |

The GPU flavor needs an NVIDIA GPU + driver and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
(`--gpus all`). No host CUDA toolkit is required — `nvcc` lives in the build image, which uses
CUDA 12.8 on Ubuntu 24.04 and compiles gtsam_points for a universal "all-major" arch set
(native SASS up to Blackwell `sm_120` + a PTX tail for newer GPUs).

---

## Build & Run (Docker)

Both services mount `$TDFLOC_DATA_DIR` (default `docker/data`) read-only at `/data` and
`tdfloc/config` at `/ros2_ws/install/tdfloc/share/tdfloc/config`, so a config YAML added or edited
on the host (see [Configuration](#configuration)) is used without a rebuild; point its `map_path`
into `/data`.

### CPU

```bash
git clone --recursive -b jazzy https://github.com/HangyoCho/TDF-Loc.git tdf-loc && cd tdf-loc/docker
docker compose build tdfloc                 # superbuild (GTSAM, gtsam_points, ROBIN, KISS-Matcher) + colcon
xhost +local:root

# point TDFLOC_DATA_DIR at the host folder holding your maps/bags (mounted read-only at /data)
export TDFLOC_DATA_DIR=/path/to/your/data
docker compose run -d --name tdfloc_run --service-ports tdfloc \
  ros2 launch tdfloc_ros2 tdfloc_cpu.launch.py rviz:=true \
    config:=<name>.yaml                     # node + rviz

# play a ROS 2 bag into the running node
docker exec tdfloc_run bash -lc \
  "source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash && \
   ros2 bag play /data/your_ros2_bag"
```

### GPU (CUDA)

Same pipeline and the same YAML config, with VGICP (incl. per-correspondence GNC) and the TDF
lookups on the GPU (`tdfloc_gpu.launch.py`).

```bash
cd tdf-loc/docker
docker compose build tdfloc-cuda            # CUDA superbuild (gtsam_points + GPU VGICP) + colcon
xhost +local:root
export TDFLOC_DATA_DIR=/path/to/your/data
docker compose run -d --name tdfloc_run --service-ports tdfloc-cuda \
  ros2 launch tdfloc_ros2 tdfloc_gpu.launch.py rviz:=true \
    config:=<name>.yaml                     # optionally map_path:=/data/map.pcd

docker exec tdfloc_run bash -lc \
  "source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash && \
   ros2 bag play /data/your_ros2_bag"
```

### Configuration

Each sensor setup / map is one YAML file in `tdfloc/config/` holding all parameters (topics and
frames, extrinsics, preprocessing, smoother, prior map, scan-to-map, relocalization).
`kd0520.yaml` is a real-world example (its data is not included); copy it for your setup and
select it at launch:

```bash
ros2 launch tdfloc_ros2 tdfloc_cpu.launch.py config:=my_robot.yaml   # relative to tdfloc/config, or absolute
```

Set the prior map in the file (the launch arg `map_path:=` overrides it):

```yaml
localization:
  map_path: /path/to/map.pcd
```

Select the scan-to-map factor:

```yaml
localization:
  scan_to_map: tdf
```

`tdf` (default) is the point-to-TDF factor; `vgicp` is the VGICP scan-to-map factor; `tdf+vgicp`
adds both. The TDF is tuned with `tdf_resolution`, `tdf_truncation`, `tdf_sigma` and
`tdf_robust_kernel` (`none` / `huber` / `cauchy` / `dcs`). Scan-to-scan VGICP and IMU factors are
used in every mode; `enable_scan_to_map: false` removes the scan-to-map factor altogether.

To enable per-correspondence GNC weighting of the VGICP scan-to-map factor:

```yaml
localization:
  enable_gnc: true
```

The noise bound is adaptive by default. The rest are optional tunables with sensible
defaults: `gnc_noise_bound` (fixed fallback when adaptive is off), `gnc_mu_init` and
`gnc_mu_decay` (GNC annealing schedule).

---

## Build from source (without Docker)

The Docker images just script the steps below. Build natively on **Ubuntu 24.04 + ROS 2 Jazzy**
(see `docker/Dockerfile.jazzy` / `Dockerfile.jazzy.cuda` for the exact apt dependency list —
`pcl`, `tf2`, `eigen3`, `boost`, `tbb`, `omp`, `lz4`, `flann`, `fmt`, `spdlog`, `openmpi`, `yaml-cpp`; for
GPU additionally a CUDA toolkit ≥ 12.6).

```bash
# 0. clone with submodules into a colcon workspace (thirdparty: GTSAM, gtsam_points, ROBIN, KISS-Matcher)
git clone --recursive -b jazzy https://github.com/HangyoCho/TDF-Loc.git ~/ros2_ws/src/tdf-loc   # existing clone: git submodule update --init --recursive

# 1. thirdparty superbuild -> tdfloc/thirdparty/install  (pins GTSAM/TBB; add CUDA for GPU)
cd ~/ros2_ws/src/tdf-loc/tdfloc/thirdparty
cmake -B build -DCMAKE_BUILD_TYPE=Release -DNUM_JOBS=$(nproc)   # GPU: add -DSUPERBUILD_WITH_CUDA=ON
cmake --build build -j$(nproc)
cd ~/ros2_ws                                                    # back to the colcon workspace root

# 2. build the packages against the superbuild
source /opt/ros/jazzy/setup.bash
export CMAKE_PREFIX_PATH="$PWD/src/tdf-loc/tdfloc/thirdparty/install:$CMAKE_PREFIX_PATH"
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_WITH_CUDA=OFF        # GPU: -DBUILD_WITH_CUDA=ON

# 3. run — put the pinned thirdparty libs first on the library path so the superbuild's GTSAM/TBB
#    win over any system copy (otherwise the node double-frees at GTSAM static init).
export LD_LIBRARY_PATH="$PWD/src/tdf-loc/tdfloc/thirdparty/install/lib:$LD_LIBRARY_PATH"
export OMP_WAIT_POLICY=PASSIVE   # idle OpenMP threads sleep instead of spinning (the launch files and images set it too)
source install/setup.bash
ros2 launch tdfloc_ros2 tdfloc_cpu.launch.py rviz:=true config:=<name>.yaml   # optionally map_path:=/path/to/map.pcd
#   GPU: tdfloc_gpu.launch.py (CUDA build)
```

> The key is steps 1 + 3: build and link against the **pinned** thirdparty superbuild rather
> than a system GTSAM. Mixing a system GTSAM/TBB is what causes the static-init double-free.

---

## RViz

| Tool | Action |
|------|--------|
| 2D Pose Estimate | Seed KISS-Matcher global relocalization |
| 2D Nav Goal | Trigger local scan-to-map GICP refinement |

---

## Acknowledgements

TDF-Loc is built on top of [GLIM](https://github.com/koide3/glim) by Kenji Koide et al. and GLIL (closed-source; see paper below) by Kenji Koide et al. (AIST). We are deeply grateful for their outstanding open-source contributions that made this work possible.

- Koide et al., *"Globally Consistent and Tightly Coupled 3D LiDAR Inertial Mapping"*, ICRA2022
- Koide et al., *"Tightly Coupled Range Inertial Localization on a 3D Prior Map Based on Sliding Window Factor Graph Optimization"*, ICRA2024
- Yang et al., *"Graduated Non-Convexity for Robust Spatial Perception"*, ICRA2020
- Felzenszwalb and Huttenlocher, *"Distance Transforms of Sampled Functions"*, Theory of Computing, 2012

Global relocalization uses [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) (MIT-SPARK) and [gtsam_points](https://github.com/HangyoCho/gtsam_points).

Upstream and third-party components (the libraries are git submodules under `tdfloc/thirdparty`,
each under its own license):

| Component | Use | License |
|-----------|-----|---------|
| [GLIM](https://github.com/koide3/glim) (Koide et al.) | code base this package is derived from | MIT |
| [GTSAM](https://github.com/borglab/gtsam) | factor graphs, iSAM2 fixed-lag smoother | BSD-3-Clause |
| [gtsam_points](https://github.com/HangyoCho/gtsam_points) (fork of [koide3/gtsam_points](https://github.com/koide3/gtsam_points), branch `unicorn_racing`) | VGICP / GICP factors, CUDA registration | MIT |
| [KISS-Matcher](https://github.com/MIT-SPARK/KISS-Matcher) | global relocalization | MIT |
| [ROBIN](https://github.com/MIT-SPARK/ROBIN) | outlier pruning (KISS-Matcher dependency) | BSD-2-Clause |

---

## License

MIT — see [LICENSE](LICENSE). This project is derived from GLIM (Copyright (c) 2024 koide3, MIT);
its original notice is kept in [tdfloc/LICENSE](tdfloc/LICENSE) and in the root LICENSE.
