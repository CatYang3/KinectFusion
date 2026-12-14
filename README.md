# KinectFusion in C++ / Vulkan

Group 4: Andrew Fady Fahmy, Daniel Hennawi, Zhongge Lin, Haoqing Yang
Supervisor: Katharina
3D Scanning & Motion Capture, TUM

A re-implementation of KinectFusion (Newcombe et al., ISMAR 2011). For each depth frame it estimates the camera pose and fuses the depth into a dense 3D model. We work on recorded TUM RGB-D sequences, so no sensor is needed; "real-time" means keeping up with 30 Hz while replaying a sequence.

## Goals

- Full pipeline under 33 ms per frame (30 FPS) at 256³ voxels on our main GPU
- ATE RMSE below 3 cm on fr1/xyz and below 7 cm on fr1/desk
- Less drift with frame-to-model tracking than with frame-to-frame tracking

We also report RPE and per-stage runtimes, compare 256³ with 512³ volumes, and export meshes with marching cubes.

## Pipeline

Each frame goes through four stages:

1. **Surface measurement:** bilateral filter on the depth map, then vertex and normal maps on 3 pyramid levels.
2. **Pose estimation:** point-to-plane ICP with projective data association, coarse to fine with 4, 5 and 10 iterations. Each iteration builds a 6×6 system that we solve with Cholesky. Poorly conditioned or very large updates are rejected.
3. **TSDF fusion:** a 3 m³ volume, 256³ by default (about 1.2 cm per voxel) and up to 512³. Each voxel keeps a 16-bit distance and a weight, updated as a weighted running average.
4. **Surface prediction:** raycast the volume with ray skipping and interpolate at the zero crossing. The result is the reference for tracking the next frame.

Frames whose pose is rejected are not fused.

We build every stage on the CPU first and then port it to Vulkan compute shaders, using the CPU version to check the GPU output.

## Data

We use the [TUM RGB-D dataset](https://cvg.cit.tum.de/data/datasets/rgbd-dataset): 640×480 depth and color at 30 Hz, depth scaled by 5000 per meter, with motion-capture ground truth.

- `fr1/xyz`: main development sequence
- `fr1/desk`: second evaluation sequence
- `fr1/360`, `fr1/room`: stretch goal, for drift on longer trajectories

```bash
python tools/download_data.py                        # fr1/xyz and fr1/desk
python tools/download_data.py freiburg1_360 freiburg1_room
```

Sequences are extracted into `data/rgbd_dataset_<name>/`. The script also pairs RGB and depth frames by timestamp and rewrites `rgb.txt` and `depth.txt` so they line up (the originals are kept as `rgb_raw.txt` and `depth_raw.txt`). `VirtualSensor` expects this.

## Milestones

| Week (report due) | Focus | Deliverable |
|---|---|---|
| 1 (14 Dec) | Setup, TUM loader | Data download and sequence loader |
| 2 (21 Dec) | Pre-processing, CPU TSDF fusion, start CPU ICP | Filtered depth and normal maps; volume fused from ground-truth poses; contribution chosen |
| 3 (11 Jan) | CPU raycasting, CPU ICP, viewer | Raycast images; ICP checked on synthetic and ground-truth data |
| 4 (18 Jan) | CPU frame-to-model tracking, Vulkan setup | Full CPU pipeline on fr1/xyz with first ATE/RPE; pre-processing on the GPU |
| 5 (25 Jan) | Port fusion, raycasting and ICP to the GPU | GPU stages match the CPU reference; full GPU pipeline |
| 6 (1 Feb) | Performance, contribution | 30 FPS at 256³; ATE/RPE on fr1/xyz and fr1/desk; drift comparison |
| 7 (TBD) | Evaluation and write-up | 256³ vs. 512³, meshes, report, code release, demo video |

## Tasks

Foundation
- [ ] `apps/main.cpp` that replays a sequence through `VirtualSensor`
- [ ] Shared types (frame, camera, pyramid, volume) in `include/kinfu/`
- [ ] Debug image output (depth, normals, raycasts)
- [ ] Unit tests and CI for the CPU path

CPU pipeline
- [ ] Bilateral filter and depth pyramid
- [ ] Vertex and normal maps
- [ ] TSDF volume and update
- [ ] Mesh / point cloud export
- [ ] Raycasting
- [ ] Point-to-plane ICP with 6×6 solve and update rejection
- [ ] Frame-to-frame and frame-to-model tracking

GPU
- [ ] Vulkan setup (VMA, volk, glslc)
- [ ] Port pre-processing, fusion, raycasting and ICP reductions
- [ ] Compare each stage with the CPU version
- [ ] Viewer (GLFW + Dear ImGui), or saved images if Vulkan setup takes too long

Evaluation
- [ ] Write trajectories in TUM format
- [ ] ATE and RPE with the TUM tools or `evo`
- [ ] Per-stage timing, unpaced and paced at 30 Hz
- [ ] Frame-to-frame vs. frame-to-model; 256³ vs. 512³
- [ ] fr1/360 and fr1/room (stretch)

## Open questions

- Which contribution we add on top of the paper. Ideas: using color in tracking, voxel hashing for larger scenes, recovery after tracking failure, or a parameter study against ATE.
- Whether we keep Ceres or solve the 6×6 system with Eigen only.
- Which GPU we report results on.

## Build

Needs CMake 3.25+ and a C++20 compiler. Eigen and Ceres are downloaded on the first configure.

```bash
cmake -S . -B build
cmake --build build -j
```

## Layout

```
apps/main.cpp              entry point (kinfu_run)
include/kinfu/             headers (VirtualSensor.h)
src/core/                  pipeline, image I/O
src/cpu/                   CPU implementation
third_party/stb/           stb_image
tools/download_data.py     dataset downloader
data/                      datasets (git-ignored)
```

## References

1. R. A. Newcombe et al. KinectFusion: Real-time dense surface mapping and tracking. ISMAR 2011.
2. J. Sturm et al. A benchmark for the evaluation of RGB-D SLAM systems. IROS 2012.
