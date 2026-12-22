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
3. **TSDF fusion:** a 3 m³ volume, 256³ by default (about 1.2 cm per voxel) and up to 512³. Each voxel keeps a truncated signed distance and an observation weight, updated as a weighted running average.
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

Sequences are extracted into `data/rgbd_dataset_<name>/`. The script also pairs RGB and depth frames by timestamp and rewrites `rgb.txt` and `depth.txt` so they line up (the originals are kept as `rgb_raw.txt` and `depth_raw.txt`). `TumDatasetSource` reads these lists and returns RGB-D `Frame` objects, with an optional camera-to-world ground-truth pose.

## CPU preprocessing

Shared types live in `include/kinfu/`: `Image<T>` is the row-major 2D image container, `DepthMap`, `ColorMap`, `VertexMap`, and `NormalMap` are aliases of it, and `Frame` contains a timestamp, depth and color images, plus an optional ground-truth pose. Camera intrinsics are represented by `Intrinsics`; poses use the camera-to-world convention.

The CPU preprocessing API is declared in `kinfu/cpu/preprocessing.h`. `TumDatasetSource` supplies frames, and `buildFramePyramid` takes a depth image and the source's intrinsics:

```cpp
#include <kinfu/tum_dataset_source.h>
#include <kinfu/cpu/preprocessing.h>

#include <iostream>

int main() {
    kinfu::TumDatasetSource source;
    if (!source.open("data/rgbd_dataset_freiburg1_xyz")) {
        std::cerr << "Could not load dataset\n";
        return 1;
    }

    kinfu::Frame frame;
    while (source.next(frame)) {
        const auto pyramid =
            kinfu::cpu::buildFramePyramid(frame.depth, source.intrinsics(), 3);
        const auto& fullResolution = pyramid[0];
        // Access maps with at(x, y), e.g. fullResolution.depth.at(x, y).
    }
    return 0;
}
```

`buildFramePyramid` filters the input once, then builds depth, vertex, and normal maps at each level. Each `SurfaceLevel` stores its scaled `Intrinsics` in `K`, and its maps as `Image<T>` objects with their own dimensions and row-major `data`; use `at(x, y)` for pixel access. Depths are in meters. Zero or non-finite depth is invalid; invalid vertex and normal entries are zero vectors.

The default `FilterConfig` uses radius 2, spatial sigma 2 pixels, depth sigma 0.04 m, and a 0.1 m maximum depth difference for normal estimation. Pass a `FilterConfig` as the fourth argument to `buildFramePyramid` to customize these values. The lower-level `bilateralFilter`, `downsampleDepth`, `createVertexMap`, and `createNormalMap` functions operate directly on the same image types.

Headers are under `include/kinfu/` and `include/kinfu/cpu/`. Link executables to `kinfu_core`; it provides the core implementations and exports the project, Eigen, and stb include paths:

```cmake
add_executable(preprocess_demo apps/preprocess_demo.cpp)
target_link_libraries(preprocess_demo PRIVATE kinfu_core)
```

`kinfu_core` is the CMake library target name; there is no separate target named `kinfu`. Image loading is provided by `kinfu/image_io.h`. The test executables write their own PNG previews using stb's image-writing header.

### CPU TSDF fusion

The CPU integration API is in `kinfu/cpu/tsdf.h`; volume types are in `kinfu/volume.h`. Configure the volume resolution, voxel size, truncation distance, world-space origin, and maximum weight with `VolumeConfig`. `TsdfVolume` stores `Voxel` values (`tsdf` and `weight`) with x varying fastest. `integrateDepth` projects each voxel center into the depth image and applies a capped running average within the truncation band:

`TumDatasetSource` supplies ground-truth camera-to-world poses when available. Pose estimation is not implemented yet, so callers provide a pose to `integrateDepth`; frames without a ground-truth pose must not be fused using that pose.

```cpp
kinfu::TumDatasetSource source;
if (!source.open("data/rgbd_dataset_freiburg1_xyz")) {
    return 1;
}

kinfu::VolumeConfig volumeConfig;
volumeConfig.resolution = Eigen::Vector3i(256, 256, 256);
volumeConfig.voxelSize = 0.012f;
volumeConfig.truncation = 0.04f;
volumeConfig.origin = Eigen::Vector3f(-1.5f, -1.5f, 0.0f);
kinfu::TsdfVolume volume(volumeConfig);

kinfu::Frame frame;
while (source.next(frame)) {
    if (frame.groundTruth) {
        kinfu::cpu::integrateDepth(
            volume, frame.depth, source.intrinsics(), *frame.groundTruth);
    }
}
```

The TSDF test covers synthetic plane fusion, pose transformation, invalid depths, out-of-image projections, weight capping, and—when `fr1/xyz` is downloaded—fusion using consecutive ground-truth frames. It writes an enlarged X-Z slice to `tsdf_visuals/synthetic_tsdf_xz.png`; with the dataset present it also writes `dataset_tsdf_xz.png`. X runs left to right, Z runs bottom to top, and Y selects the slice. Unobserved voxels are black, positive distances blue, negative distances red, and near-zero values pale. Pass an output directory argument to `cpu_tsdf_test` to change the destination.

### Preprocessing tests and visual output

Build the CPU test targets with:

```bash
cmake --build build --target cpu_preprocessing_test cpu_tsdf_test
```

Run `cpu_preprocessing_test` and `cpu_tsdf_test` from the CMake Tools Test Explorer or your configured CTest runner. The preprocessing test checks bilateral noise reduction and invalid-pixel handling, odd-sized depth downsampling, vertex projection, normal orientation, and pyramid dimensions/intrinsics. It writes `preprocessing_visuals/depth_input.png`, `depth_filtered.png`, and `normal_map.png` into the test working directory; magenta marks invalid pixels. When `fr1/xyz` is available, it also processes the first two frames with `TumDatasetSource`, writes filtered-depth and normal previews for the first frame, and exports colored `COFF` meshes as `preprocessing_visuals/frame_0.off` and `frame_1.off`. The meshes use filtered camera-space vertices, colors from corresponding pixels in the color image, and triangles whose edges are under 2 cm.


Call `show_off('build/preprocessing_visuals/frame_0.off')` from the repository root (adjust `build` to the build directory you used). The mesh files use camera coordinates for each frame, not world-aligned fused geometry. To choose another output directory, run `cpu_preprocessing_test <directory>`.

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
- [ ] `apps/main.cpp` that replays a sequence through `TumDatasetSource`
- [ ] Shared types (frame, camera, pyramid, volume) in `include/kinfu/`
- [ ] Debug image output (depth, normals, raycasts)
- [ ] Unit tests and CI for the CPU path

CPU pipeline
- [x] Bilateral filter and depth pyramid
- [x] Vertex and normal maps
- [x] TSDF volume and update (CPU, using ground-truth poses)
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

Needs CMake 3.25+, a C++20 compiler, and the Vulkan SDK (including `glslc`). Eigen, GLFW, and Volk are fetched on the first configure.

```bash
cmake -S . -B build
cmake --build build -j
```

## Layout

```
apps/main.cpp              entry point (kinfu_run)
include/kinfu/             shared image, frame, camera, config, volume, and data-source types
include/kinfu/cpu/         CPU preprocessing and TSDF APIs
src/core/                  camera, config, dataset, volume, and image I/O implementations
src/cpu/                   CPU preprocessing, TSDF, and backend implementations
tests/                     CPU preprocessing and TSDF tests
third_party/stb/           stb_image
tools/download_data.py     dataset downloader
data/                      datasets (git-ignored)
```

## References

1. R. A. Newcombe et al. KinectFusion: Real-time dense surface mapping and tracking. ISMAR 2011.
2. J. Sturm et al. A benchmark for the evaluation of RGB-D SLAM systems. IROS 2012.
