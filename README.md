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

Sequences are extracted into `data/rgbd_dataset_<name>/`. The script also pairs RGB and depth frames by timestamp and rewrites `rgb.txt` and `depth.txt` so they line up (the originals are kept as `rgb_raw.txt` and `depth_raw.txt`). `VirtualSensor` expects this.

## CPU preprocessing

The CPU preprocessing API is declared in `kinfu/cpu/preprocessing.h`. It consumes the current frame directly from `VirtualSensor`, so no duplicate depth image is needed:

```cpp
#include <kinfu/VirtualSensor.h>
#include <kinfu/cpu/preprocessing.h>

#include <iostream>

int main() {
    VirtualSensor sensor;
    if (!sensor.init("data/rgbd_dataset_freiburg1_xyz")) {
        std::cerr << "Could not load dataset\n";
        return 1;
    }

    while (sensor.processNextFrame()) {
        const auto levels = kinfu::cpu::buildFramePyramid(sensor, 3);
        // Full, half, quarter resolution.
        const auto& fullResolution = levels[0];
        // The row-major depth, vertices, and normals are ready for processing.
    }
    return 0;
}
```

This header lives at `include/kinfu/cpu/preprocessing.h`. The compiler must have the repository's `include/` directory on its header search path. In this project's CMake build, link your executable to `kinfu_core`; that target exports the project headers, Eigen, and stb include paths:

```cmake
add_executable(preprocess_demo apps/preprocess_demo.cpp)
target_link_libraries(preprocess_demo PRIVATE kinfu_core)
```

If adding the code to the existing `kinfu_run` app, it already links `kinfu_core`. Reload/reconfigure the CMake project after changing `CMakeLists.txt`; do not compile the source directly without the include paths and dependencies.

`kinfu_core` is the CMake library target name; there is no separate target named `kinfu`. Likewise, `stb_image_write.h` is a header-only API, not a library to link separately. Its implementation is compiled once in `src/core/image_io.cpp`, and clients that need it should link `kinfu_core` rather than defining `STB_IMAGE_WRITE_IMPLEMENTATION` themselves.

`buildFramePyramid` reads `VirtualSensor`'s current depth buffer, image dimensions, and depth intrinsics directly. It applies the bilateral filter once, then creates depth, vertex, and normal maps for each level. Each `FrameLevel` stores its `width` and `height`; maps are row-major vectors indexed by `y * width + x`. Depths are in meters; non-finite or non-positive depths are invalid and invalid depth outputs use the sensor's `MINF` convention (also exposed as `kinfu::cpu::invalidDepth`). Invalid vertex and normal entries have non-finite components; check `allFinite()` before using them.

The default bilateral filter uses radius 2, spatial sigma 2 pixels, and depth sigma 0.04 m. To tune it, pass `kinfu::cpu::BilateralFilterParameters{radius, spatialSigma, depthSigma}` as the third argument to `buildFramePyramid`. Lower-level functions are available individually and accept a `std::span` over row-major depth data plus its dimensions.

### CPU TSDF fusion

The first fusion implementation is in `kinfu/cpu/tsdf.h`. `TsdfVolume` stores normalized signed distances in `[-1, 1]` and observation weights. Its origin is the world-space minimum corner; voxels are addressed with x varying fastest. `fuseDepthFrame` takes the row-major depth image, camera intrinsics, and a camera-to-world pose, projects each voxel center into the depth image, and applies a capped running average for measurements within the truncation band. TUM ground-truth poses use the standard camera-to-world convention and are exposed by `VirtualSensor::getTrajectory()` for frame-by-frame fusion:

Pose estimation is not implemented yet; for now, callers supply the pose directly. The TSDF test exercises synthetic planes and fuses consecutive fr1/xyz depth frames with their loaded ground-truth poses.

```cpp
kinfu::cpu::TsdfVolume volume(256, 256, 256, 0.012f, 0.04f,
                              Eigen::Vector3f(-1.5f, -1.5f, 0.0f));
while (sensor.processNextFrame()) {
    kinfu::cpu::fuseDepthFrame(
        volume,
        std::span<const float>(sensor.getDepth(),
            sensor.getDepthImageWidth() * sensor.getDepthImageHeight()),
        sensor.getDepthImageWidth(), sensor.getDepthImageHeight(),
        sensor.getDepthIntrinsics(), sensor.getTrajectory());
}
```

Run the TSDF unit tests (including the local fr1/xyz ground-truth sequence test when the dataset is downloaded) with `cmake --build build --target cpu_tsdf_test` followed by `ctest --test-dir build -R cpu_tsdf_test --output-on-failure`.

### Preprocessing tests and visual output

Build and run the synthetic CPU preprocessing test with:

```bash
cmake --build build --target cpu_preprocessing_test
ctest --test-dir build --output-on-failure
```

The test checks bilateral noise reduction and invalid-pixel handling, depth downsampling, vertex projection, normal orientation, and pyramid dimensions/intrinsics. It writes `preprocessing_visuals/depth_input.png`, `depth_filtered.png`, and `normal_map.png` into the build directory (magenta marks invalid pixels). When the local `fr1/xyz` dataset is present, it also processes the first two frames with `VirtualSensor`, writes the first frame's filtered-depth and normal-map previews, and exports colored `COFF` meshes as `preprocessing_visuals/frame_0.off` and `frame_1.off`. Each mesh uses filtered camera-space vertices, RGBX color sampled from the corresponding color frame, and triangles spanning no edge larger than 2 cm. Depth points are projected into the color camera using the sensor's depth/color intrinsics and extrinsics. Open the meshes in a viewer or load them in MATLAB:

```matlab
function show_off(filename)
    fid = fopen(filename, 'r');
    assert(fid >= 0, 'Could not open OFF file: %s', filename);
    cleanup = onCleanup(@() fclose(fid));
    assert(strcmp(strtrim(fgetl(fid)), 'COFF'), 'Expected colored OFF (COFF) file');
    counts = fscanf(fid, '%d', 3);
    vertexCount = counts(1);
    faceCount = counts(2);
    vertices = fscanf(fid, '%f', [7, vertexCount])';
    facesWithSize = fscanf(fid, '%d', [4, faceCount])';
    faces = facesWithSize(:, 2:4) + 1; % OFF uses zero-based vertex indices.
    trisurf(faces, vertices(:,1), vertices(:,2), vertices(:,3), ...
        'FaceVertexCData', vertices(:,4:6) / 255, ...
        'FaceColor', 'interp', 'EdgeColor', 'none');
    axis equal;
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    cameratoolbar;
end
```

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
- [ ] `apps/main.cpp` that replays a sequence through `VirtualSensor`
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
include/kinfu/cpu/         CPU preprocessing API
src/cpu/                   CPU preprocessing and backend implementation
third_party/stb/           stb_image
tools/download_data.py     dataset downloader
data/                      datasets (git-ignored)
```

## References

1. R. A. Newcombe et al. KinectFusion: Real-time dense surface mapping and tracking. ISMAR 2011.
2. J. Sturm et al. A benchmark for the evaluation of RGB-D SLAM systems. IROS 2012.
