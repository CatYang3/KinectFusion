#pragma once

#include "kinfu/camera.h"
#include "kinfu/config.h"
#include "kinfu/image.h"
#include "kinfu/surface.h"

namespace kinfu::cpu {

// Edge-preserving smoothing of a depth map. Invalid pixels stay invalid.
DepthMap bilateralFilter(const DepthMap& depth, const FilterConfig& config = {});

// Halves the resolution (rounding up) by averaging the valid pixels of each 2x2 block.
DepthMap downsampleDepth(const DepthMap& depth);

VertexMap createVertexMap(const DepthMap& depth, const Intrinsics& intrinsics);

// Normals point toward the camera. A pixel is invalid if it or a neighbor is invalid,
// or if a neighbor's depth differs by more than maximumDepthDifference.
NormalMap createNormalMap(const DepthMap& depth,
                          const VertexMap& vertices,
                          float maximumDepthDifference);

// Stage 1 of the pipeline: filter, then build `levelCount` levels of depth, vertex and normal maps.
// `intrinsics` (including its width and height) describe level 0.
SurfacePyramid buildFramePyramid(const DepthMap& depth,
                                 const Intrinsics& intrinsics,
                                 int levelCount,
                                 const FilterConfig& config = {});

}  // namespace kinfu::cpu
