#pragma once

#include "kinfu/VirtualSensor.h"

#include <cstddef>
#include <span>
#include <vector>

namespace kinfu::cpu {

using DepthMap = std::vector<float>;
using VectorMap = std::vector<Eigen::Vector3f>;

inline constexpr float invalidDepth = MINF;
inline constexpr float defaultMaximumDepthDifference = 0.1f;

struct BilateralFilterParameters {
    int radius = 2;
    float spatialSigma = 2.0f;
    float depthSigma = 0.04f;
};

struct FrameLevel {
    std::size_t width = 0;
    std::size_t height = 0;
    DepthMap depth;
    VectorMap vertices;
    VectorMap normals;
    Eigen::Matrix3f intrinsics = Eigen::Matrix3f::Identity();
};

DepthMap bilateralFilter(std::span<const float> depth,
                         std::size_t width,
                         std::size_t height,
                         const BilateralFilterParameters& parameters = {});

DepthMap downsampleDepth(std::span<const float> depth,
                         std::size_t width,
                         std::size_t height);

VectorMap createVertexMap(std::span<const float> depth,
                          std::size_t width,
                          std::size_t height,
                          const Eigen::Matrix3f& intrinsics);

VectorMap createNormalMap(std::span<const float> depth,
                          std::span<const Eigen::Vector3f> vertices,
                          std::size_t width,
                          std::size_t height,
                          float maximumDepthDifference = defaultMaximumDepthDifference);

std::vector<FrameLevel> buildFramePyramid(
    std::span<const float> depth,
    std::size_t width,
    std::size_t height,
    const Eigen::Matrix3f& intrinsics,
    std::size_t levelCount,
    const BilateralFilterParameters& filterParameters = {},
    float maximumDepthDifference = defaultMaximumDepthDifference);

std::vector<FrameLevel> buildFramePyramid(
    const VirtualSensor& sensor,
    std::size_t levelCount,
    const BilateralFilterParameters& filterParameters = {},
    float maximumDepthDifference = defaultMaximumDepthDifference);

}  // namespace kinfu::cpu
