#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace kinfu::cpu {

template <typename T>
struct Image {
    std::size_t width = 0;
    std::size_t height = 0;
    std::vector<T> data;

    Image() = default;
    Image(std::size_t imageWidth, std::size_t imageHeight, const T& value = T{});

    bool isValid() const noexcept;
    T& operator()(std::size_t x, std::size_t y);
    const T& operator()(std::size_t x, std::size_t y) const;
};

using DepthImage = Image<float>;
using VectorMap = Image<Eigen::Vector3f>;

// Non-finite or non-positive input depths are invalid; invalid outputs use -infinity.
inline constexpr float invalidDepth = -std::numeric_limits<float>::infinity();
inline constexpr float defaultMaximumDepthDifference = 0.1f;

struct BilateralFilterParameters {
    int radius = 2;
    float spatialSigma = 2.0f;
    float depthSigma = 0.04f;
};

struct FrameLevel {
    DepthImage depth;
    VectorMap vertices;
    VectorMap normals;
    Eigen::Matrix3f intrinsics = Eigen::Matrix3f::Identity();
};

// Filters in meters, ignoring invalid samples and preserving invalid centers.
DepthImage bilateralFilter(const DepthImage& depth,
                           const BilateralFilterParameters& parameters = {});

// Averages valid samples in each 2x2 block; odd image edges are retained.
DepthImage downsampleDepth(const DepthImage& depth);

// Back-projects valid depths into camera-space XYZ coordinates.
VectorMap createVertexMap(const DepthImage& depth, const Eigen::Matrix3f& intrinsics);

// Uses central differences, leaves borders/discontinuities invalid, and faces toward the camera.
VectorMap createNormalMap(const DepthImage& depth,
                          const VectorMap& vertices,
                          float maximumDepthDifference = defaultMaximumDepthDifference);

std::vector<FrameLevel> buildFramePyramid(
    const DepthImage& depth,
    const Eigen::Matrix3f& intrinsics,
    std::size_t levelCount,
    const BilateralFilterParameters& filterParameters = {},
    float maximumDepthDifference = defaultMaximumDepthDifference);

}  // namespace kinfu::cpu

#include "preprocessing.inl"
