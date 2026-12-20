#include "kinfu/cpu/preprocessing.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

namespace kinfu::cpu {
namespace {

std::size_t validateDepthMap(std::span<const float> depth,
                             std::size_t width,
                             std::size_t height) {
    if (width == 0 || height == 0 ||
        width > std::vector<float>().max_size() / height ||
        depth.size() != width * height) {
        throw std::invalid_argument("Depth map dimensions do not match its data");
    }
    return width * height;
}

void validateIntrinsics(const Eigen::Matrix3f& intrinsics) {
    if (!intrinsics.allFinite() || intrinsics(0, 0) <= 0.0f ||
        intrinsics(1, 1) <= 0.0f) {
        throw std::invalid_argument(
            "Camera intrinsics must be finite with positive focal lengths");
    }
}

Eigen::Matrix3f downsampleIntrinsics(const Eigen::Matrix3f& intrinsics) {
    Eigen::Matrix3f result = intrinsics;
    result.row(0) = 0.5f * (intrinsics.row(0) - 0.5f * intrinsics.row(2));
    result.row(1) = 0.5f * (intrinsics.row(1) - 0.5f * intrinsics.row(2));
    return result;
}

bool validDepth(float depth) {
    return std::isfinite(depth) && depth > 0.0f;
}

}  // namespace

DepthMap bilateralFilter(std::span<const float> depth,
                         std::size_t width,
                         std::size_t height,
                         const BilateralFilterParameters& parameters) {
    validateDepthMap(depth, width, height);
    if (parameters.radius < 0 || !std::isfinite(parameters.spatialSigma) ||
        !std::isfinite(parameters.depthSigma) || parameters.spatialSigma <= 0.0f ||
        parameters.depthSigma <= 0.0f) {
        throw std::invalid_argument(
            "Bilateral filter parameters must have a nonnegative radius and positive finite sigmas");
    }

    DepthMap filtered(depth.size(), invalidDepth);
    const std::size_t largestOffset = std::max(width, height) - 1;
    const auto radius = static_cast<std::int64_t>(
        std::min<std::size_t>(static_cast<std::size_t>(parameters.radius), largestOffset));
    const double spatialSigma = parameters.spatialSigma;
    const double depthSigma = parameters.depthSigma;
    const double inverseSpatialVariance = 1.0 / (2.0 * spatialSigma * spatialSigma);
    const double inverseDepthVariance = 1.0 / (2.0 * depthSigma * depthSigma);

    for (std::size_t y = 0; y < height; ++y) {
        for (std::size_t x = 0; x < width; ++x) {
            const float centerDepth = depth[y * width + x];
            if (!validDepth(centerDepth)) {
                continue;
            }

            double weightedDepth = 0.0;
            double weightSum = 0.0;
            for (std::int64_t dy = -radius; dy <= radius; ++dy) {
                const auto sampleY = static_cast<std::int64_t>(y) + dy;
                if (sampleY < 0 || sampleY >= static_cast<std::int64_t>(height)) {
                    continue;
                }
                for (std::int64_t dx = -radius; dx <= radius; ++dx) {
                    const auto sampleX = static_cast<std::int64_t>(x) + dx;
                    if (sampleX < 0 || sampleX >= static_cast<std::int64_t>(width)) {
                        continue;
                    }

                    const float sampleDepth =
                        depth[static_cast<std::size_t>(sampleY) * width +
                              static_cast<std::size_t>(sampleX)];
                    if (!validDepth(sampleDepth)) {
                        continue;
                    }

                    const double spatialDistanceSquared =
                        static_cast<double>(dx * dx + dy * dy);
                    const double depthDifference =
                        static_cast<double>(sampleDepth) - centerDepth;
                    const double weight = std::exp(
                        -spatialDistanceSquared * inverseSpatialVariance -
                        depthDifference * depthDifference * inverseDepthVariance);
                    weightedDepth += weight * sampleDepth;
                    weightSum += weight;
                }
            }

            if (weightSum > 0.0) {
                filtered[y * width + x] =
                    static_cast<float>(weightedDepth / weightSum);
            }
        }
    }
    return filtered;
}

DepthMap downsampleDepth(std::span<const float> depth,
                         std::size_t width,
                         std::size_t height) {
    validateDepthMap(depth, width, height);
    const std::size_t downsampledWidth = width / 2 + width % 2;
    const std::size_t downsampledHeight = height / 2 + height % 2;
    DepthMap downsampled(downsampledWidth * downsampledHeight, invalidDepth);

    for (std::size_t y = 0; y < downsampledHeight; ++y) {
        for (std::size_t x = 0; x < downsampledWidth; ++x) {
            double sum = 0.0;
            std::size_t validSampleCount = 0;
            for (std::size_t dy = 0; dy < 2; ++dy) {
                for (std::size_t dx = 0; dx < 2; ++dx) {
                    const std::size_t sampleX = 2 * x + dx;
                    const std::size_t sampleY = 2 * y + dy;
                    if (sampleX < width && sampleY < height) {
                        const float sample = depth[sampleY * width + sampleX];
                        if (validDepth(sample)) {
                            sum += sample;
                            ++validSampleCount;
                        }
                    }
                }
            }
            if (validSampleCount != 0) {
                downsampled[y * downsampledWidth + x] =
                    static_cast<float>(sum / static_cast<double>(validSampleCount));
            }
        }
    }
    return downsampled;
}

VectorMap createVertexMap(std::span<const float> depth,
                          std::size_t width,
                          std::size_t height,
                          const Eigen::Matrix3f& intrinsics) {
    const std::size_t pixelCount = validateDepthMap(depth, width, height);
    validateIntrinsics(intrinsics);
    VectorMap vertices(pixelCount, Eigen::Vector3f::Constant(invalidDepth));
    const float inverseFx = 1.0f / intrinsics(0, 0);
    const float inverseFy = 1.0f / intrinsics(1, 1);
    const float cx = intrinsics(0, 2);
    const float cy = intrinsics(1, 2);

    for (std::size_t y = 0; y < height; ++y) {
        for (std::size_t x = 0; x < width; ++x) {
            const std::size_t index = y * width + x;
            const float z = depth[index];
            if (validDepth(z)) {
                vertices[index] = Eigen::Vector3f(
                    (static_cast<float>(x) - cx) * z * inverseFx,
                    (static_cast<float>(y) - cy) * z * inverseFy,
                    z);
            }
        }
    }
    return vertices;
}

VectorMap createNormalMap(std::span<const float> depth,
                          std::span<const Eigen::Vector3f> vertices,
                          std::size_t width,
                          std::size_t height,
                          float maximumDepthDifference) {
    const std::size_t pixelCount = validateDepthMap(depth, width, height);
    if (vertices.size() != pixelCount) {
        throw std::invalid_argument("Vertex map size must match the depth map");
    }
    if (!std::isfinite(maximumDepthDifference) || maximumDepthDifference < 0.0f) {
        throw std::invalid_argument(
            "Maximum depth difference must be finite and nonnegative");
    }

    VectorMap normals(pixelCount, Eigen::Vector3f::Constant(invalidDepth));
    if (width < 3 || height < 3) {
        return normals;
    }

    for (std::size_t y = 1; y + 1 < height; ++y) {
        for (std::size_t x = 1; x + 1 < width; ++x) {
            const std::size_t index = y * width + x;
            const float centerDepth = depth[index];
            const float leftDepth = depth[index - 1];
            const float rightDepth = depth[index + 1];
            const float upDepth = depth[index - width];
            const float downDepth = depth[index + width];
            if (!validDepth(centerDepth) || !validDepth(leftDepth) ||
                !validDepth(rightDepth) || !validDepth(upDepth) ||
                !validDepth(downDepth) ||
                std::abs(leftDepth - centerDepth) > maximumDepthDifference ||
                std::abs(rightDepth - centerDepth) > maximumDepthDifference ||
                std::abs(upDepth - centerDepth) > maximumDepthDifference ||
                std::abs(downDepth - centerDepth) > maximumDepthDifference) {
                continue;
            }

            const Eigen::Vector3f& left = vertices[index - 1];
            const Eigen::Vector3f& right = vertices[index + 1];
            const Eigen::Vector3f& up = vertices[index - width];
            const Eigen::Vector3f& down = vertices[index + width];
            const Eigen::Vector3f& center = vertices[index];
            if (!left.allFinite() || !right.allFinite() || !up.allFinite() ||
                !down.allFinite() || !center.allFinite()) {
                continue;
            }

            Eigen::Vector3f normal = (down - up).cross(right - left);
            const float norm = normal.norm();
            if (!std::isfinite(norm) || norm <= std::numeric_limits<float>::epsilon()) {
                continue;
            }
            normal /= norm;
            if (normal.dot(center) > 0.0f) {
                normal = -normal;
            }
            normals[index] = normal;
        }
    }
    return normals;
}

std::vector<FrameLevel> buildFramePyramid(
    std::span<const float> depth,
    std::size_t width,
    std::size_t height,
    const Eigen::Matrix3f& intrinsics,
    std::size_t levelCount,
    const BilateralFilterParameters& filterParameters,
    float maximumDepthDifference) {
    validateDepthMap(depth, width, height);
    validateIntrinsics(intrinsics);
    if (levelCount == 0) {
        throw std::invalid_argument("A frame pyramid must contain at least one level");
    }

    std::vector<FrameLevel> levels;
    levels.reserve(levelCount);
    DepthMap levelDepth = bilateralFilter(depth, width, height, filterParameters);
    std::size_t levelWidth = width;
    std::size_t levelHeight = height;
    Eigen::Matrix3f levelIntrinsics = intrinsics;
    for (std::size_t level = 0; level < levelCount; ++level) {
        FrameLevel frameLevel;
        frameLevel.width = levelWidth;
        frameLevel.height = levelHeight;
        frameLevel.depth = std::move(levelDepth);
        frameLevel.vertices = createVertexMap(
            frameLevel.depth, levelWidth, levelHeight, levelIntrinsics);
        frameLevel.normals = createNormalMap(
            frameLevel.depth, frameLevel.vertices, levelWidth, levelHeight,
            maximumDepthDifference);
        frameLevel.intrinsics = levelIntrinsics;

        if (level + 1 < levelCount) {
            levelDepth = downsampleDepth(frameLevel.depth, levelWidth, levelHeight);
            levelWidth = levelWidth / 2 + levelWidth % 2;
            levelHeight = levelHeight / 2 + levelHeight % 2;
            levelIntrinsics = downsampleIntrinsics(levelIntrinsics);
        }
        levels.push_back(std::move(frameLevel));
    }
    return levels;
}

std::vector<FrameLevel> buildFramePyramid(
    const VirtualSensor& sensor,
    std::size_t levelCount,
    const BilateralFilterParameters& filterParameters,
    float maximumDepthDifference) {
    const std::size_t width = sensor.getDepthImageWidth();
    const std::size_t height = sensor.getDepthImageHeight();
    const float* depth = sensor.getDepth();
    if (depth == nullptr) {
        throw std::invalid_argument("VirtualSensor has no loaded depth frame");
    }
    return buildFramePyramid(std::span<const float>(depth, width * height),
                             width, height, sensor.getDepthIntrinsics(), levelCount,
                             filterParameters, maximumDepthDifference);
}

}  // namespace kinfu::cpu
