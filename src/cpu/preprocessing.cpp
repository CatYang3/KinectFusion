#include "kinfu/cpu/preprocessing.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace kinfu::cpu {
namespace {

void validateDepthImage(const DepthImage& depth) {
    if (!depth.isValid()) {
        throw std::invalid_argument("Depth image dimensions do not match its data");
    }
}

void validateIntrinsics(const Eigen::Matrix3f& intrinsics) {
    if (!intrinsics.allFinite() || intrinsics(0, 0) <= 0.0f ||
        intrinsics(1, 1) <= 0.0f) {
        throw std::invalid_argument("Camera intrinsics must be finite with positive focal lengths");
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

DepthImage bilateralFilter(const DepthImage& depth,
                           const BilateralFilterParameters& parameters) {
    validateDepthImage(depth);
    if (parameters.radius < 0 || !std::isfinite(parameters.spatialSigma) ||
        !std::isfinite(parameters.depthSigma) || parameters.spatialSigma <= 0.0f ||
        parameters.depthSigma <= 0.0f) {
        throw std::invalid_argument("Bilateral filter parameters must have a nonnegative radius and positive finite sigmas");
    }

    DepthImage filtered(depth.width, depth.height, invalidDepth);
    const std::size_t largestOffset = std::max(depth.width, depth.height) - 1;
    const auto radius = static_cast<std::int64_t>(
        std::min<std::size_t>(static_cast<std::size_t>(parameters.radius), largestOffset));
    const double spatialSigma = parameters.spatialSigma;
    const double depthSigma = parameters.depthSigma;
    const double inverseSpatialVariance = 1.0 / (2.0 * spatialSigma * spatialSigma);
    const double inverseDepthVariance = 1.0 / (2.0 * depthSigma * depthSigma);

    for (std::size_t y = 0; y < depth.height; ++y) {
        for (std::size_t x = 0; x < depth.width; ++x) {
            const float centerDepth = depth(x, y);
            if (!validDepth(centerDepth)) {
                continue;
            }

            double weightedDepth = 0.0;
            double weightSum = 0.0;
            for (std::int64_t dy = -radius; dy <= radius; ++dy) {
                const auto sampleY = static_cast<std::int64_t>(y) + dy;
                if (sampleY < 0 || sampleY >= static_cast<std::int64_t>(depth.height)) {
                    continue;
                }
                for (std::int64_t dx = -radius; dx <= radius; ++dx) {
                    const auto sampleX = static_cast<std::int64_t>(x) + dx;
                    if (sampleX < 0 || sampleX >= static_cast<std::int64_t>(depth.width)) {
                        continue;
                    }

                    const float sampleDepth = depth(static_cast<std::size_t>(sampleX),
                                                    static_cast<std::size_t>(sampleY));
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

            if (weightSum > 0.0f) {
                filtered(x, y) = static_cast<float>(weightedDepth / weightSum);
            }
        }
    }
    return filtered;
}

DepthImage downsampleDepth(const DepthImage& depth) {
    validateDepthImage(depth);
    const std::size_t width = depth.width / 2 + depth.width % 2;
    const std::size_t height = depth.height / 2 + depth.height % 2;
    DepthImage downsampled(width, height, invalidDepth);

    for (std::size_t y = 0; y < height; ++y) {
        for (std::size_t x = 0; x < width; ++x) {
            double sum = 0.0;
            std::size_t validSampleCount = 0;
            for (std::size_t dy = 0; dy < 2; ++dy) {
                for (std::size_t dx = 0; dx < 2; ++dx) {
                    const std::size_t sampleX = 2 * x + dx;
                    const std::size_t sampleY = 2 * y + dy;
                    if (sampleX < depth.width && sampleY < depth.height &&
                        validDepth(depth(sampleX, sampleY))) {
                        sum += depth(sampleX, sampleY);
                        ++validSampleCount;
                    }
                }
            }
            if (validSampleCount != 0) {
                downsampled(x, y) = static_cast<float>(
                    sum / static_cast<double>(validSampleCount));
            }
        }
    }
    return downsampled;
}

VectorMap createVertexMap(const DepthImage& depth, const Eigen::Matrix3f& intrinsics) {
    validateDepthImage(depth);
    validateIntrinsics(intrinsics);
    VectorMap vertices(depth.width, depth.height,
                       Eigen::Vector3f::Constant(invalidDepth));
    const float inverseFx = 1.0f / intrinsics(0, 0);
    const float inverseFy = 1.0f / intrinsics(1, 1);
    const float cx = intrinsics(0, 2);
    const float cy = intrinsics(1, 2);

    for (std::size_t y = 0; y < depth.height; ++y) {
        for (std::size_t x = 0; x < depth.width; ++x) {
            const float z = depth(x, y);
            if (validDepth(z)) {
                vertices(x, y) = Eigen::Vector3f(
                    (static_cast<float>(x) - cx) * z * inverseFx,
                    (static_cast<float>(y) - cy) * z * inverseFy,
                    z);
            }
        }
    }
    return vertices;
}

VectorMap createNormalMap(const DepthImage& depth,
                          const VectorMap& vertices,
                          float maximumDepthDifference) {
    validateDepthImage(depth);
    if (!vertices.isValid() || vertices.width != depth.width ||
        vertices.height != depth.height) {
        throw std::invalid_argument("Vertex map dimensions must match the depth image");
    }
    if (!std::isfinite(maximumDepthDifference) || maximumDepthDifference < 0.0f) {
        throw std::invalid_argument("Maximum depth difference must be finite and nonnegative");
    }

    VectorMap normals(depth.width, depth.height,
                      Eigen::Vector3f::Constant(invalidDepth));
    if (depth.width < 3 || depth.height < 3) {
        return normals;
    }

    for (std::size_t y = 1; y + 1 < depth.height; ++y) {
        for (std::size_t x = 1; x + 1 < depth.width; ++x) {
            const float centerDepth = depth(x, y);
            const float leftDepth = depth(x - 1, y);
            const float rightDepth = depth(x + 1, y);
            const float upDepth = depth(x, y - 1);
            const float downDepth = depth(x, y + 1);
            if (!validDepth(centerDepth) || !validDepth(leftDepth) ||
                !validDepth(rightDepth) || !validDepth(upDepth) ||
                !validDepth(downDepth) ||
                std::abs(leftDepth - centerDepth) > maximumDepthDifference ||
                std::abs(rightDepth - centerDepth) > maximumDepthDifference ||
                std::abs(upDepth - centerDepth) > maximumDepthDifference ||
                std::abs(downDepth - centerDepth) > maximumDepthDifference) {
                continue;
            }

            const Eigen::Vector3f& left = vertices(x - 1, y);
            const Eigen::Vector3f& right = vertices(x + 1, y);
            const Eigen::Vector3f& up = vertices(x, y - 1);
            const Eigen::Vector3f& down = vertices(x, y + 1);
            const Eigen::Vector3f& center = vertices(x, y);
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
            normals(x, y) = normal;
        }
    }
    return normals;
}

std::vector<FrameLevel> buildFramePyramid(
    const DepthImage& depth,
    const Eigen::Matrix3f& intrinsics,
    std::size_t levelCount,
    const BilateralFilterParameters& filterParameters,
    float maximumDepthDifference) {
    validateDepthImage(depth);
    validateIntrinsics(intrinsics);
    if (levelCount == 0) {
        throw std::invalid_argument("A frame pyramid must contain at least one level");
    }

    std::vector<FrameLevel> levels;
    levels.reserve(levelCount);
    DepthImage levelDepth = bilateralFilter(depth, filterParameters);
    Eigen::Matrix3f levelIntrinsics = intrinsics;
    for (std::size_t level = 0; level < levelCount; ++level) {
        FrameLevel frameLevel;
        frameLevel.depth = std::move(levelDepth);
        frameLevel.vertices = createVertexMap(frameLevel.depth, levelIntrinsics);
        frameLevel.normals = createNormalMap(frameLevel.depth, frameLevel.vertices,
                                             maximumDepthDifference);
        frameLevel.intrinsics = levelIntrinsics;
        if (level + 1 < levelCount) {
            levelDepth = downsampleDepth(frameLevel.depth);
            levelIntrinsics = downsampleIntrinsics(levelIntrinsics);
        }
        levels.push_back(std::move(frameLevel));
    }
    return levels;
}

}  // namespace kinfu::cpu
