#include "kinfu/cpu/preprocessing.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace kinfu::cpu {

DepthMap bilateralFilter(const DepthMap& depth, const FilterConfig& config) {
    requireConsistent(depth, "Depth map");
    validate(config);

    const int width = depth.width;
    const int height = depth.height;
    DepthMap filtered(width, height, 0.0f);
    const int radius = std::min(config.radius, std::max(width, height) - 1);
    const double spatialSigma = config.sigmaSpatial;
    const double depthSigma = config.sigmaDepth;
    const double inverseSpatialVariance = 1.0 / (2.0 * spatialSigma * spatialSigma);
    const double inverseDepthVariance = 1.0 / (2.0 * depthSigma * depthSigma);

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const float centerDepth = depth.at(x, y);
            if (!isValidDepth(centerDepth)) {
                continue;
            }

            double weightedDepth = 0.0;
            double weightSum = 0.0;
            for (int dy = -radius; dy <= radius; ++dy) {
                const int sampleY = y + dy;
                if (sampleY < 0 || sampleY >= height) {
                    continue;
                }
                for (int dx = -radius; dx <= radius; ++dx) {
                    const int sampleX = x + dx;
                    if (sampleX < 0 || sampleX >= width) {
                        continue;
                    }

                    const float sampleDepth = depth.at(sampleX, sampleY);
                    if (!isValidDepth(sampleDepth)) {
                        continue;
                    }

                    const double spatialDistanceSquared = static_cast<double>(dx * dx + dy * dy);
                    const double depthDifference = static_cast<double>(sampleDepth) - centerDepth;
                    const double weight = std::exp(-spatialDistanceSquared * inverseSpatialVariance -
                                                   depthDifference * depthDifference * inverseDepthVariance);
                    weightedDepth += weight * sampleDepth;
                    weightSum += weight;
                }
            }

            if (weightSum > 0.0) {
                filtered.at(x, y) = static_cast<float>(weightedDepth / weightSum);
            }
        }
    }
    return filtered;
}

DepthMap downsampleDepth(const DepthMap& depth) {
    requireConsistent(depth, "Depth map");

    const int downsampledWidth = (depth.width + 1) / 2;
    const int downsampledHeight = (depth.height + 1) / 2;
    DepthMap downsampled(downsampledWidth, downsampledHeight, 0.0f);

    for (int y = 0; y < downsampledHeight; ++y) {
        for (int x = 0; x < downsampledWidth; ++x) {
            double sum = 0.0;
            int validSampleCount = 0;
            for (int dy = 0; dy < 2; ++dy) {
                for (int dx = 0; dx < 2; ++dx) {
                    const int sampleX = 2 * x + dx;
                    const int sampleY = 2 * y + dy;
                    if (sampleX < depth.width && sampleY < depth.height) {
                        const float sample = depth.at(sampleX, sampleY);
                        if (isValidDepth(sample)) {
                            sum += sample;
                            ++validSampleCount;
                        }
                    }
                }
            }
            if (validSampleCount != 0) {
                downsampled.at(x, y) = static_cast<float>(sum / static_cast<double>(validSampleCount));
            }
        }
    }
    return downsampled;
}

VertexMap createVertexMap(const DepthMap& depth, const Intrinsics& intrinsics) {
    requireConsistent(depth, "Depth map");
    validate(intrinsics);

    VertexMap vertices(depth.width, depth.height, Eigen::Vector3f::Zero());
    for (int y = 0; y < depth.height; ++y) {
        for (int x = 0; x < depth.width; ++x) {
            const float z = depth.at(x, y);
            if (isValidDepth(z)) {
                vertices.at(x, y) = intrinsics.unproject(static_cast<float>(x), static_cast<float>(y), z);
            }
        }
    }
    return vertices;
}

NormalMap createNormalMap(const DepthMap& depth,
                          const VertexMap& vertices,
                          float maximumDepthDifference) {
    requireConsistent(depth, "Depth map");
    requireConsistent(vertices, "Vertex map");
    if (vertices.width != depth.width || vertices.height != depth.height) {
        throw std::invalid_argument("Vertex map size must match the depth map");
    }
    if (!std::isfinite(maximumDepthDifference) || maximumDepthDifference < 0.0f) {
        throw std::invalid_argument("Maximum depth difference must be finite and nonnegative");
    }

    NormalMap normals(depth.width, depth.height, Eigen::Vector3f::Zero());
    if (depth.width < 3 || depth.height < 3) {
        return normals;
    }

    for (int y = 1; y + 1 < depth.height; ++y) {
        for (int x = 1; x + 1 < depth.width; ++x) {
            const float centerDepth = depth.at(x, y);
            const float leftDepth = depth.at(x - 1, y);
            const float rightDepth = depth.at(x + 1, y);
            const float upDepth = depth.at(x, y - 1);
            const float downDepth = depth.at(x, y + 1);
            if (!isValidDepth(centerDepth) || !isValidDepth(leftDepth) || !isValidDepth(rightDepth) ||
                !isValidDepth(upDepth) || !isValidDepth(downDepth) ||
                std::abs(leftDepth - centerDepth) > maximumDepthDifference ||
                std::abs(rightDepth - centerDepth) > maximumDepthDifference ||
                std::abs(upDepth - centerDepth) > maximumDepthDifference ||
                std::abs(downDepth - centerDepth) > maximumDepthDifference) {
                continue;
            }

            // All five depths are valid, so all five vertices are valid too.
            const Eigen::Vector3f& left = vertices.at(x - 1, y);
            const Eigen::Vector3f& right = vertices.at(x + 1, y);
            const Eigen::Vector3f& up = vertices.at(x, y - 1);
            const Eigen::Vector3f& down = vertices.at(x, y + 1);
            const Eigen::Vector3f& center = vertices.at(x, y);

            Eigen::Vector3f normal = (down - up).cross(right - left);
            const float norm = normal.norm();
            if (!std::isfinite(norm) || norm <= std::numeric_limits<float>::epsilon()) {
                continue;
            }
            normal /= norm;
            if (normal.dot(center) > 0.0f) {
                normal = -normal;
            }
            normals.at(x, y) = normal;
        }
    }
    return normals;
}

SurfacePyramid buildFramePyramid(const DepthMap& depth,
                                 const Intrinsics& intrinsics,
                                 int levelCount,
                                 const FilterConfig& config) {
    requireConsistent(depth, "Depth map");
    validate(intrinsics);
    validate(config);
    if (levelCount <= 0) {
        throw std::invalid_argument("A frame pyramid must contain at least one level");
    }
    if (intrinsics.width != depth.width || intrinsics.height != depth.height) {
        throw std::invalid_argument("Intrinsics resolution does not match the depth map");
    }

    SurfacePyramid levels;
    levels.reserve(static_cast<std::size_t>(levelCount));
    DepthMap levelDepth = bilateralFilter(depth, config);
    for (int level = 0; level < levelCount; ++level) {
        SurfaceLevel surface;
        surface.K = intrinsics.atLevel(level);
        surface.depth = std::move(levelDepth);
        surface.vertices = createVertexMap(surface.depth, surface.K);
        surface.normals = createNormalMap(surface.depth, surface.vertices, config.maxNormalDepthDifference);

        if (level + 1 < levelCount) {
            levelDepth = downsampleDepth(surface.depth);
        }
        levels.push_back(std::move(surface));
    }
    return levels;
}

}  // namespace kinfu::cpu
