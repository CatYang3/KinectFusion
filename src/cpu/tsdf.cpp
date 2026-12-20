#include "kinfu/cpu/tsdf.h"

#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace kinfu::cpu {
namespace {

std::size_t checkedVoxelCount(std::size_t width,
                              std::size_t height,
                              std::size_t depth) {
    const std::size_t maximum = std::vector<TsdfVoxel>().max_size();
    if (width == 0 || height == 0 || depth == 0 ||
        width > maximum / height || width * height > maximum / depth) {
        throw std::invalid_argument("TSDF volume dimensions must be nonzero and fit in memory");
    }
    return width * height * depth;
}

void validateDepthMap(std::span<const float> depth,
                      std::size_t width,
                      std::size_t height) {
    if (width == 0 || height == 0 ||
        width > std::vector<float>().max_size() / height ||
        depth.size() != width * height) {
        throw std::invalid_argument("Depth map dimensions do not match its data");
    }
}

bool validDepth(float value) {
    return std::isfinite(value) && value > 0.0f;
}

std::size_t voxelIndex(std::size_t x,
                       std::size_t y,
                       std::size_t z,
                       std::size_t width,
                       std::size_t height) {
    return (z * height + y) * width + x;
}

}  // namespace

TsdfVolume::TsdfVolume(std::size_t width,
                       std::size_t height,
                       std::size_t depth,
                       float voxelSize,
                       float truncationDistance,
                       Eigen::Vector3f origin,
                       float maximumWeight)
    : width_(width),
      height_(height),
      depth_(depth),
      voxelSize_(voxelSize),
      truncationDistance_(truncationDistance),
      origin_(std::move(origin)),
      maximumWeight_(maximumWeight) {
    if (!std::isfinite(voxelSize_) || voxelSize_ <= 0.0f ||
        !std::isfinite(truncationDistance_) || truncationDistance_ <= 0.0f ||
        !origin_.allFinite() || !std::isfinite(maximumWeight_) || maximumWeight_ <= 0.0f) {
        throw std::invalid_argument(
            "TSDF voxel size, truncation distance, origin, and maximum weight must be valid");
    }
    voxels_.resize(checkedVoxelCount(width_, height_, depth_));
}

TsdfVoxel& TsdfVolume::at(std::size_t x, std::size_t y, std::size_t z) {
    if (x >= width_ || y >= height_ || z >= depth_) {
        throw std::out_of_range("TSDF voxel coordinates are outside the volume");
    }
    return voxels_[voxelIndex(x, y, z, width_, height_)];
}

const TsdfVoxel& TsdfVolume::at(std::size_t x,
                                std::size_t y,
                                std::size_t z) const {
    if (x >= width_ || y >= height_ || z >= depth_) {
        throw std::out_of_range("TSDF voxel coordinates are outside the volume");
    }
    return voxels_[voxelIndex(x, y, z, width_, height_)];
}

std::size_t fuseDepthFrame(TsdfVolume& volume,
                           std::span<const float> depth,
                           std::size_t width,
                           std::size_t height,
                           const Eigen::Matrix3f& intrinsics,
                           const Eigen::Matrix4f& cameraToWorld) {
    validateDepthMap(depth, width, height);
    if (!intrinsics.allFinite() || intrinsics(0, 0) <= 0.0f ||
        intrinsics(1, 1) <= 0.0f) {
        throw std::invalid_argument(
            "Camera intrinsics must be finite with positive focal lengths");
    }
    if (!cameraToWorld.allFinite() ||
        (cameraToWorld.row(3) - Eigen::RowVector4f(0.0f, 0.0f, 0.0f, 1.0f)).norm() >
            1e-4f) {
        throw std::invalid_argument("Camera pose must be a finite rigid transform");
    }

    const Eigen::Matrix3f rotation = cameraToWorld.block<3, 3>(0, 0);
    if ((rotation.transpose() * rotation - Eigen::Matrix3f::Identity()).norm() > 1e-3f ||
        std::abs(rotation.determinant() - 1.0f) > 1e-3f) {
        throw std::invalid_argument("Camera pose rotation must be orthonormal");
    }

    const Eigen::Matrix3f worldToCameraRotation = rotation.transpose();
    const Eigen::Vector3f cameraPosition = cameraToWorld.block<3, 1>(0, 3);
    const float fx = intrinsics(0, 0);
    const float fy = intrinsics(1, 1);
    const float cx = intrinsics(0, 2);
    const float cy = intrinsics(1, 2);
    const float truncationDistance = volume.truncationDistance();
    std::size_t updatedVoxelCount = 0;

    for (std::size_t z = 0; z < volume.depth(); ++z) {
        for (std::size_t y = 0; y < volume.height(); ++y) {
            for (std::size_t x = 0; x < volume.width(); ++x) {
                const Eigen::Vector3f worldPoint = volume.origin() + volume.voxelSize() *
                    Eigen::Vector3f(static_cast<float>(x) + 0.5f,
                                    static_cast<float>(y) + 0.5f,
                                    static_cast<float>(z) + 0.5f);
                const Eigen::Vector3f cameraPoint =
                    worldToCameraRotation * (worldPoint - cameraPosition);
                if (!cameraPoint.allFinite() || cameraPoint.z() <= 0.0f) {
                    continue;
                }

                const double projectedX =
                    static_cast<double>(fx) * cameraPoint.x() / cameraPoint.z() + cx;
                const double projectedY =
                    static_cast<double>(fy) * cameraPoint.y() / cameraPoint.z() + cy;
                if (!std::isfinite(projectedX) || !std::isfinite(projectedY) ||
                    projectedX < 0.0f || projectedY < 0.0f ||
                    projectedX >= static_cast<double>(width) ||
                    projectedY >= static_cast<double>(height)) {
                    continue;
                }
                const double roundedX = std::round(projectedX);
                const double roundedY = std::round(projectedY);
                if (roundedX >= static_cast<double>(width) ||
                    roundedY >= static_cast<double>(height)) {
                    continue;
                }
                const auto pixelX = static_cast<std::size_t>(roundedX);
                const auto pixelY = static_cast<std::size_t>(roundedY);

                const float measuredDepth = depth[pixelY * width + pixelX];
                if (!validDepth(measuredDepth)) {
                    continue;
                }
                const float signedDistance = measuredDepth - cameraPoint.z();
                if (signedDistance < -truncationDistance) {
                    continue;
                }

                const float observedDistance =
                    std::min(signedDistance / truncationDistance, 1.0f);
                TsdfVoxel& voxel = volume.at(x, y, z);
                if (voxel.weight >= volume.maximumWeight()) {
                    continue;
                }
                const float sampleWeight =
                    std::min(1.0f, volume.maximumWeight() - voxel.weight);
                const float newWeight = voxel.weight + sampleWeight;
                voxel.distance =
                    (voxel.distance * voxel.weight + observedDistance * sampleWeight) /
                    newWeight;
                voxel.weight = newWeight;
                ++updatedVoxelCount;
            }
        }
    }
    return updatedVoxelCount;
}

}  // namespace kinfu::cpu
