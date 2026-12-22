#include "kinfu/cpu/tsdf.h"

#include <algorithm>
#include <cmath>

namespace kinfu::cpu {

std::size_t integrateDepth(TsdfVolume& volume,
                           const DepthMap& depth,
                           const Intrinsics& intrinsics,
                           const Pose& cameraToWorld) {
    requireConsistent(depth, "Depth map");
    validate(intrinsics);
    validateRigid(cameraToWorld);

    const int width = depth.width;
    const int height = depth.height;
    const Eigen::Matrix3f worldToCameraRotation = cameraToWorld.block<3, 3>(0, 0).transpose();
    const Eigen::Vector3f cameraPosition = cameraToWorld.block<3, 1>(0, 3);
    const float fx = intrinsics.fx;
    const float fy = intrinsics.fy;
    const float cx = intrinsics.cx;
    const float cy = intrinsics.cy;

    const VolumeConfig& config = volume.config;
    const float truncationDistance = config.truncation;
    std::size_t updatedVoxelCount = 0;

    for (int z = 0; z < config.resolution.z(); ++z) {
        for (int y = 0; y < config.resolution.y(); ++y) {
            for (int x = 0; x < config.resolution.x(); ++x) {
                const Eigen::Vector3f worldPoint = config.origin + config.voxelSize *
                    Eigen::Vector3f(static_cast<float>(x) + 0.5f,
                                    static_cast<float>(y) + 0.5f,
                                    static_cast<float>(z) + 0.5f);
                const Eigen::Vector3f cameraPoint = worldToCameraRotation * (worldPoint - cameraPosition);
                if (!cameraPoint.allFinite() || cameraPoint.z() <= 0.0f) {
                    continue;
                }

                const double projectedX = static_cast<double>(fx) * cameraPoint.x() / cameraPoint.z() + cx;
                const double projectedY = static_cast<double>(fy) * cameraPoint.y() / cameraPoint.z() + cy;
                if (!std::isfinite(projectedX) || !std::isfinite(projectedY) ||
                    projectedX < 0.0f || projectedY < 0.0f ||
                    projectedX >= static_cast<double>(width) ||
                    projectedY >= static_cast<double>(height)) {
                    continue;
                }
                const double roundedX = std::round(projectedX);
                const double roundedY = std::round(projectedY);
                if (roundedX >= static_cast<double>(width) || roundedY >= static_cast<double>(height)) {
                    continue;
                }
                const auto pixelX = static_cast<int>(roundedX);
                const auto pixelY = static_cast<int>(roundedY);

                const float measuredDepth = depth.at(pixelX, pixelY);
                if (!isValidDepth(measuredDepth)) {
                    continue;
                }
                const float signedDistance = measuredDepth - cameraPoint.z();
                if (signedDistance < -truncationDistance) {
                    continue;
                }

                const float observedDistance = std::min(signedDistance / truncationDistance, 1.0f);
                Voxel& voxel = volume.voxels[volume.index(x, y, z)];
                if (voxel.weight >= config.maxWeight) {
                    continue;
                }
                const float sampleWeight = std::min(1.0f, config.maxWeight - voxel.weight);
                const float newWeight = voxel.weight + sampleWeight;
                voxel.tsdf = (voxel.tsdf * voxel.weight + observedDistance * sampleWeight) / newWeight;
                voxel.weight = newWeight;
                ++updatedVoxelCount;
            }
        }
    }
    return updatedVoxelCount;
}

}  // namespace kinfu::cpu
