#pragma once

#include <Eigen/Core>

#include <cstddef>
#include <span>
#include <vector>

namespace kinfu::cpu {

struct TsdfVoxel {
    float distance = 1.0f;
    float weight = 0.0f;
};

class TsdfVolume {
public:
    TsdfVolume(std::size_t width,
               std::size_t height,
               std::size_t depth,
               float voxelSize,
               float truncationDistance,
               Eigen::Vector3f origin = Eigen::Vector3f::Zero(),
               float maximumWeight = 100.0f);

    std::size_t width() const noexcept { return width_; }
    std::size_t height() const noexcept { return height_; }
    std::size_t depth() const noexcept { return depth_; }
    float voxelSize() const noexcept { return voxelSize_; }
    float truncationDistance() const noexcept { return truncationDistance_; }
    float maximumWeight() const noexcept { return maximumWeight_; }
    const Eigen::Vector3f& origin() const noexcept { return origin_; }

    TsdfVoxel& at(std::size_t x, std::size_t y, std::size_t z);
    const TsdfVoxel& at(std::size_t x, std::size_t y, std::size_t z) const;

private:
    std::size_t width_;
    std::size_t height_;
    std::size_t depth_;
    float voxelSize_;
    float truncationDistance_;
    Eigen::Vector3f origin_;
    float maximumWeight_;
    std::vector<TsdfVoxel> voxels_;
};

// Integrates one depth image using a camera-to-world rigid transform. Depths
// are in meters; voxels are stored with x varying fastest.
std::size_t fuseDepthFrame(TsdfVolume& volume,
                           std::span<const float> depth,
                           std::size_t width,
                           std::size_t height,
                           const Eigen::Matrix3f& intrinsics,
                           const Eigen::Matrix4f& cameraToWorld);

}  // namespace kinfu::cpu
