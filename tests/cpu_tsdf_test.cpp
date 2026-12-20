#include "kinfu/VirtualSensor.h"
#include "kinfu/cpu/tsdf.h"

#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void testSyntheticPlaneFusion() {
    constexpr std::size_t width = 5;
    constexpr std::size_t height = 5;
    const Eigen::Matrix3f intrinsics =
        (Eigen::Matrix3f() << 1.0f, 0.0f, 2.0f,
         0.0f, 1.0f, 2.0f,
         0.0f, 0.0f, 1.0f).finished();
    const std::vector<float> depth(width * height, 1.0f);
    kinfu::cpu::TsdfVolume volume(
        3, 3, 5, 0.25f, 0.5f, Eigen::Vector3f(-0.5f, -0.5f, 0.5f));

    const std::size_t updated = kinfu::cpu::fuseDepthFrame(
        volume, depth, width, height, intrinsics, Eigen::Matrix4f::Identity());
    require(updated == 36, "Plane fusion updated an unexpected number of voxels");
    require(std::abs(volume.at(1, 1, 0).distance - 0.75f) < 1e-6f &&
                std::abs(volume.at(1, 1, 0).weight - 1.0f) < 1e-6f,
            "Voxel in front of the surface has an incorrect positive TSDF");
    require(std::abs(volume.at(1, 1, 2).distance + 0.25f) < 1e-6f,
            "Voxel behind the surface has an incorrect negative TSDF");
    require(volume.at(1, 1, 4).weight == 0.0f &&
                volume.at(1, 1, 4).distance == 1.0f,
            "Voxel behind the truncation band was incorrectly fused");

    const std::vector<float> secondDepth(width * height, 1.1f);
    kinfu::cpu::fuseDepthFrame(
        volume, secondDepth, width, height, intrinsics, Eigen::Matrix4f::Identity());
    require(std::abs(volume.at(1, 1, 2).distance + 0.15f) < 1e-6f &&
                std::abs(volume.at(1, 1, 2).weight - 2.0f) < 1e-6f,
            "Repeated observations were not averaged into the TSDF");
}

void testPoseTransformAndInvalidDepth() {
    const Eigen::Matrix3f intrinsics = Eigen::Matrix3f::Identity();
    Eigen::Matrix4f cameraToWorld = Eigen::Matrix4f::Identity();
    cameraToWorld(2, 3) = 0.25f;
    kinfu::cpu::TsdfVolume volume(
        1, 1, 1, 0.2f, 0.5f, Eigen::Vector3f(-0.1f, -0.1f, 0.9f));
    const std::vector<float> validDepth{1.0f};
    kinfu::cpu::fuseDepthFrame(volume, validDepth, 1, 1, intrinsics, cameraToWorld);
    require(std::abs(volume.at(0, 0, 0).distance - 0.5f) < 1e-6f,
            "Fusion did not transform voxels from world space into camera space");

    kinfu::cpu::TsdfVolume invalidVolume(
        1, 1, 1, 0.2f, 0.5f, Eigen::Vector3f(-0.1f, -0.1f, 0.9f));
    const std::vector<float> invalidDepth{std::numeric_limits<float>::quiet_NaN()};
    const std::size_t updated = kinfu::cpu::fuseDepthFrame(
        invalidVolume, invalidDepth, 1, 1, intrinsics, cameraToWorld);
    require(updated == 0 && invalidVolume.at(0, 0, 0).weight == 0.0f,
            "Invalid depth was fused into the volume");
}

void testMaximumWeightCap() {
    const Eigen::Matrix3f intrinsics = Eigen::Matrix3f::Identity();
    kinfu::cpu::TsdfVolume volume(
        1, 1, 1, 0.2f, 0.5f, Eigen::Vector3f(-0.1f, -0.1f, 0.9f), 1.5f);
    const std::vector<float> depth{1.0f};
    for (int i = 0; i < 3; ++i) {
        kinfu::cpu::fuseDepthFrame(
            volume, depth, 1, 1, intrinsics, Eigen::Matrix4f::Identity());
    }
    require(std::abs(volume.at(0, 0, 0).weight - 1.5f) < 1e-6f,
            "TSDF observation weight exceeded its configured maximum");
}

void testGroundTruthSequence() {
    const std::filesystem::path datasetDirectory =
        std::filesystem::path(KINFU_SOURCE_DIR) / "data" /
        "rgbd_dataset_freiburg1_xyz";
    if (!std::filesystem::exists(datasetDirectory / "depth.txt")) {
        std::cout << "Local TUM dataset is not present; skipping ground-truth fusion check.\n";
        return;
    }

    VirtualSensor sensor;
    require(sensor.init(datasetDirectory.string()),
            "VirtualSensor failed to initialize the TUM ground-truth sequence");
    require(sensor.processNextFrame(), "Could not load the first TUM RGB-D frame");
    const Eigen::Matrix4f firstPose = sensor.getTrajectory();
    require(firstPose.allFinite() && firstPose.block<3, 1>(0, 3).x() > 0.0f,
            "Ground-truth camera-to-world pose was not loaded in world coordinates");

    constexpr std::size_t volumeResolution = 64;
    constexpr float voxelSize = 0.05f;
    constexpr float volumeExtent = volumeResolution * voxelSize;
    const Eigen::Vector3f sceneCenter = firstPose.block<3, 1>(0, 3) +
        firstPose.block<3, 1>(0, 2) * 1.5f;
    kinfu::cpu::TsdfVolume volume(
        volumeResolution, volumeResolution, volumeResolution, voxelSize, 0.1f,
        sceneCenter - Eigen::Vector3f::Constant(volumeExtent * 0.5f));

    float totalWeight = 0.0f;
    for (std::size_t frameIndex = 0; frameIndex < 3; ++frameIndex) {
        if (frameIndex != 0) {
            require(sensor.processNextFrame(),
                    "Could not load TUM RGB-D frame " + std::to_string(frameIndex));
        }
        const std::size_t updated = kinfu::cpu::fuseDepthFrame(
            volume,
            std::span<const float>(sensor.getDepth(),
                                   sensor.getDepthImageWidth() * sensor.getDepthImageHeight()),
            sensor.getDepthImageWidth(), sensor.getDepthImageHeight(),
            sensor.getDepthIntrinsics(), sensor.getTrajectory());
        require(updated > 0,
                "Ground-truth pose did not fuse any voxels for frame " +
                    std::to_string(frameIndex));

        float frameTotalWeight = 0.0f;
        for (std::size_t z = 0; z < volume.depth(); ++z) {
            for (std::size_t y = 0; y < volume.height(); ++y) {
                for (std::size_t x = 0; x < volume.width(); ++x) {
                    frameTotalWeight += volume.at(x, y, z).weight;
                }
            }
        }
        require(frameTotalWeight > totalWeight,
                "Sequential ground-truth frame did not add observations to the volume");
        totalWeight = frameTotalWeight;
    }
}

}  // namespace

int main() {
    try {
        testSyntheticPlaneFusion();
        testPoseTransformAndInvalidDepth();
        testMaximumWeightCap();
        testGroundTruthSequence();
        std::cout << "CPU TSDF tests passed.\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "CPU TSDF test failed: " << error.what() << '\n';
        return 1;
    }
}
