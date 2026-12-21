#include "kinfu/VirtualSensor.h"
#include "kinfu/cpu/tsdf.h"

#include <stb_image_write.h>

#include <algorithm>
#include <array>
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

void writeTsdfSlice(const std::filesystem::path& path,
                    const kinfu::cpu::TsdfVolume& volume,
                    std::size_t ySlice) {
    constexpr std::size_t pixelsPerVoxel = 32;
    require(ySlice < volume.height(), "TSDF visualization slice is outside the volume");
    const std::size_t width = volume.width() * pixelsPerVoxel;
    const std::size_t height = volume.depth() * pixelsPerVoxel;
    std::vector<unsigned char> pixels(width * height * 3, 0);
    for (std::size_t z = 0; z < volume.depth(); ++z) {
        for (std::size_t x = 0; x < volume.width(); ++x) {
            const kinfu::cpu::TsdfVoxel& voxel = volume.at(x, ySlice, z);
            if (voxel.weight <= 0.0f) {
                continue;
            }
            const float distance = std::clamp(voxel.distance, -1.0f, 1.0f);
            const unsigned char red = static_cast<unsigned char>(
                255.0f * (distance < 0.0f ? 1.0f : 1.0f - distance));
            const unsigned char green = static_cast<unsigned char>(
                255.0f * (1.0f - std::abs(distance)));
            const unsigned char blue = static_cast<unsigned char>(
                255.0f * (distance > 0.0f ? 1.0f : 1.0f + distance));
            const std::size_t imageZ = volume.depth() - 1 - z;
            for (std::size_t pixelY = imageZ * pixelsPerVoxel;
                 pixelY < (imageZ + 1) * pixelsPerVoxel; ++pixelY) {
                for (std::size_t pixelX = x * pixelsPerVoxel;
                     pixelX < (x + 1) * pixelsPerVoxel; ++pixelX) {
                    const std::size_t index = (pixelY * width + pixelX) * 3;
                    pixels[index] = red;
                    pixels[index + 1] = green;
                    pixels[index + 2] = blue;
                }
            }
        }
    }

    require(stbi_write_png(path.string().c_str(), static_cast<int>(width),
                           static_cast<int>(height), 3, pixels.data(),
                           static_cast<int>(width * 3)) != 0,
            "Failed to write TSDF visualization: " + path.string());
}

void testSyntheticPlaneFusion(const std::filesystem::path& outputDirectory) {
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
    writeTsdfSlice(outputDirectory / "synthetic_tsdf_xz.png", volume, 1);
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

    const std::array<float, 4> invalidDepths{
        0.0f, -1.0f, std::numeric_limits<float>::quiet_NaN(),
        std::numeric_limits<float>::infinity()};
    for (float invalidDepth : invalidDepths) {
        kinfu::cpu::TsdfVolume invalidVolume(
            1, 1, 1, 0.2f, 0.5f, Eigen::Vector3f(-0.1f, -0.1f, 0.9f));
        const std::size_t updated = kinfu::cpu::fuseDepthFrame(
            invalidVolume, std::span<const float>(&invalidDepth, 1), 1, 1,
            intrinsics, cameraToWorld);
        require(updated == 0 && invalidVolume.at(0, 0, 0).weight == 0.0f,
                "Invalid depth was fused into the volume");
    }

    kinfu::cpu::TsdfVolume outsideImageVolume(
        1, 1, 1, 0.2f, 0.5f, Eigen::Vector3f(0.9f, -0.1f, 0.9f));
    require(kinfu::cpu::fuseDepthFrame(
                outsideImageVolume, validDepth, 1, 1, intrinsics,
                Eigen::Matrix4f::Identity()) == 0 &&
                outsideImageVolume.at(0, 0, 0).weight == 0.0f,
            "Voxel projected outside the depth image was fused");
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
    const float cappedDistance = volume.at(0, 0, 0).distance;
    const std::vector<float> differentDepth{1.2f};
    require(kinfu::cpu::fuseDepthFrame(
                volume, differentDepth, 1, 1, intrinsics,
                Eigen::Matrix4f::Identity()) == 0 &&
                volume.at(0, 0, 0).distance == cappedDistance,
            "Capped TSDF voxel accepted another observation");
}

void testGroundTruthSequence(const std::filesystem::path& outputDirectory) {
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
    writeTsdfSlice(outputDirectory / "dataset_tsdf_xz.png", volume,
                   volume.height() / 2);
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const std::filesystem::path outputDirectory =
            argc > 1 ? argv[1] : "tsdf_visuals";
        std::filesystem::create_directories(outputDirectory);
        testSyntheticPlaneFusion(outputDirectory);
        testPoseTransformAndInvalidDepth();
        testMaximumWeightCap();
        testGroundTruthSequence(outputDirectory);
        std::cout << "CPU TSDF tests passed.\n"
                  << "TSDF visualizations written to "
                  << std::filesystem::absolute(outputDirectory).string() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "CPU TSDF test failed: " << error.what() << '\n';
        return 1;
    }
}
