#include "kinfu/tum_dataset_source.h"
#include "kinfu/cpu/tsdf.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

kinfu::VolumeConfig makeVolumeConfig(const Eigen::Vector3i& resolution,
                                     float voxelSize,
                                     float truncation,
                                     const Eigen::Vector3f& origin,
                                     float maxWeight = 100.0f) {
    kinfu::VolumeConfig config;
    config.resolution = resolution;
    config.voxelSize = voxelSize;
    config.truncation = truncation;
    config.origin = origin;
    config.maxWeight = maxWeight;
    return config;
}

void writeTsdfSlice(const std::filesystem::path& path,
                    const kinfu::TsdfVolume& volume,
                    int ySlice) {
    constexpr std::size_t pixelsPerVoxel = 32;
    const Eigen::Vector3i& resolution = volume.config.resolution;
    require(ySlice >= 0 && ySlice < resolution.y(),
            "TSDF visualization slice is outside the volume");
    const std::size_t width = static_cast<std::size_t>(resolution.x()) * pixelsPerVoxel;
    const std::size_t height = static_cast<std::size_t>(resolution.z()) * pixelsPerVoxel;
    std::vector<unsigned char> pixels(width * height * 3, 0);
    for (int z = 0; z < resolution.z(); ++z) {
        for (int x = 0; x < resolution.x(); ++x) {
            const kinfu::Voxel& voxel = volume.at(x, ySlice, z);
            if (voxel.weight <= 0.0f) {
                continue;
            }
            const float distance = std::clamp(voxel.tsdf, -1.0f, 1.0f);
            const unsigned char red = static_cast<unsigned char>(
                255.0f * (distance < 0.0f ? 1.0f : 1.0f - distance));
            const unsigned char green = static_cast<unsigned char>(
                255.0f * (1.0f - std::abs(distance)));
            const unsigned char blue = static_cast<unsigned char>(
                255.0f * (distance > 0.0f ? 1.0f : 1.0f + distance));
            const std::size_t imageZ =
                static_cast<std::size_t>(resolution.z() - 1 - z);
            for (std::size_t pixelY = imageZ * pixelsPerVoxel;
                 pixelY < (imageZ + 1) * pixelsPerVoxel; ++pixelY) {
                for (std::size_t pixelX = static_cast<std::size_t>(x) * pixelsPerVoxel;
                     pixelX < static_cast<std::size_t>(x + 1) * pixelsPerVoxel;
                     ++pixelX) {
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
    const kinfu::DepthMap depth(5, 5, 1.0f);
    const kinfu::Intrinsics intrinsics{1.0f, 1.0f, 2.0f, 2.0f, 5, 5};
    kinfu::TsdfVolume volume(makeVolumeConfig(
        Eigen::Vector3i(3, 3, 5), 0.25f, 0.5f,
        Eigen::Vector3f(-0.5f, -0.5f, 0.5f)));

    const std::size_t updated = kinfu::cpu::integrateDepth(
        volume, depth, intrinsics, kinfu::Pose::Identity());
    require(updated == 36, "Plane fusion updated an unexpected number of voxels");
    require(std::abs(volume.at(1, 1, 0).tsdf - 0.75f) < 1e-6f &&
                std::abs(volume.at(1, 1, 0).weight - 1.0f) < 1e-6f,
            "Voxel in front of the surface has an incorrect positive TSDF");
    require(std::abs(volume.at(1, 1, 2).tsdf + 0.25f) < 1e-6f,
            "Voxel behind the surface has an incorrect negative TSDF");
    require(volume.at(1, 1, 4).weight == 0.0f &&
                volume.at(1, 1, 4).tsdf == 1.0f,
            "Voxel behind the truncation band was incorrectly fused");

    const kinfu::DepthMap secondDepth(5, 5, 1.1f);
    kinfu::cpu::integrateDepth(
        volume, secondDepth, intrinsics, kinfu::Pose::Identity());
    require(std::abs(volume.at(1, 1, 2).tsdf + 0.15f) < 1e-6f &&
                std::abs(volume.at(1, 1, 2).weight - 2.0f) < 1e-6f,
            "Repeated observations were not averaged into the TSDF");
    writeTsdfSlice(outputDirectory / "synthetic_tsdf_xz.png", volume, 1);
}

void testPoseTransformAndInvalidDepth() {
    const kinfu::Intrinsics intrinsics{1.0f, 1.0f, 0.0f, 0.0f, 1, 1};
    kinfu::Pose cameraToWorld = kinfu::Pose::Identity();
    cameraToWorld(2, 3) = 0.25f;
    kinfu::TsdfVolume volume(makeVolumeConfig(
        Eigen::Vector3i(1, 1, 1), 0.2f, 0.5f,
        Eigen::Vector3f(-0.1f, -0.1f, 0.9f)));
    const kinfu::DepthMap validDepth(1, 1, 1.0f);
    kinfu::cpu::integrateDepth(volume, validDepth, intrinsics, cameraToWorld);
    require(std::abs(volume.at(0, 0, 0).tsdf - 0.5f) < 1e-6f,
            "Fusion did not transform voxels from world space into camera space");

    const std::array<float, 4> invalidDepths{0.0f, -1.0f,
        std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()};
    for (float invalidDepth : invalidDepths) {
        kinfu::TsdfVolume invalidVolume(makeVolumeConfig(
            Eigen::Vector3i(1, 1, 1), 0.2f, 0.5f,
            Eigen::Vector3f(-0.1f, -0.1f, 0.9f)));
        const kinfu::DepthMap invalidDepthMap(1, 1, invalidDepth);
        const std::size_t updated = kinfu::cpu::integrateDepth(
            invalidVolume, invalidDepthMap, intrinsics, cameraToWorld);
        require(updated == 0 && invalidVolume.at(0, 0, 0).weight == 0.0f,
                "Invalid depth was fused into the volume");
    }

    kinfu::TsdfVolume outsideImageVolume(makeVolumeConfig(
        Eigen::Vector3i(1, 1, 1), 0.2f, 0.5f,
        Eigen::Vector3f(0.9f, -0.1f, 0.9f)));
    require(kinfu::cpu::integrateDepth(
                outsideImageVolume, validDepth, intrinsics,
                kinfu::Pose::Identity()) == 0 &&
                outsideImageVolume.at(0, 0, 0).weight == 0.0f,
            "Voxel projected outside the depth image was fused");
}

void testMaximumWeightCap() {
    const kinfu::Intrinsics intrinsics{1.0f, 1.0f, 0.0f, 0.0f, 1, 1};
    kinfu::TsdfVolume volume(makeVolumeConfig(
        Eigen::Vector3i(1, 1, 1), 0.2f, 0.5f,
        Eigen::Vector3f(-0.1f, -0.1f, 0.9f), 1.5f));
    const kinfu::DepthMap depth(1, 1, 1.0f);
    for (int i = 0; i < 3; ++i) {
        kinfu::cpu::integrateDepth(
            volume, depth, intrinsics, kinfu::Pose::Identity());
    }
    require(std::abs(volume.at(0, 0, 0).weight - 1.5f) < 1e-6f,
            "TSDF observation weight exceeded its configured maximum");
    const float cappedDistance = volume.at(0, 0, 0).tsdf;
    const kinfu::DepthMap differentDepth(1, 1, 1.2f);
    require(kinfu::cpu::integrateDepth(
                volume, differentDepth, intrinsics, kinfu::Pose::Identity()) == 0 &&
                volume.at(0, 0, 0).tsdf == cappedDistance,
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

    kinfu::TumDatasetSource source;
    require(source.open(datasetDirectory.string()),
            "TumDatasetSource failed to open the TUM ground-truth sequence");
    kinfu::Frame frame;
    require(source.next(frame), "Could not load the first TUM RGB-D frame");
    require(frame.groundTruth.has_value(),
            "The first TUM frame does not have a ground-truth pose");
    const kinfu::Pose firstPose = *frame.groundTruth;
    require(firstPose.allFinite() && firstPose.block<3, 1>(0, 3).x() > 0.0f,
            "Ground-truth camera-to-world pose was not loaded in world coordinates");

    constexpr int volumeResolution = 64;
    constexpr float voxelSize = 0.05f;
    constexpr float volumeExtent = volumeResolution * voxelSize;
    const Eigen::Vector3f sceneCenter = firstPose.block<3, 1>(0, 3) +
        firstPose.block<3, 1>(0, 2) * 1.5f;
    kinfu::TsdfVolume volume(makeVolumeConfig(
        Eigen::Vector3i::Constant(volumeResolution), voxelSize, 0.1f,
        sceneCenter - Eigen::Vector3f::Constant(volumeExtent * 0.5f)));

    float totalWeight = 0.0f;
    for (int frameIndex = 0; frameIndex < 10; ++frameIndex) {
        if (frameIndex > 0) {
            require(source.next(frame),
                    "Could not load TUM RGB-D frame " + std::to_string(frameIndex));
        }
        require(frame.groundTruth.has_value(),
                "TUM RGB-D frame has no nearby ground-truth pose at index " +
                    std::to_string(frameIndex));
        const std::size_t updated = kinfu::cpu::integrateDepth(
            volume, frame.depth, source.intrinsics(), *frame.groundTruth);
        require(updated > 0,
                "Ground-truth pose did not fuse any voxels for frame " +
                    std::to_string(frameIndex));

        float frameTotalWeight = 0.0f;
        for (const kinfu::Voxel& voxel : volume.voxels) {
            frameTotalWeight += voxel.weight;
        }
        require(frameTotalWeight > totalWeight,
                "Sequential ground-truth frame did not add observations to the volume");
        totalWeight = frameTotalWeight;
    }
    writeTsdfSlice(outputDirectory / "dataset_tsdf_xz.png", volume,
                   volume.config.resolution.y() / 2);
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
