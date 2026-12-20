#include "kinfu/cpu/preprocessing.h"

#include <stb_image_write.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using kinfu::cpu::DepthMap;
using kinfu::cpu::FrameLevel;
using kinfu::cpu::VectorMap;

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void writeDepthImage(const std::filesystem::path& path,
                     const DepthMap& depth,
                     std::size_t width,
                     std::size_t height,
                     float minimum,
                     float maximum) {
    std::vector<unsigned char> pixels(depth.size() * 3);
    for (std::size_t i = 0; i < depth.size(); ++i) {
        const float value = depth[i];
        std::array<unsigned char, 3> pixel{};
        if (!std::isfinite(value)) {
            pixel = {255, 0, 255};
        } else {
            const float normalized = std::clamp((value - minimum) / (maximum - minimum),
                                                0.0f, 1.0f);
            const auto intensity =
                static_cast<unsigned char>(255.0f * (1.0f - normalized));
            pixel = {intensity, intensity, intensity};
        }
        std::copy(pixel.begin(), pixel.end(), pixels.begin() +
                  static_cast<std::ptrdiff_t>(3 * i));
    }
    require(stbi_write_png(path.string().c_str(), static_cast<int>(width),
                           static_cast<int>(height), 3, pixels.data(),
                           static_cast<int>(width * 3)) != 0,
            "Failed to write visual confirmation image: " + path.string());
}

void writeNormalImage(const std::filesystem::path& path,
                      const VectorMap& normals,
                      std::size_t width,
                      std::size_t height) {
    std::vector<unsigned char> pixels(normals.size() * 3);
    for (std::size_t i = 0; i < normals.size(); ++i) {
        const Eigen::Vector3f& normal = normals[i];
        std::array<unsigned char, 3> pixel{};
        if (!normal.allFinite()) {
            pixel = {255, 0, 255};
        } else {
            const Eigen::Vector3f color = (normal.array() * 0.5f + 0.5f) * 255.0f;
            pixel = {static_cast<unsigned char>(color.x()),
                     static_cast<unsigned char>(color.y()),
                     static_cast<unsigned char>(color.z())};
        }
        std::copy(pixel.begin(), pixel.end(), pixels.begin() +
                  static_cast<std::ptrdiff_t>(3 * i));
    }
    require(stbi_write_png(path.string().c_str(), static_cast<int>(width),
                           static_cast<int>(height), 3, pixels.data(),
                           static_cast<int>(width * 3)) != 0,
            "Failed to write visual confirmation image: " + path.string());
}

std::pair<std::size_t, std::size_t> writeOffMesh(
    const std::filesystem::path& path,
    const FrameLevel& frame,
    float edgeThreshold) {
    const std::size_t pixelCount = frame.width * frame.height;
    require(frame.width > 1 && frame.height > 1 &&
                frame.vertices.size() == pixelCount,
            "Cannot export malformed vertex map to OFF");

    const std::size_t invalidIndex = std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> vertexIndices(pixelCount, invalidIndex);
    std::size_t validVertexCount = 0;
    for (std::size_t i = 0; i < pixelCount; ++i) {
        if (frame.vertices[i].allFinite()) {
            vertexIndices[i] = validVertexCount++;
        }
    }

    std::vector<std::array<std::size_t, 3>> faces;
    faces.reserve((frame.width - 1) * (frame.height - 1) * 2);
    const auto addFaceIfContinuous = [&](std::size_t a, std::size_t b, std::size_t c) {
        if (vertexIndices[a] == invalidIndex || vertexIndices[b] == invalidIndex ||
            vertexIndices[c] == invalidIndex) {
            return;
        }
        const Eigen::Vector3f& va = frame.vertices[a];
        const Eigen::Vector3f& vb = frame.vertices[b];
        const Eigen::Vector3f& vc = frame.vertices[c];
        if ((va - vb).norm() < edgeThreshold &&
            (va - vc).norm() < edgeThreshold &&
            (vb - vc).norm() < edgeThreshold) {
            faces.push_back(
                {vertexIndices[a], vertexIndices[b], vertexIndices[c]});
        }
    };

    for (std::size_t y = 0; y + 1 < frame.height; ++y) {
        for (std::size_t x = 0; x + 1 < frame.width; ++x) {
            const std::size_t topLeft = y * frame.width + x;
            const std::size_t bottomLeft = topLeft + frame.width;
            const std::size_t topRight = topLeft + 1;
            const std::size_t bottomRight = bottomLeft + 1;
            addFaceIfContinuous(topLeft, bottomLeft, topRight);
            addFaceIfContinuous(bottomLeft, bottomRight, topRight);
        }
    }

    std::ofstream output(path);
    require(output.good(), "Cannot write OFF mesh: " + path.string());
    output << "OFF\n" << validVertexCount << ' ' << faces.size() << " 0\n";
    output << std::setprecision(std::numeric_limits<float>::max_digits10);
    for (const Eigen::Vector3f& vertex : frame.vertices) {
        if (vertex.allFinite()) {
            output << vertex.x() << ' ' << vertex.y() << ' ' << vertex.z() << '\n';
        }
    }
    for (const auto& face : faces) {
        output << "3 " << face[0] << ' ' << face[1] << ' ' << face[2] << '\n';
    }
    require(output.good(), "Failed while writing OFF mesh: " + path.string());
    output.close();

    std::ifstream verification(path);
    std::string signature;
    std::size_t writtenVertexCount = 0;
    std::size_t writtenFaceCount = 0;
    std::size_t edgeCount = 0;
    require(static_cast<bool>(verification >> signature >> writtenVertexCount >>
                              writtenFaceCount >> edgeCount) &&
                signature == "OFF" && writtenVertexCount == validVertexCount &&
                writtenFaceCount == faces.size(),
            "OFF header or counts are invalid: " + path.string());
    for (std::size_t i = 0; i < writtenVertexCount; ++i) {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        require(static_cast<bool>(verification >> x >> y >> z) &&
                    std::isfinite(x) && std::isfinite(y) && std::isfinite(z),
                "OFF mesh contains an invalid vertex: " + path.string());
    }
    for (std::size_t i = 0; i < writtenFaceCount; ++i) {
        std::size_t faceSize = 0;
        std::array<std::size_t, 3> indices{};
        require(static_cast<bool>(verification >> faceSize >> indices[0] >>
                                  indices[1] >> indices[2]) &&
                    faceSize == 3 && indices[0] < writtenVertexCount &&
                    indices[1] < writtenVertexCount &&
                    indices[2] < writtenVertexCount,
                "OFF mesh contains an invalid triangle: " + path.string());
    }
    return {validVertexCount, faces.size()};
}

void testBilateralFilterAndVisuals(const std::filesystem::path& outputDirectory) {
    constexpr std::size_t width = 64;
    constexpr std::size_t height = 48;
    DepthMap noisyDepth(width * height);
    for (std::size_t y = 0; y < height; ++y) {
        for (std::size_t x = 0; x < width; ++x) {
            const int noiseStep = static_cast<int>((x * 17 + y * 23) % 5) - 2;
            const float edgeOffset = x >= width / 2 ? 0.3f : 0.0f;
            noisyDepth[y * width + x] =
                1.5f + 0.001f * static_cast<float>(x) + edgeOffset +
                0.0015f * static_cast<float>(y) + 0.012f * static_cast<float>(noiseStep);
        }
    }
    noisyDepth[(height / 2) * width + width / 4] = kinfu::cpu::invalidDepth;

    const DepthMap filtered =
        kinfu::cpu::bilateralFilter(noisyDepth, width, height);
    require(filtered.size() == noisyDepth.size(), "Bilateral filter changed map size");
    require(!std::isfinite(filtered[(height / 2) * width + width / 4]),
            "Bilateral filter should preserve invalid center pixels");

    double inputError = 0.0;
    double filteredError = 0.0;
    std::size_t comparedPixels = 0;
    for (std::size_t y = 5; y + 5 < height; ++y) {
        for (std::size_t x = 5; x < width / 2 - 5; ++x) {
            const float expected = 1.5f + 0.001f * static_cast<float>(x) +
                                   0.0015f * static_cast<float>(y);
            const std::size_t index = y * width + x;
            if (!std::isfinite(noisyDepth[index]) || !std::isfinite(filtered[index])) {
                continue;
            }
            inputError += std::abs(noisyDepth[index] - expected);
            filteredError += std::abs(filtered[index] - expected);
            ++comparedPixels;
        }
    }
    require(comparedPixels > 0 && filteredError < inputError,
            "Bilateral filtering did not reduce synthetic depth error (input=" +
                std::to_string(inputError) + ", filtered=" +
                std::to_string(filteredError) + ")");

    const Eigen::Matrix3f intrinsics =
        (Eigen::Matrix3f() << 60.0f, 0.0f, 31.5f,
         0.0f, 60.0f, 23.5f,
         0.0f, 0.0f, 1.0f).finished();
    const VectorMap vertices =
        kinfu::cpu::createVertexMap(filtered, width, height, intrinsics);
    const VectorMap normals = kinfu::cpu::createNormalMap(
        filtered, vertices, width, height);

    std::filesystem::create_directories(outputDirectory);
    writeDepthImage(outputDirectory / "depth_input.png", noisyDepth,
                    width, height, 1.45f, 1.9f);
    writeDepthImage(outputDirectory / "depth_filtered.png", filtered,
                    width, height, 1.45f, 1.9f);
    writeNormalImage(outputDirectory / "normal_map.png", normals, width, height);
}

void testDownsampleAndPyramid() {
    const std::array<float, 15> depth{
        1.0f, 1.0f, 2.0f, 2.0f, 3.0f,
        1.0f, 1.0f, 2.0f, 2.0f, 3.0f,
        4.0f, 4.0f, kinfu::cpu::invalidDepth, 4.0f, 5.0f};
    const DepthMap downsampled = kinfu::cpu::downsampleDepth(depth, 5, 3);
    require(downsampled.size() == 6, "Odd-sized depth downsample has wrong dimensions");
    require(downsampled[0] == 1.0f && downsampled[1] == 2.0f &&
                downsampled[2] == 3.0f,
            "Depth downsample averaged the wrong 2x2 samples");
    require(downsampled[3] == 4.0f && downsampled[4] == 4.0f &&
                downsampled[5] == 5.0f,
            "Depth downsample did not ignore invalid samples or retain odd edges");

    DepthMap plane(25, 2.0f);
    const Eigen::Matrix3f intrinsics =
        (Eigen::Matrix3f() << 2.0f, 0.0f, 2.0f,
         0.0f, 2.0f, 2.0f,
         0.0f, 0.0f, 1.0f).finished();
    const std::vector<FrameLevel> levels =
        kinfu::cpu::buildFramePyramid(plane, 5, 5, intrinsics, 3);
    require(levels.size() == 3, "Pyramid has the wrong number of levels");
    require(levels[0].width == 5 && levels[0].height == 5 &&
                levels[1].width == 3 && levels[1].height == 3 &&
                levels[2].width == 2 && levels[2].height == 2,
            "Pyramid dimensions are incorrect");
    require(std::abs(levels[1].intrinsics(0, 0) - 1.0f) < 1e-6f &&
                std::abs(levels[1].intrinsics(0, 2) - 0.75f) < 1e-6f,
            "Pyramid intrinsics were not scaled with pixel centers");
}

void testVertexAndNormalMaps() {
    constexpr std::size_t width = 5;
    constexpr std::size_t height = 5;
    const DepthMap depth(width * height, 2.0f);
    const Eigen::Matrix3f intrinsics =
        (Eigen::Matrix3f() << 2.0f, 0.0f, 2.0f,
         0.0f, 2.0f, 2.0f,
         0.0f, 0.0f, 1.0f).finished();
    const VectorMap vertices =
        kinfu::cpu::createVertexMap(depth, width, height, intrinsics);
    require((vertices[2 * width + 2] - Eigen::Vector3f(0.0f, 0.0f, 2.0f)).norm() <
                1e-6f,
            "Vertex projection at the principal point is incorrect");

    const VectorMap normals =
        kinfu::cpu::createNormalMap(depth, vertices, width, height);
    require((normals[2 * width + 2] - Eigen::Vector3f(0.0f, 0.0f, -1.0f)).norm() <
                1e-6f,
            "Flat plane normal should face the camera");
    require(!normals[0].allFinite(), "Normal map border should be invalid");

    DepthMap withHole = depth;
    withHole[2 * width + 1] = kinfu::cpu::invalidDepth;
    const VectorMap holeVertices =
        kinfu::cpu::createVertexMap(withHole, width, height, intrinsics);
    const VectorMap holeNormals = kinfu::cpu::createNormalMap(
        withHole, holeVertices, width, height);
    require(!holeNormals[2 * width + 2].allFinite(),
            "Normal should be invalid next to an invalid depth sample");
}

void testVirtualSensorIntegration(const std::filesystem::path& outputDirectory) {
    const std::filesystem::path datasetDirectory =
        std::filesystem::path(KINFU_SOURCE_DIR) / "data" /
        "rgbd_dataset_freiburg1_xyz";
    if (!std::filesystem::exists(datasetDirectory / "depth.txt")) {
        std::cout << "Local TUM dataset is not present; skipping sensor integration check.\n";
        return;
    }

    VirtualSensor sensor;
    require(sensor.init(datasetDirectory.string()), "VirtualSensor failed to initialize dataset");
    for (std::size_t frameIndex = 0; frameIndex < 2; ++frameIndex) {
        require(sensor.processNextFrame(),
                "VirtualSensor failed to load dataset frame " +
                    std::to_string(frameIndex));
        const std::vector<FrameLevel> levels =
            kinfu::cpu::buildFramePyramid(sensor, 3);
        require(levels.size() == 3 &&
                    levels[0].width == sensor.getDepthImageWidth() &&
                    levels[0].height == sensor.getDepthImageHeight(),
                "Sensor-driven pyramid dimensions do not match the depth frame");

        const std::size_t validVertexCount = static_cast<std::size_t>(
            std::count_if(levels[0].vertices.begin(), levels[0].vertices.end(),
                          [](const Eigen::Vector3f& vertex) {
                              return vertex.allFinite();
                          }));
        const std::size_t validNormalCount = static_cast<std::size_t>(
            std::count_if(levels[0].normals.begin(), levels[0].normals.end(),
                          [](const Eigen::Vector3f& normal) {
                              return normal.allFinite();
                          }));
        require(validVertexCount > 0 && validNormalCount > 0,
                "Sensor-driven maps contain no valid geometry");

        if (frameIndex == 0) {
            writeDepthImage(outputDirectory / "dataset_depth_filtered.png",
                            levels[0].depth, levels[0].width, levels[0].height,
                            0.3f, 5.0f);
            writeNormalImage(outputDirectory / "dataset_normal_map.png",
                             levels[0].normals, levels[0].width, levels[0].height);
        }

        const std::filesystem::path meshPath =
            outputDirectory / ("frame_" + std::to_string(frameIndex) + ".off");
        const auto [meshVertexCount, faceCount] =
            writeOffMesh(meshPath, levels[0], 0.02f);
        require(meshVertexCount > 0 && faceCount > 0,
                "OFF mesh has no usable vertices or faces: " + meshPath.string());
        std::cout << "Wrote " << meshPath.string() << " (" << meshVertexCount
                  << " vertices, " << faceCount << " faces).\n";
    }
}

}  // namespace

int main(int argc, char** argv) {
    const std::filesystem::path outputDirectory =
        argc > 1 ? argv[1] : "preprocessing_visuals";
    try {
        testBilateralFilterAndVisuals(outputDirectory);
        testDownsampleAndPyramid();
        testVertexAndNormalMaps();
        testVirtualSensorIntegration(outputDirectory);
        std::cout << "CPU preprocessing tests passed.\n"
                  << "Visual confirmations written to "
                  << std::filesystem::absolute(outputDirectory).string() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "CPU preprocessing test failed: " << error.what() << '\n';
        return 1;
    }
}
