#include "kinfu/cpu/preprocessing.h"
#include "kinfu/tum_dataset_source.h"

#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using kinfu::DepthMap;
using kinfu::NormalMap;
using kinfu::SurfaceLevel;
using kinfu::SurfacePyramid;
using kinfu::VertexMap;

void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void writeDepthImage(const std::filesystem::path& path,
                     const DepthMap& depth,
                     float minimum,
                     float maximum) {
    std::vector<unsigned char> pixels(depth.data.size() * 3);
    for (std::size_t i = 0; i < depth.data.size(); ++i) {
        const float value = depth.data[i];
        std::array<unsigned char, 3> pixel{};
        if (!kinfu::isValidDepth(value)) {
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
    require(stbi_write_png(path.string().c_str(), depth.width, depth.height, 3,
                           pixels.data(), depth.width * 3) != 0,
            "Failed to write visual confirmation image: " + path.string());
}

void writeNormalImage(const std::filesystem::path& path,
                      const NormalMap& normals) {
    std::vector<unsigned char> pixels(normals.data.size() * 3);
    for (std::size_t i = 0; i < normals.data.size(); ++i) {
        const Eigen::Vector3f& normal = normals.data[i];
        std::array<unsigned char, 3> pixel{};
        if (!normal.allFinite() || normal.isZero(0.0f)) {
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
    require(stbi_write_png(path.string().c_str(), normals.width, normals.height, 3,
                           pixels.data(), normals.width * 3) != 0,
            "Failed to write visual confirmation image: " + path.string());
}

std::pair<std::size_t, std::size_t> writeOffMesh(
    const std::filesystem::path& path,
    const SurfaceLevel& surface,
    const kinfu::Frame& frame,
    float edgeThreshold) {
    const int width = surface.depth.width;
    const int height = surface.depth.height;
    const std::size_t pixelCount = surface.depth.data.size();
    require(width > 1 && height > 1 &&
                surface.vertices.width == width && surface.vertices.height == height &&
                frame.color.width == width && frame.color.height == height,
            "Cannot export malformed vertex map to OFF");

    std::vector<std::array<unsigned char, 4>> vertexColors(pixelCount,
                                                             {0, 0, 0, 0});
    for (std::size_t i = 0; i < pixelCount; ++i) {
        const auto& color = frame.color.data[i];
        vertexColors[i] = {color[0], color[1], color[2], color[3]};
    }

    const std::size_t invalidIndex = std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> vertexIndices(pixelCount, invalidIndex);
    std::size_t validVertexCount = 0;
    for (std::size_t i = 0; i < pixelCount; ++i) {
        if (surface.vertices.data[i].squaredNorm() > 0.0f) {
            vertexIndices[i] = validVertexCount++;
        }
    }

    std::vector<std::array<std::size_t, 3>> faces;
    faces.reserve(static_cast<std::size_t>(width - 1) *
                  static_cast<std::size_t>(height - 1) * 2);
    const auto addFaceIfContinuous = [&](std::size_t a, std::size_t b, std::size_t c) {
        if (vertexIndices[a] == invalidIndex || vertexIndices[b] == invalidIndex ||
            vertexIndices[c] == invalidIndex) {
            return;
        }
        const Eigen::Vector3f& va = surface.vertices.data[a];
        const Eigen::Vector3f& vb = surface.vertices.data[b];
        const Eigen::Vector3f& vc = surface.vertices.data[c];
        if ((va - vb).norm() < edgeThreshold &&
            (va - vc).norm() < edgeThreshold &&
            (vb - vc).norm() < edgeThreshold) {
            faces.push_back(
                {vertexIndices[a], vertexIndices[b], vertexIndices[c]});
        }
    };

    for (int y = 0; y + 1 < height; ++y) {
        for (int x = 0; x + 1 < width; ++x) {
            const std::size_t topLeft = static_cast<std::size_t>(y) * width + x;
            const std::size_t bottomLeft = topLeft + static_cast<std::size_t>(width);
            const std::size_t topRight = topLeft + 1;
            const std::size_t bottomRight = bottomLeft + 1;
            addFaceIfContinuous(topLeft, bottomLeft, topRight);
            addFaceIfContinuous(bottomLeft, bottomRight, topRight);
        }
    }

    std::ofstream output(path);
    require(output.good(), "Cannot write OFF mesh: " + path.string());
    output << "COFF\n" << validVertexCount << ' ' << faces.size() << " 0\n";
    output << std::setprecision(std::numeric_limits<float>::max_digits10);
    std::size_t coloredVertexCount = 0;
    for (std::size_t i = 0; i < pixelCount; ++i) {
        const Eigen::Vector3f& vertex = surface.vertices.data[i];
        if (vertex.squaredNorm() > 0.0f) {
            const auto& color = vertexColors[i];
            output << vertex.x() << ' ' << vertex.y() << ' ' << vertex.z() << ' '
                   << static_cast<unsigned int>(color[0]) << ' '
                   << static_cast<unsigned int>(color[1]) << ' '
                   << static_cast<unsigned int>(color[2]) << ' '
                   << static_cast<unsigned int>(color[3]) << '\n';
            coloredVertexCount += color[3] != 0 ? 1 : 0;
        }
    }
    require(coloredVertexCount > 0,
            "No valid depth vertices have color samples");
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
                signature == "COFF" && writtenVertexCount == validVertexCount &&
                writtenFaceCount == faces.size(),
            "COFF header or counts are invalid: " + path.string());
    std::array<unsigned int, 3> firstColor{};
    bool hasColorVariation = false;
    for (std::size_t i = 0; i < writtenVertexCount; ++i) {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        std::array<unsigned int, 4> color{};
        require(static_cast<bool>(verification >> x >> y >> z >> color[0] >>
                                  color[1] >> color[2] >> color[3]) &&
                    std::isfinite(x) && std::isfinite(y) && std::isfinite(z),
                "COFF mesh contains an invalid vertex: " + path.string());
        require(std::all_of(color.begin(), color.end(),
                            [](unsigned int channel) { return channel <= 255; }),
                "COFF mesh contains an invalid color: " + path.string());
        if (i == 0) {
            firstColor = {color[0], color[1], color[2]};
        } else if (color[0] != firstColor[0] || color[1] != firstColor[1] ||
                   color[2] != firstColor[2]) {
            hasColorVariation = true;
        }
    }
    require(hasColorVariation,
            "COFF mesh does not contain varying per-vertex color values");
    for (std::size_t i = 0; i < writtenFaceCount; ++i) {
        std::size_t faceSize = 0;
        std::array<std::size_t, 3> indices{};
        require(static_cast<bool>(verification >> faceSize >> indices[0] >>
                                  indices[1] >> indices[2]) &&
                    faceSize == 3 && indices[0] < writtenVertexCount &&
                    indices[1] < writtenVertexCount &&
                    indices[2] < writtenVertexCount,
                "COFF mesh contains an invalid triangle: " + path.string());
    }
    return {validVertexCount, faces.size()};
}

void testBilateralFilterAndVisuals(const std::filesystem::path& outputDirectory) {
    constexpr int width = 64;
    constexpr int height = 48;
    DepthMap noisyDepth(width, height);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int noiseStep = static_cast<int>((x * 17 + y * 23) % 5) - 2;
            const float edgeOffset = x >= width / 2 ? 0.3f : 0.0f;
            noisyDepth.at(x, y) =
                1.5f + 0.001f * static_cast<float>(x) + edgeOffset +
                0.0015f * static_cast<float>(y) + 0.012f * static_cast<float>(noiseStep);
        }
    }
    noisyDepth.at(width / 4, height / 2) = 0.0f;

    const DepthMap filtered = kinfu::cpu::bilateralFilter(noisyDepth);
    require(filtered.width == noisyDepth.width && filtered.height == noisyDepth.height,
            "Bilateral filter changed map size");
    require(!kinfu::isValidDepth(filtered.at(width / 4, height / 2)),
            "Bilateral filter should preserve invalid center pixels");

    double inputError = 0.0;
    double filteredError = 0.0;
    std::size_t comparedPixels = 0;
    for (int y = 5; y + 5 < height; ++y) {
        for (int x = 5; x < width / 2 - 5; ++x) {
            const float expected = 1.5f + 0.001f * static_cast<float>(x) +
                                   0.0015f * static_cast<float>(y);
            if (!kinfu::isValidDepth(noisyDepth.at(x, y)) ||
                !kinfu::isValidDepth(filtered.at(x, y))) {
                continue;
            }
            inputError += std::abs(noisyDepth.at(x, y) - expected);
            filteredError += std::abs(filtered.at(x, y) - expected);
            ++comparedPixels;
        }
    }
    require(comparedPixels > 0 && filteredError < inputError,
            "Bilateral filtering did not reduce synthetic depth error (input=" +
                std::to_string(inputError) + ", filtered=" +
                std::to_string(filteredError) + ")");

    const kinfu::Intrinsics intrinsics{60.0f, 60.0f, 31.5f, 23.5f, width, height};
    const VertexMap vertices = kinfu::cpu::createVertexMap(filtered, intrinsics);
    const NormalMap normals = kinfu::cpu::createNormalMap(filtered, vertices, 0.1f);

    std::filesystem::create_directories(outputDirectory);
    writeDepthImage(outputDirectory / "depth_input.png", noisyDepth, 1.45f, 1.9f);
    writeDepthImage(outputDirectory / "depth_filtered.png", filtered, 1.45f, 1.9f);
    writeNormalImage(outputDirectory / "normal_map.png", normals);
}

void testDownsampleAndPyramid() {
    DepthMap depth(5, 3);
    depth.data = {1.0f, 1.0f, 2.0f, 2.0f, 3.0f,
                  1.0f, 1.0f, 2.0f, 2.0f, 3.0f,
                  4.0f, 4.0f, 0.0f, 4.0f, 5.0f};
    const DepthMap downsampled = kinfu::cpu::downsampleDepth(depth);
    require(downsampled.width == 3 && downsampled.height == 2,
            "Odd-sized depth downsample has wrong dimensions");
    require(downsampled.at(0, 0) == 1.0f && downsampled.at(1, 0) == 2.0f &&
                downsampled.at(2, 0) == 3.0f,
            "Depth downsample averaged the wrong 2x2 samples");
    require(downsampled.at(0, 1) == 4.0f && downsampled.at(1, 1) == 4.0f &&
                downsampled.at(2, 1) == 5.0f,
            "Depth downsample did not ignore invalid samples or retain odd edges");

    DepthMap plane(5, 5, 2.0f);
    const kinfu::Intrinsics intrinsics{2.0f, 2.0f, 2.0f, 2.0f, 5, 5};
    const SurfacePyramid levels =
        kinfu::cpu::buildFramePyramid(plane, intrinsics, 3);
    require(levels.size() == 3, "Pyramid has the wrong number of levels");
    require(levels[0].K.width == 5 && levels[0].K.height == 5 &&
                levels[1].K.width == 3 && levels[1].K.height == 3 &&
                levels[2].K.width == 2 && levels[2].K.height == 2,
            "Pyramid dimensions are incorrect");
    require(std::abs(levels[1].K.fx - 1.0f) < 1e-6f &&
                std::abs(levels[1].K.cx - 0.75f) < 1e-6f,
            "Pyramid intrinsics were not scaled with pixel centers");
}

void testVertexAndNormalMaps() {
    constexpr int width = 5;
    constexpr int height = 5;
    const DepthMap depth(width, height, 2.0f);
    const kinfu::Intrinsics intrinsics{2.0f, 2.0f, 2.0f, 2.0f, width, height};
    const VertexMap vertices = kinfu::cpu::createVertexMap(depth, intrinsics);
    require((vertices.at(2, 2) - Eigen::Vector3f(0.0f, 0.0f, 2.0f)).norm() <
                1e-6f,
            "Vertex projection at the principal point is incorrect");

    const NormalMap normals = kinfu::cpu::createNormalMap(depth, vertices, 0.1f);
    require((normals.at(2, 2) - Eigen::Vector3f(0.0f, 0.0f, -1.0f)).norm() <
                1e-6f,
            "Flat plane normal should face the camera");
    require(normals.at(0, 0).isZero(0.0f), "Normal map border should be invalid");

    DepthMap withHole = depth;
    withHole.at(1, 2) = 0.0f;
    const VertexMap holeVertices = kinfu::cpu::createVertexMap(withHole, intrinsics);
    const NormalMap holeNormals =
        kinfu::cpu::createNormalMap(withHole, holeVertices, 0.1f);
    require(holeNormals.at(2, 2).isZero(0.0f),
            "Normal should be invalid next to an invalid depth sample");
}

void testDatasetSourceIntegration(const std::filesystem::path& outputDirectory) {
    const std::filesystem::path datasetDirectory =
        std::filesystem::path(KINFU_SOURCE_DIR) / "data" /
        "rgbd_dataset_freiburg1_xyz";
    if (!std::filesystem::exists(datasetDirectory / "depth.txt")) {
        std::cout << "Local TUM dataset is not present; skipping sensor integration check.\n";
        return;
    }

    kinfu::TumDatasetSource source;
    require(source.open(datasetDirectory.string()),
            "TumDatasetSource failed to open the TUM dataset");
    kinfu::Frame frame;
    for (std::size_t frameIndex = 0; frameIndex < 2; ++frameIndex) {
        require(source.next(frame),
                "TumDatasetSource failed to load dataset frame " +
                    std::to_string(frameIndex));
        const SurfacePyramid levels =
            kinfu::cpu::buildFramePyramid(frame.depth, source.intrinsics(), 3);
        require(levels.size() == 3 &&
                    levels[0].K.width == frame.depth.width &&
                    levels[0].K.height == frame.depth.height,
                "Sensor-driven pyramid dimensions do not match the depth frame");

        const std::size_t validVertexCount = static_cast<std::size_t>(
            std::count_if(levels[0].vertices.data.begin(), levels[0].vertices.data.end(),
                          [](const Eigen::Vector3f& vertex) {
                              return vertex.squaredNorm() > 0.0f;
                          }));
        const std::size_t validNormalCount = static_cast<std::size_t>(
            std::count_if(levels[0].normals.data.begin(), levels[0].normals.data.end(),
                          [](const Eigen::Vector3f& normal) {
                              return normal.squaredNorm() > 0.0f;
                          }));
        require(validVertexCount > 0 && validNormalCount > 0,
                "Sensor-driven maps contain no valid geometry");

        if (frameIndex == 0) {
            writeDepthImage(outputDirectory / "dataset_depth_filtered.png",
                            levels[0].depth, 0.3f, 5.0f);
            writeNormalImage(outputDirectory / "dataset_normal_map.png",
                             levels[0].normals);
        }

        const std::filesystem::path meshPath =
            outputDirectory / ("frame_" + std::to_string(frameIndex) + ".off");
        const auto [meshVertexCount, faceCount] =
            writeOffMesh(meshPath, levels[0], frame, 0.02f);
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
        testDatasetSourceIntegration(outputDirectory);
        std::cout << "CPU preprocessing tests passed.\n"
                  << "Visual confirmations written to "
                  << std::filesystem::absolute(outputDirectory).string() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "CPU preprocessing test failed: " << error.what() << '\n';
        return 1;
    }
}
