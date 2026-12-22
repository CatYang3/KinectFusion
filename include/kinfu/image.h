#pragma once

#include <Eigen/Core>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace kinfu {

// Row-major 2D image. The one image container used by every stage.
template <class T>
struct Image {
	int width = 0;
	int height = 0;
	std::vector<T> data;

	Image() = default;
	// Without an explicit fill value every pixel is zero (Eigen types would otherwise stay uninitialized).
	Image(int w, int h, const T& fill = zeroValue())
	    : width(w), height(h), data(static_cast<std::size_t>(w) * h, fill) {}

	static T zeroValue() {
		if constexpr (std::is_base_of_v<Eigen::DenseBase<T>, T>) return T::Zero();
		else return T{};
	}

	bool empty() const { return data.empty(); }

	T& at(int x, int y) { return data[static_cast<std::size_t>(y) * width + x]; }
	const T& at(int x, int y) const { return data[static_cast<std::size_t>(y) * width + x]; }
};

using Rgba = std::array<std::uint8_t, 4>;

using DepthMap = Image<float>;            // meters, 0 = invalid
using ColorMap = Image<Rgba>;             // 8-bit RGBA, rows top to bottom
using VertexMap = Image<Eigen::Vector3f>; // camera space, (0,0,0) = invalid
using NormalMap = Image<Eigen::Vector3f>; // camera space, (0,0,0) = invalid

// The single definition of "invalid" for depth values (0, or anything non-finite).
inline bool isValidDepth(float depth) { return std::isfinite(depth) && depth > 0.0f; }

// Throws if the image is empty or its data does not match its dimensions.
template <class T>
void requireConsistent(const Image<T>& image, const char* name) {
	if (image.width <= 0 || image.height <= 0 ||
	    image.data.size() != static_cast<std::size_t>(image.width) * static_cast<std::size_t>(image.height))
		throw std::invalid_argument(std::string(name) + " dimensions do not match its data");
}

} // namespace kinfu
