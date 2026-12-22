// The only translation unit that defines the stb implementation.
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

#include "kinfu/image_io.h"

#include <cstring>
#include <iostream>

namespace kinfu {

bool loadDepthMeters(const std::string& path, float depthScale, DepthMap& out) {
	int w = 0, h = 0, channels = 0;
	// stbi_load_16 keeps the full 16-bit range of the PNG.
	unsigned short* pixels = stbi_load_16(path.c_str(), &w, &h, &channels, 1);
	if (!pixels) {
		std::cerr << "Failed to load depth image " << path << ": " << stbi_failure_reason() << std::endl;
		return false;
	}

	out = DepthMap(w, h);
	for (std::size_t i = 0; i < out.data.size(); ++i)
		out.data[i] = static_cast<float>(pixels[i]) / depthScale;

	stbi_image_free(pixels);
	return true;
}

bool loadColorRgba(const std::string& path, ColorMap& out) {
	static_assert(sizeof(Rgba) == 4, "Rgba must be tightly packed");

	int w = 0, h = 0, channels = 0;
	unsigned char* pixels = stbi_load(path.c_str(), &w, &h, &channels, 4);
	if (!pixels) {
		std::cerr << "Failed to load color image " << path << ": " << stbi_failure_reason() << std::endl;
		return false;
	}

	out = ColorMap(w, h);
	std::memcpy(out.data.data(), pixels, out.data.size() * sizeof(Rgba));

	stbi_image_free(pixels);
	return true;
}

} // namespace kinfu
