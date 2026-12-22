#pragma once

#include "kinfu/image.h"

#include <string>

namespace kinfu {

// Loads a 16-bit depth PNG and converts it to meters (value / depthScale).
// TUM RGB-D uses depthScale = 5000. Pixels with value 0 stay 0 (= invalid).
bool loadDepthMeters(const std::string& path, float depthScale, DepthMap& out);

// Loads an image as 8-bit RGBA (alpha = 255 for images without alpha).
bool loadColorRgba(const std::string& path, ColorMap& out);

} // namespace kinfu
