#pragma once

#include "kinfu/camera.h"
#include "kinfu/image.h"

#include <optional>

namespace kinfu {

// One raw sensor frame, as delivered by an IFrameSource.
struct Frame {
	double timestamp = 0.0;
	DepthMap depth;                  // meters, 0 = invalid
	ColorMap color;                  // RGBA
	std::optional<Pose> groundTruth; // camera-to-world, if the dataset has one
};

} // namespace kinfu
