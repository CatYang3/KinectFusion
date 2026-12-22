#pragma once

#include "kinfu/camera.h"
#include "kinfu/frame.h"

#include <cstddef>

namespace kinfu {

// Anything that can deliver RGB-D frames: a dataset on disk, a live sensor, a synthetic scene.
class IFrameSource {
public:
	virtual ~IFrameSource() = default;

	virtual const Intrinsics& intrinsics() const = 0;

	// Fills `frame` with the next frame. Returns false at the end of the sequence or on a read error.
	virtual bool next(Frame& frame) = 0;

	// Number of frames the source will deliver, or 0 if unknown.
	virtual std::size_t frameCount() const { return 0; }
};

} // namespace kinfu
