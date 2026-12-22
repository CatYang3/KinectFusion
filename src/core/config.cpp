#include "kinfu/config.h"

#include <cmath>
#include <stdexcept>

namespace kinfu {

void validate(const FilterConfig& config) {
	if (config.radius < 0 || !std::isfinite(config.sigmaSpatial) || !std::isfinite(config.sigmaDepth) ||
	    config.sigmaSpatial <= 0.0f || config.sigmaDepth <= 0.0f) {
		throw std::invalid_argument(
		    "Bilateral filter parameters must have a nonnegative radius and positive finite sigmas");
	}
	if (!std::isfinite(config.maxNormalDepthDifference) || config.maxNormalDepthDifference < 0.0f) {
		throw std::invalid_argument("Maximum depth difference must be finite and nonnegative");
	}
}

void validate(const VolumeConfig& config) {
	if (!std::isfinite(config.voxelSize) || config.voxelSize <= 0.0f || !std::isfinite(config.truncation) ||
	    config.truncation <= 0.0f || !config.origin.allFinite() || !std::isfinite(config.maxWeight) ||
	    config.maxWeight <= 0.0f) {
		throw std::invalid_argument(
		    "TSDF voxel size, truncation distance, origin, and maximum weight must be valid");
	}
	if (config.resolution.minCoeff() <= 0) {
		throw std::invalid_argument("TSDF volume dimensions must be nonzero and fit in memory");
	}
}

} // namespace kinfu
