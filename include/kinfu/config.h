#pragma once

#include <Eigen/Core>

namespace kinfu {

// Depth filtering and surface measurement (stage 1).
struct FilterConfig {
	int radius = 2;                        // bilateral filter window radius in pixels
	float sigmaSpatial = 2.0f;             // pixels
	float sigmaDepth = 0.04f;              // meters
	float maxNormalDepthDifference = 0.1f; // meters; normals are skipped across larger depth jumps
};

// Shape and fusion parameters of the TSDF volume (stage 3).
// The defaults for resolution, voxelSize and truncation are deliberately invalid: set them explicitly.
struct VolumeConfig {
	Eigen::Vector3i resolution = Eigen::Vector3i::Zero(); // voxels along x, y, z
	float voxelSize = 0.0f;                               // meters
	float truncation = 0.0f;                              // meters
	Eigen::Vector3f origin = Eigen::Vector3f::Zero();     // world position of the volume's minimum corner
	float maxWeight = 100.0f;
};

// Throw std::invalid_argument. Defined in src/core/config.cpp.
void validate(const FilterConfig& config);
void validate(const VolumeConfig& config);

// IcpConfig and the top-level KinFuConfig are added here once the Tracker exists.

} // namespace kinfu
