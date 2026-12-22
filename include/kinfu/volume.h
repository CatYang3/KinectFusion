#pragma once

#include "kinfu/config.h"

#include <cstddef>
#include <vector>

namespace kinfu {

struct Voxel {
	float tsdf = 1.0f;   // truncated signed distance in [-1, 1]
	float weight = 0.0f;
};

// Host-side TSDF volume. Voxel layout: x varies fastest, then y, then z.
// Any GPU buffer must use exactly this layout so volumes can be compared voxel by voxel.
struct TsdfVolume {
	explicit TsdfVolume(const VolumeConfig& volumeConfig); // validates, then allocates

	VolumeConfig config;
	std::vector<Voxel> voxels;

	std::size_t index(int x, int y, int z) const {
		return (static_cast<std::size_t>(z) * config.resolution.y() + static_cast<std::size_t>(y)) *
		           config.resolution.x() +
		       static_cast<std::size_t>(x);
	}

	// Bounds-checked access (throws std::out_of_range). Hot loops use voxels[index(x, y, z)].
	Voxel& at(int x, int y, int z);
	const Voxel& at(int x, int y, int z) const;
};

} // namespace kinfu
