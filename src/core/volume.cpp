#include "kinfu/volume.h"

#include <stdexcept>

namespace kinfu {

TsdfVolume::TsdfVolume(const VolumeConfig& volumeConfig) : config(volumeConfig) {
	validate(config);

	const std::size_t maximum = std::vector<Voxel>().max_size();
	const auto x = static_cast<std::size_t>(config.resolution.x());
	const auto y = static_cast<std::size_t>(config.resolution.y());
	const auto z = static_cast<std::size_t>(config.resolution.z());
	if (x > maximum / y || x * y > maximum / z) {
		throw std::invalid_argument("TSDF volume dimensions must be nonzero and fit in memory");
	}
	voxels.resize(x * y * z);
}

Voxel& TsdfVolume::at(int x, int y, int z) {
	const auto& r = config.resolution;
	if (x < 0 || y < 0 || z < 0 || x >= r.x() || y >= r.y() || z >= r.z()) {
		throw std::out_of_range("TSDF voxel coordinates are outside the volume");
	}
	return voxels[index(x, y, z)];
}

const Voxel& TsdfVolume::at(int x, int y, int z) const {
	const auto& r = config.resolution;
	if (x < 0 || y < 0 || z < 0 || x >= r.x() || y >= r.y() || z >= r.z()) {
		throw std::out_of_range("TSDF voxel coordinates are outside the volume");
	}
	return voxels[index(x, y, z)];
}

} // namespace kinfu
