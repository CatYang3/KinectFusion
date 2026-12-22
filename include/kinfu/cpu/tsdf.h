#pragma once

#include "kinfu/camera.h"
#include "kinfu/image.h"
#include "kinfu/volume.h"

#include <cstddef>

namespace kinfu::cpu {

// Integrates one depth image (meters, 0 = invalid) into the volume using a camera-to-world
// rigid transform. Returns the number of voxels that were updated.
std::size_t integrateDepth(TsdfVolume& volume,
                           const DepthMap& depth,
                           const Intrinsics& intrinsics,
                           const Pose& cameraToWorld);

}  // namespace kinfu::cpu
