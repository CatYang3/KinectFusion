#pragma once

#include "kinfu/camera.h"
#include "kinfu/image.h"

#include <vector>

namespace kinfu {

// One resolution level of a measured or predicted surface.
struct SurfaceLevel {
	Intrinsics K;         // intrinsics of this level (already scaled)
	DepthMap depth;       // meters, 0 = invalid
	VertexMap vertices;   // camera space, (0,0,0) = invalid
	NormalMap normals;    // camera space, unit length, (0,0,0) = invalid
};

// The live frame and the raycast model prediction both use this type.
using SurfacePyramid = std::vector<SurfaceLevel>; // [0] = full resolution

} // namespace kinfu
