#pragma once

#include <Eigen/Core>

namespace kinfu {

// Rigid camera-to-world transform (the same convention TUM groundtruth.txt uses).
using Pose = Eigen::Matrix4f;

struct Intrinsics {
	float fx = 0.0f, fy = 0.0f, cx = 0.0f, cy = 0.0f;
	int width = 0, height = 0;

	// Intrinsics for pyramid level `level` (level 0 = full resolution, each level halves the size).
	Intrinsics atLevel(int level) const {
		const float s = 1.0f / static_cast<float>(1 << level);
		Intrinsics k;
		k.fx = fx * s;
		k.fy = fy * s;
		k.cx = (cx + 0.5f) * s - 0.5f; // pixel centers sit at +0.5
		k.cy = (cy + 0.5f) * s - 0.5f;
		const int divisor = 1 << level;
		k.width = (width + divisor - 1) / divisor; // round up, like the depth downsampling does
		k.height = (height + divisor - 1) / divisor;
		return k;
	}

	Eigen::Vector3f unproject(float u, float v, float depth) const {
		return Eigen::Vector3f((u - cx) * depth / fx, (v - cy) * depth / fy, depth);
	}

	Eigen::Vector2f project(const Eigen::Vector3f& p) const {
		return Eigen::Vector2f(fx * p.x() / p.z() + cx, fy * p.y() / p.z() + cy);
	}
};

// Throw std::invalid_argument. Defined in src/core/camera.cpp.
void validate(const Intrinsics& intrinsics);  // finite, positive focal lengths
void validateRigid(const Pose& pose);         // finite, orthonormal rotation, bottom row (0,0,0,1)

} // namespace kinfu
