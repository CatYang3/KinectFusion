#include "kinfu/camera.h"

#include <Eigen/LU>

#include <cmath>
#include <stdexcept>

namespace kinfu {

void validate(const Intrinsics& intrinsics) {
	if (!std::isfinite(intrinsics.fx) || !std::isfinite(intrinsics.fy) || !std::isfinite(intrinsics.cx) ||
	    !std::isfinite(intrinsics.cy) || intrinsics.fx <= 0.0f || intrinsics.fy <= 0.0f) {
		throw std::invalid_argument("Camera intrinsics must be finite with positive focal lengths");
	}
}

void validateRigid(const Pose& pose) {
	if (!pose.allFinite() || (pose.row(3) - Eigen::RowVector4f(0.0f, 0.0f, 0.0f, 1.0f)).norm() > 1e-4f) {
		throw std::invalid_argument("Camera pose must be a finite rigid transform");
	}

	const Eigen::Matrix3f rotation = pose.block<3, 3>(0, 0);
	if ((rotation.transpose() * rotation - Eigen::Matrix3f::Identity()).norm() > 1e-3f ||
	    std::abs(rotation.determinant() - 1.0f) > 1e-3f) {
		throw std::invalid_argument("Camera pose rotation must be orthonormal");
	}
}

} // namespace kinfu
