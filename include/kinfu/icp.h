#pragma once
#include "camera.h"
#include <optional>

namespace kinfu {

struct IcpSystem { Eigen::Matrix<float,6,6> A; Eigen::Matrix<float,6,1> b; float error; int inliers; };
struct TrackingResult { Pose pose; bool ok; float residual; };
std::optional<Pose> solveIcp(const IcpSystem&);     // 6x6 LDLT, returns the incremental pose

} // namespace kinfu