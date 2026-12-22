#include "kinfu/tum_dataset_source.h"

#include "kinfu/image_io.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>

namespace kinfu {

namespace {

struct ListEntry {
	double timestamp;
	std::string path;
};

// rgb.txt / depth.txt: "timestamp relative/path.png", '#' lines are comments.
bool readFileList(const std::string& filename, std::vector<ListEntry>& result) {
	std::ifstream file(filename);
	if (!file.is_open()) {
		std::cerr << "Cannot open " << filename << std::endl;
		return false;
	}
	result.clear();
	std::string line;
	while (std::getline(file, line)) {
		if (line.empty() || line[0] == '#') continue;
		std::istringstream in(line);
		ListEntry e;
		if (in >> e.timestamp >> e.path) result.push_back(e);
	}
	return true;
}

// groundtruth.txt: "timestamp tx ty tz qx qy qz qw" (camera-to-world).
bool readTrajectory(const std::string& filename, std::vector<double>& times, std::vector<Pose>& poses) {
	std::ifstream file(filename);
	if (!file.is_open()) return false;
	times.clear();
	poses.clear();
	std::string line;
	while (std::getline(file, line)) {
		if (line.empty() || line[0] == '#') continue;
		std::istringstream in(line);
		double t;
		float tx, ty, tz, qx, qy, qz, qw;
		if (!(in >> t >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) continue;

		Eigen::Quaternionf q(qw, qx, qy, qz); // Eigen takes the scalar part first
		if (q.norm() == 0.0f) continue;
		q.normalize();

		Pose pose = Pose::Identity();
		pose.block<3, 3>(0, 0) = q.toRotationMatrix();
		pose.block<3, 1>(0, 3) = Eigen::Vector3f(tx, ty, tz);

		times.push_back(t);
		poses.push_back(pose);
	}
	return true;
}

} // namespace

bool TumDatasetSource::open(const std::string& datasetDir) {
	std::string dir = datasetDir;
	if (!dir.empty() && dir.back() != '/' && dir.back() != '\\') dir += '/';

	std::vector<ListEntry> depthList, colorList;
	if (!readFileList(dir + "depth.txt", depthList)) return false;
	if (!readFileList(dir + "rgb.txt", colorList)) return false;

	if (depthList.size() != colorList.size()) {
		std::cerr << "depth.txt has " << depthList.size() << " frames but rgb.txt has " << colorList.size()
		          << ". Run tools/download_data.py (or TUM's associate.py) to pair them." << std::endl;
		return false;
	}

	entries_.clear();
	for (std::size_t i = 0; i < depthList.size(); ++i)
		entries_.push_back({depthList[i].timestamp, dir + depthList[i].path, dir + colorList[i].path});

	if (!readTrajectory(dir + "groundtruth.txt", poseTimes_, poses_))
		std::cerr << "No groundtruth.txt in " << dir << ", frames will have no ground-truth pose." << std::endl;

	cursor_ = 0;
	return !entries_.empty();
}

std::size_t TumDatasetSource::frameCount() const {
	const std::size_t stride = static_cast<std::size_t>(std::max(1, options_.stride));
	return (entries_.size() + stride - 1) / stride;
}

bool TumDatasetSource::next(Frame& frame) {
	if (cursor_ >= entries_.size()) return false;
	const Entry& entry = entries_[cursor_];
	cursor_ += static_cast<std::size_t>(std::max(1, options_.stride));

	const Intrinsics& k = options_.intrinsics;

	if (!loadDepthMeters(entry.depthPath, options_.depthScale, frame.depth)) return false;
	if (!loadColorRgba(entry.colorPath, frame.color)) return false;

	if (frame.depth.width != k.width || frame.depth.height != k.height) {
		std::cerr << "Depth image " << entry.depthPath << " is " << frame.depth.width << "x" << frame.depth.height
		          << ", intrinsics say " << k.width << "x" << k.height << std::endl;
		return false;
	}
	if (frame.color.width != k.width || frame.color.height != k.height) {
		std::cerr << "Color image " << entry.colorPath << " is " << frame.color.width << "x" << frame.color.height
		          << ", intrinsics say " << k.width << "x" << k.height << std::endl;
		return false;
	}

	frame.timestamp = entry.timestamp;
	frame.groundTruth = groundTruthAt(entry.timestamp);
	return true;
}

// Nearest ground-truth pose in time (binary search), if close enough.
std::optional<Pose> TumDatasetSource::groundTruthAt(double timestamp) const {
	if (poseTimes_.empty()) return std::nullopt;

	auto it = std::lower_bound(poseTimes_.begin(), poseTimes_.end(), timestamp);
	std::size_t best = static_cast<std::size_t>(it - poseTimes_.begin());
	if (best == poseTimes_.size()) {
		best = poseTimes_.size() - 1;
	} else if (best > 0 && std::abs(poseTimes_[best - 1] - timestamp) < std::abs(poseTimes_[best] - timestamp)) {
		best -= 1;
	}

	if (std::abs(poseTimes_[best] - timestamp) > options_.maxPoseTimeDiff) return std::nullopt;
	return poses_[best];
}

} // namespace kinfu
