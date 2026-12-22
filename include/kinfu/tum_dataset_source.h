#pragma once

#include "kinfu/camera.h"
#include "kinfu/frame.h"
#include "kinfu/frame_source.h"

#include <cstddef>
#include <string>
#include <vector>

namespace kinfu {

struct TumDatasetOptions {
	// Default: generic Kinect intrinsics. Replace with the calibrated values of the sequence
	// (freiburg1 / freiburg2 / freiburg3 each have their own).
	Intrinsics intrinsics{525.0f, 525.0f, 319.5f, 239.5f, 640, 480};
	float depthScale = 5000.0f; // TUM stores depth as meters * 5000
	int stride = 1;             // 2 = use every second frame
	double maxPoseTimeDiff = 0.05; // seconds; ground truth further away than this is ignored
};

// Reads a TUM RGB-D sequence (https://vision.in.tum.de/data/datasets/rgbd-dataset/file_formats).
//
// Expects rgb.txt and depth.txt to list the same number of frames in the same order
// (tools/download_data.py prepares the sequences that way). groundtruth.txt is optional.
class TumDatasetSource : public IFrameSource {
public:
	TumDatasetSource() = default;
	explicit TumDatasetSource(const TumDatasetOptions& options) : options_(options) {}

	// Returns false (and prints why) if a required file is missing or malformed.
	bool open(const std::string& datasetDir);

	const Intrinsics& intrinsics() const override { return options_.intrinsics; }
	bool next(Frame& frame) override;
	std::size_t frameCount() const override;

private:
	struct Entry {
		double timestamp;
		std::string depthPath;
		std::string colorPath;
	};

	std::optional<Pose> groundTruthAt(double timestamp) const;

	TumDatasetOptions options_;
	std::vector<Entry> entries_;
	std::size_t cursor_ = 0;

	// Ground truth, sorted by timestamp.
	std::vector<double> poseTimes_;
	std::vector<Pose> poses_;
};

} // namespace kinfu
