#pragma once

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

// stb_image. The STB_IMAGE_IMPLEMENTATION macro must be defined in exactly one
// .cpp file (src/core/image_io.cpp), never in this header.
#include <stb_image.h>

// Marker for invalid depth values (same convention as the course framework).
#ifndef MINF
#define MINF -std::numeric_limits<float>::infinity()
#endif

typedef unsigned char BYTE;

// reads sensor files according to https://vision.in.tum.de/data/datasets/rgbd-dataset/file_formats
class VirtualSensor {
public:

	VirtualSensor() : m_currentIdx(-1), m_increment(1) {
		m_currentTrajectory.setIdentity();
		m_colorIntrinsics.setIdentity();
		m_colorExtrinsics.setIdentity();
		m_depthIntrinsics.setIdentity();
		m_depthExtrinsics.setIdentity();
		m_colorImageWidth = m_colorImageHeight = 0;
		m_depthImageWidth = m_depthImageHeight = 0;
	}

	bool init(const std::string& datasetDir) {
		m_baseDir = datasetDir;
		if (!m_baseDir.empty() && m_baseDir.back() != '/' && m_baseDir.back() != '\\')
			m_baseDir += '/';

		// Read filename lists
		if (!readFileList(m_baseDir + "depth.txt", m_filenameDepthImages, m_depthImagesTimeStamps)) return false;
		if (!readFileList(m_baseDir + "rgb.txt", m_filenameColorImages, m_colorImagesTimeStamps)) return false;

		// Read tracking
		if (!readTrajectoryFile(m_baseDir + "groundtruth.txt", m_trajectory, m_trajectoryTimeStamps)) return false;

		if (m_filenameDepthImages.size() != m_filenameColorImages.size()) return false;

		// Image resolutions
		m_colorImageWidth = 640;
		m_colorImageHeight = 480;
		m_depthImageWidth = 640;
		m_depthImageHeight = 480;

		// Intrinsics
		m_colorIntrinsics << 525.0f, 0.0f, 319.5f,
			0.0f, 525.0f, 239.5f,
			0.0f, 0.0f, 1.0f;

		m_depthIntrinsics = m_colorIntrinsics;

		m_colorExtrinsics.setIdentity();
		m_depthExtrinsics.setIdentity();

		m_depthFrame.assign(m_depthImageWidth * m_depthImageHeight, 0.5f);
		m_colorFrame.assign(4 * m_colorImageWidth * m_colorImageHeight, 255);

		m_currentIdx = -1;
		return true;
	}

	bool processNextFrame() {
		if (m_currentIdx == -1) m_currentIdx = 0;
		else m_currentIdx += m_increment;

		if ((unsigned int)m_currentIdx >= (unsigned int)m_filenameColorImages.size()) return false;

		std::cout << "ProcessNextFrame [" << m_currentIdx << " | " << m_filenameColorImages.size() << "]" << std::endl;

		if (!loadColorImage(m_baseDir + m_filenameColorImages[m_currentIdx])) return false;
		if (!loadDepthImage(m_baseDir + m_filenameDepthImages[m_currentIdx])) return false;

		// find transformation (simple nearest neighbor, linear search)
		if (!m_trajectory.empty()) {
			double timestamp = m_depthImagesTimeStamps[m_currentIdx];
			double min = std::numeric_limits<double>::max();
			int idx = 0;
			for (unsigned int i = 0; i < m_trajectory.size(); ++i) {
				double d = std::abs(m_trajectoryTimeStamps[i] - timestamp);
				if (min > d) {
					min = d;
					idx = i;
				}
			}
			m_currentTrajectory = m_trajectory[idx];
		}

		return true;
	}

	unsigned int getCurrentFrameCnt() const {
		return (unsigned int)m_currentIdx;
	}

	// get current color data (4 bytes per pixel: R, G, B, A)
	BYTE* getColorRGBX() {
		return m_colorFrame.data();
	}

	const BYTE* getColorRGBX() const {
		return m_colorFrame.data();
	}

	// get current depth data (meters, MINF where invalid)
	float* getDepth() {
		return m_depthFrame.data();
	}

	const float* getDepth() const {
		return m_depthFrame.data();
	}

	// color camera info
	Eigen::Matrix3f getColorIntrinsics() const {
		return m_colorIntrinsics;
	}

	Eigen::Matrix4f getColorExtrinsics() const {
		return m_colorExtrinsics;
	}

	unsigned int getColorImageWidth() const {
		return m_colorImageWidth;
	}

	unsigned int getColorImageHeight() const {
		return m_colorImageHeight;
	}

	// depth (ir) camera info
	Eigen::Matrix3f getDepthIntrinsics() const {
		return m_depthIntrinsics;
	}

	Eigen::Matrix4f getDepthExtrinsics() const {
		return m_depthExtrinsics;
	}

	unsigned int getDepthImageWidth() const {
		return m_depthImageWidth;
	}

	unsigned int getDepthImageHeight() const {
		return m_depthImageHeight;
	}

	// Get the current camera-to-world pose from the TUM ground-truth trajectory.
	Eigen::Matrix4f getTrajectory() const {
		return m_currentTrajectory;
	}

private:
	// Loads an 8-bit color image into m_colorFrame as RGBA.
	bool loadColorImage(const std::string& path) {
		int w = 0, h = 0, channels = 0;
		// Request 4 channels: stb converts RGB to RGBA and sets alpha to 255.
		unsigned char* pixels = stbi_load(path.c_str(), &w, &h, &channels, 4);
		if (!pixels) {
			std::cerr << "Failed to load color image " << path << ": " << stbi_failure_reason() << std::endl;
			return false;
		}

		bool ok = ((unsigned int)w == m_colorImageWidth && (unsigned int)h == m_colorImageHeight);
		if (ok) {
			std::memcpy(m_colorFrame.data(), pixels, 4 * (size_t)w * (size_t)h);
		} else {
			std::cerr << "Unexpected color image size in " << path << ": " << w << "x" << h << std::endl;
		}
		stbi_image_free(pixels);
		return ok;
	}

	// Loads a 16-bit depth PNG into m_depthFrame, in meters.
	bool loadDepthImage(const std::string& path) {
		int w = 0, h = 0, channels = 0;
		// Request 1 channel; stbi_load_16 keeps the full 16-bit range of the PNG.
		unsigned short* pixels = stbi_load_16(path.c_str(), &w, &h, &channels, 1);
		if (!pixels) {
			std::cerr << "Failed to load depth image " << path << ": " << stbi_failure_reason() << std::endl;
			return false;
		}

		bool ok = ((unsigned int)w == m_depthImageWidth && (unsigned int)h == m_depthImageHeight);
		if (ok) {
			// depth images are scaled by 5000 (see https://vision.in.tum.de/data/datasets/rgbd-dataset/file_formats)
			for (unsigned int i = 0; i < m_depthImageWidth * m_depthImageHeight; ++i) {
				if (pixels[i] == 0)
					m_depthFrame[i] = MINF;
				else
					m_depthFrame[i] = pixels[i] * 1.0f / 5000.0f;
			}
		} else {
			std::cerr << "Unexpected depth image size in " << path << ": " << w << "x" << h << std::endl;
		}
		stbi_image_free(pixels);
		return ok;
	}

	bool readFileList(const std::string& filename, std::vector<std::string>& result, std::vector<double>& timestamps) {
		std::ifstream fileDepthList(filename, std::ios::in);
		if (!fileDepthList.is_open()) return false;
		result.clear();
		timestamps.clear();
		std::string dump;
		std::getline(fileDepthList, dump);
		std::getline(fileDepthList, dump);
		std::getline(fileDepthList, dump);
		double timestamp;
		std::string name;
		while (fileDepthList >> timestamp >> name) {
			timestamps.push_back(timestamp);
			result.push_back(name);
		}
		fileDepthList.close();
		return true;
	}

	bool readTrajectoryFile(const std::string& filename, std::vector<Eigen::Matrix4f>& result,
	                        std::vector<double>& timestamps) {
		std::ifstream file(filename, std::ios::in);
		if (!file.is_open()) return false;
		result.clear();
		timestamps.clear();
		std::string dump;
		std::getline(file, dump);
		std::getline(file, dump);
		std::getline(file, dump);

		// TUM groundtruth line: timestamp tx ty tz qx qy qz qw
		double timestamp;
		float tx, ty, tz, qx, qy, qz, qw;
		while (file >> timestamp >> tx >> ty >> tz >> qx >> qy >> qz >> qw) {
			// Eigen's constructor takes the scalar part (w) first
			Eigen::Quaternionf rot(qw, qx, qy, qz);
			if (!std::isfinite(rot.norm()) || rot.norm() == 0) break;
			rot.normalize();

			Eigen::Matrix4f transf;
			transf.setIdentity();
			transf.block<3, 3>(0, 0) = rot.toRotationMatrix();
			transf.block<3, 1>(0, 3) = Eigen::Vector3f(tx, ty, tz);

			timestamps.push_back(timestamp);
			result.push_back(transf);
		}
		file.close();
		return true;
	}

	EIGEN_MAKE_ALIGNED_OPERATOR_NEW

	// current frame index
	int m_currentIdx;

	int m_increment;

	// frame data
	std::vector<float> m_depthFrame;
	std::vector<BYTE> m_colorFrame;
	Eigen::Matrix4f m_currentTrajectory;

	// color camera info
	Eigen::Matrix3f m_colorIntrinsics;
	Eigen::Matrix4f m_colorExtrinsics;
	unsigned int m_colorImageWidth;
	unsigned int m_colorImageHeight;

	// depth (ir) camera info
	Eigen::Matrix3f m_depthIntrinsics;
	Eigen::Matrix4f m_depthExtrinsics;
	unsigned int m_depthImageWidth;
	unsigned int m_depthImageHeight;

	// base dir
	std::string m_baseDir;
	// filenamelist depth
	std::vector<std::string> m_filenameDepthImages;
	std::vector<double> m_depthImagesTimeStamps;
	// filenamelist color
	std::vector<std::string> m_filenameColorImages;
	std::vector<double> m_colorImagesTimeStamps;

	// trajectory
	std::vector<Eigen::Matrix4f> m_trajectory;
	std::vector<double> m_trajectoryTimeStamps;
};