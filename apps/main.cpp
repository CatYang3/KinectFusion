#include "kinfu/tum_dataset_source.h"
#include "kinfu/volume.h"
#include "kinfu/cpu/tsdf.h"

#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Geometry>

int main()
{
    kinfu::TumDatasetSource source;
    if (!source.open( "data/rgbd_dataset_freiburg1_xyz")) {
        return 1;
    }

    kinfu::VolumeConfig volumeConfig;
    volumeConfig.resolution = Eigen::Vector3i(256, 256, 256);
    volumeConfig.voxelSize = 0.012f;
    volumeConfig.truncation = 0.04f;
    volumeConfig.origin = Eigen::Vector3f(-1.5f, -1.5f, 0.0f);
    kinfu::TsdfVolume volume(volumeConfig);

    kinfu::Frame frame;
    int frameCount = 0;
    while (source.next(frame)) {
        if (frame.groundTruth) {
            kinfu::cpu::integrateDepth(
                volume, frame.depth, source.intrinsics(), *frame.groundTruth);
        }
        
        std::cout << "Processed frame " << frameCount << std::endl;
        ++frameCount;
    }
}