//
// Created by florian on 13.04.22.
//

#ifndef FS_ZHAW_LIDAR_PERCEPTION_BEAMSEGMENTATION_H
#define FS_ZHAW_LIDAR_PERCEPTION_BEAMSEGMENTATION_H

#include <pcl/pcl_base.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>

#include "SystemConfiguration.h"

class BeamSegmentation {
    public:
        BeamSegmentation();

        ~BeamSegmentation();

        static void segmentCloudIntoBeams(
                pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud,
                double distanceToEstimatedCenter,
                std::vector<float> &lowerLimit,
                std::vector<float> &upperLimit);
};
#endif //FS_ZHAW_LIDAR_PERCEPTION_BEAMSEGMENTATION_H
