//
// Created by florian on 06.04.22.
//

#ifndef FS_ZHAW_LIDAR_PERCEPTION_CONEFINDER_H
#define FS_ZHAW_LIDAR_PERCEPTION_CONEFINDER_H

/* ROS & PCL */
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/PointIndices.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h>

//Random Sample consensus
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_cone.h>
#include <pcl/sample_consensus/sac_model_plane.h>
#include <pcl/sample_consensus/sac_model_perpendicular_plane.h>
#include "SystemConfiguration.h"
#include "Cone.h"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "rclcpp/rclcpp.hpp"
#include "pcl_conversions/pcl_conversions.h"

#include <vector>

class ConeFinder {

    public:
        ConeFinder(pcl::PointCloud<pcl::PointXYZI>::Ptr latestCloud, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisherDebug);
        ~ConeFinder();

    Eigen::VectorXf removeFloorRansac(
                double phi,
                double radius,
                double threshold,
                double angularThreshold,
                double maxConeHeight,
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr floor);

        uint32_t applyEuclideanClusterVoxelGrid(
                double clusterTolerance,
                int32_t minimalClusterSize,
                int32_t maximalClusterSize,
                double voxelGridSize,
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloudAfterVoxelGrid = nullptr,
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr segmentedCloud = nullptr);

        uint32_t focusOnPotentiallyCones(Eigen::VectorXf modelFloor, pcl::PointCloud<pcl::PointXYZRGB>::Ptr finalCloud = nullptr);

    static void getCenteroidOfCloud(
            pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud,
            double &xCentroid,
            double &yCentroid,
            double &zCentroid);

    static void getEstimatedCenterpointOfCone(
            pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud,
            double &xCenterEstimation,
            double &yCenterEstimation,
            double &zCenterEstimation,
            double estimatedRadiusOfCone = (LOWER_RADIUS_SMALL_CONE + UPPER_RADIUS_SMALL_CONE) / 2 );

    static void estimatePointsOfCone(
            double distanceToLidar,
            uint32_t& upperPointLimit,
            uint32_t& lowerPointLimit,
            double safetyFactor = 1, uint16_t additionalAllowedOffset = 0);

    static bool processSeparatedLayersOfCone(
            const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> coneAsPointCloudLayers,
            std::vector<Cone::LayerOfCone> &coneAsLayers,
            double treshold = TRESHOLD_MAX_RADIUS_ERROR);

    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> getCloudCones();

    private:
        pcl::PointCloud<pcl::PointXYZI>::Ptr latestCloud;
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr coloredCloud;
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr customUsedCloud;
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloudInProcess;
        std::vector<pcl::Indices> clusterIndices;
        std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> cloudsOfCones;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisherDebug_;

        bool isDimensionOfConeOK(pcl::PointCloud<pcl::PointXYZI>::ConstPtr pclCluster, int minimalPointsExpected);
        bool clusterHasDimensionsOfCone(
                pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud,
                double boundingBoxHorizontal,
                double boundingBoxVertical,
                double safetyFactor,
                double distanceOfCone);

        uint32_t getEuclideanClusteredCloud(
                pcl::PointCloud<pcl::PointXYZI>::ConstPtr source,
                std::vector<pcl::Indices> &clusterIndices,
                double clusterTolerance,
                int32_t minClusterSize,
                int32_t maxClusterSize,
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr segmentedCloud = nullptr);


};
#endif //FS_ZHAW_LIDAR_PERCEPTION_CONEFINDER_H
