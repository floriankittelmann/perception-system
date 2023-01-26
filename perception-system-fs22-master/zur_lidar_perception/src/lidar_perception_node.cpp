#include <cstdio>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include "pcl_conversions/pcl_conversions.h"
#include "ConeFinder.h"
#include <vector>
#include "Cone.h"
#include "BeamSegmentation.h"

class LidarPerceptionNode : public rclcpp::Node
{
    public:
        LidarPerceptionNode() : Node("lidar_perception_node")
        {
            this->declare_parameter<std::string>("topic_velodyne", "/velodyne_points");
            std::string velodyne_topic;
            this->get_parameter("topic_velodyne", velodyne_topic);

            subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                    velodyne_topic,
                    10,
                    std::bind(&LidarPerceptionNode::topic_callback, this, std::placeholders::_1));
            publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("/lidar_perception/cones/poses", 10);
            this->declare_parameter<bool>("debug_lidar", false);
            this->get_parameter("debug_lidar", debug_lidar_);

            if(debug_lidar_){
                publisherDebug_debugAfterFloorRemoved_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_perception/debug/after_floor_removed", 10);
                publisherDebug_debugAfterVoxelGrid_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_perception/debug/after_voxel_grid", 10);
                publisherDebug_debugAfterClustering_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_perception/debug/after_clustering", 10);

                publisherDebug_debugAfterFocusOnPotentiallCones_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_perception/debug/after_focus_on_potential_cones", 10);
            }
            hasReceivedMsgFirstTime_ = false;
        }

    private:
        std::vector<Cone> conesThisCloud_;
        bool debug_lidar_;
        bool hasReceivedMsgFirstTime_ = false;

        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
        rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr publisher_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisherDebug_debugAfterFloorRemoved_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisherDebug_debugAfterVoxelGrid_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisherDebug_debugAfterClustering_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisherDebug_debugAfterFocusOnPotentiallCones_;


        void debug_point_cloud_(pcl::PointCloud<pcl::PointXYZRGB>::Ptr pointCloudToDebug, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher)
        {
            sensor_msgs::msg::PointCloud2 msg_new;
            pcl::toROSMsg(*pointCloudToDebug, msg_new);
            msg_new.header.frame_id = "velodyne";
            rclcpp::Clock time_pointcloud_msg;
            msg_new.header.stamp = time_pointcloud_msg.now();
            publisher->publish(msg_new);
        }

        void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
        {
            try {
                if(hasReceivedMsgFirstTime_ == false){
                    RCLCPP_INFO(this->get_logger(), "LiDAR Perception Node has received msgs");
                    hasReceivedMsgFirstTime_ = true;
                }

                static pcl::PointCloud<pcl::PointXYZI>::Ptr latestCloud (new pcl::PointCloud<pcl::PointXYZI>);
                pcl::fromROSMsg(*msg, *latestCloud);

                std::vector<int> indices;
                static pcl::PointCloud<pcl::PointXYZI>::Ptr pointsWithoutNaN (new pcl::PointCloud<pcl::PointXYZI>);
                pcl::removeNaNFromPointCloud(*latestCloud, *pointsWithoutNaN, indices);

                ConeFinder activeConeFinder(pointsWithoutNaN, publisherDebug_debugAfterFloorRemoved_);
                std::vector<Cone> currentConesThisCloud;

                pcl::PointCloud<pcl::PointXYZRGB>::Ptr debugCloudAfterRemoveFloor(new pcl::PointCloud<pcl::PointXYZRGB>);
                Eigen::VectorXf floorModelCoeff = activeConeFinder.removeFloorRansac(
                        REGION_OF_INTEREST_PHI,
                        REGION_OF_INTEREST_RADIUS,
                        THRESHOLD_FIND_FLOOR_RANSAC,
                        ANGULAR_THRESHOLD_FIND_FLOOR,
                        MAX_HEIGHT_CONE,
                        debugCloudAfterRemoveFloor);
                if (debug_lidar_){
                    debug_point_cloud_(debugCloudAfterRemoveFloor, publisherDebug_debugAfterFloorRemoved_);
                }

                uint64_t numberOfRemovedPoints = 0;
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr debugCloudAfterVoxelGrid(new pcl::PointCloud<pcl::PointXYZRGB>);
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr debugCloudAfterClusteringPointsToCones(new pcl::PointCloud<pcl::PointXYZRGB>);
                uint32_t numberOfFoundClusters = activeConeFinder.applyEuclideanClusterVoxelGrid(
                        DISTANCE_EUCLIDEAN_CLUSTER,
                        MINIMAL_CLUSTER_SIZE_WITH_VOXEL_GRID,
                        MAXIMAL_CLUSTER_SIZE_WITH_VOXEL_GRID,
                        LEAFE_SIZE_VOXEL_GRID,
                        debugCloudAfterVoxelGrid,
                        debugCloudAfterClusteringPointsToCones
                );
                if (debug_lidar_){
                    debug_point_cloud_(debugCloudAfterVoxelGrid, publisherDebug_debugAfterVoxelGrid_);
                    debug_point_cloud_(debugCloudAfterClusteringPointsToCones, publisherDebug_debugAfterClustering_);
                }

                pcl::PointCloud<pcl::PointXYZRGB>::Ptr debugCloudAfterFocusOnPotentiallyCones(new pcl::PointCloud<pcl::PointXYZRGB>);
                uint32_t numberOfPotentialCones = activeConeFinder.focusOnPotentiallyCones(floorModelCoeff, debugCloudAfterFocusOnPotentiallyCones);
                if (debug_lidar_) {
                    debug_point_cloud_(debugCloudAfterFocusOnPotentiallyCones, publisherDebug_debugAfterFocusOnPotentiallCones_);
                }

                std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> conesMostRecentPointCloud = activeConeFinder.getCloudCones();

                geometry_msgs::msg::PoseArray posearray;
                posearray.header = msg->header;
                //Process all point clouds of the cones (they are allready separated in vector conesMostRecentPointCloud)
                for(uint32_t activeCone = 0; activeCone < conesMostRecentPointCloud.size(); activeCone++) {

                    //It is important to calculate the distance to the cone, before we transform the cloud. Otherwise we'll get the distance from the origin to the cone instead!
                    double xCenterEstimation, yCenterEstimation, zCenterEstimation;
                    ConeFinder::getEstimatedCenterpointOfCone(conesMostRecentPointCloud[activeCone], xCenterEstimation,
                                                              yCenterEstimation, zCenterEstimation);
                    double distanceVelodyneToCone = sqrt(xCenterEstimation * xCenterEstimation + yCenterEstimation * yCenterEstimation);

                    geometry_msgs::msg::Pose pose;
                    pose.position.x = xCenterEstimation;
                    pose.position.y = yCenterEstimation;
                    pose.position.z = zCenterEstimation;
                    posearray.poses.push_back(pose);

                    std::vector<float> lowerLimit, upperLimit;
                    BeamSegmentation::segmentCloudIntoBeams(
                            conesMostRecentPointCloud[activeCone],
                            distanceVelodyneToCone,
                            lowerLimit,
                            upperLimit);

                    //Lets separte the rings
                    std::vector <pcl::PointCloud<pcl::PointXYZI>::Ptr> allRingsOfCone;

                    //We get pack a vector containng all rings of the current cone
                    Cone::separateLayers(conesMostRecentPointCloud[activeCone], allRingsOfCone, lowerLimit, upperLimit);
                    //Process the separated Layers of the cone, and calculate it's parameters
                    std::vector <Cone::LayerOfCone> coneLayerParametric;
                    bool radiusFitSuccessfull = ConeFinder::processSeparatedLayersOfCone(allRingsOfCone, coneLayerParametric);

                    //multiduration4b.push_back(durationTimer.read_ms());
                    if ((coneLayerParametric.size() == 0) || (!radiusFitSuccessfull)) {
                        continue; //Something went wrong, lets try the next possible candidate
                    }

                    //We're now sure, that this is a cone, so lets add it to our varible
                    Cone aSingleCone(conesMostRecentPointCloud[activeCone], coneLayerParametric, currentConesThisCloud.size());
                    currentConesThisCloud.push_back(aSingleCone);
                }
                if(hasReceivedMsgFirstTime_ == false){
                    RCLCPP_INFO(this->get_logger(), "LiDAR Perception Node has published poses");
                    hasReceivedMsgFirstTime_ = true;
                }
                publisher_->publish(posearray);
            } catch (...){
                RCLCPP_INFO(this->get_logger(), "Error appeared processing point-cloud");
            }
        }
};
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LidarPerceptionNode>());
    rclcpp::shutdown();
    return 0;
}