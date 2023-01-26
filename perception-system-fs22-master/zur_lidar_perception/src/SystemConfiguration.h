//
// Created by florian on 06.04.22.
//

#ifndef FS_ZHAW_LIDAR_PERCEPTION_SYSTEMCONFIGURATION_H
#define FS_ZHAW_LIDAR_PERCEPTION_SYSTEMCONFIGURATION_H

/* Lidar settings */
static constexpr double HORIZONTAL_RESOLUTION_OF_LIDAR = 0.1*M_PI/180.0; //Horizontal resolution of lidar in [rad]
static constexpr double VERTICAL_RESOLUTION_OF_LIDAR = 1.3333*M_PI/180.0; //Vertical resolution of lidar, in [rad]
static constexpr double VERTICAL_VIELD_OF_VIEW_LIDAR = 20*M_PI/180.0; //Vertical field of view of the velodyne [rad]
static constexpr double HEIGHT_OPTICAL_CENTER_ABOVE_GROUND = 0.15;//0.55; //Height of the optical center of the sensor above the floor, given in [m]
static const int32_t    NUMBER_OF_BEAMS_OF_VELODYNE = 16; //VLP 16 puck has 16 beams in vertical direction
static constexpr double ANGULAR_OFFSET_PITCH_BETWEEN_LIDAR_AND_IMU = 3*M_PI/180; //The angular offset in pitch from the Lidar to the imu

/* Cone specifications */
static constexpr double UPPER_RADIUS_SMALL_CONE = 0.0225; //Radius on top of a small cone, given in [m]
static constexpr double UPPER_DIAMTER_SMALL_CONE = UPPER_RADIUS_SMALL_CONE * 2; //Diamter on the top of a small cone, given in [m]
static constexpr double LOWER_RADIUS_SMALL_CONE = 0.078; //Radius on the bottom of a small cone, given in [m]
static constexpr double LOWER_DIAMTER_SMALL_CONE = LOWER_RADIUS_SMALL_CONE * 2; //Diamter on the foot of a small cone, given in [m]
static constexpr double HEIGHT_SMALL_CONE = 0.283; //Height of a small cone, given in [m], without the shoulder and the foot plate

static constexpr double UPPER_RADIUS_BIG_CONE = 0.0225; //Radius on top of a big cone, given in [m]
static constexpr double UPPER_DIAMTER_BIG_CONE = UPPER_RADIUS_BIG_CONE * 2; //Diamter on the thop of a small cone, given in [m]
static constexpr double LOWER_RADIUS_BIG_CONE = 0.1; //Radius on the bottom of a big cone, given in [m]
static constexpr double LOWER_DIAMTER_BIG_CONE = LOWER_RADIUS_BIG_CONE*2; //Diamter on the foot of a small cone, given in [m]
static constexpr double HEIGHT_BIG_CONE = 0.47; //Height of a big cone, given in [m], without the shoulder and the foot plate

static const bool       ORANGE_SMALL_CONE_ALLOWED = false; //This flag defines if we're using a neuronal network which supports the orange small cone or not. The small cone is not necessary, since we dont have it on this
//kind of tracks. We only have it on tracks for which we know the layout of the tracks


/* Define the Region of interest to filter the cones from the raw image. For more details see class ConeFinder.cpp*/

//Segment the cloud and remove floor and points outside of region of interest
static constexpr double REGION_OF_INTEREST_PHI = M_PI; //1.10;//M_PI; // in [rad]  applies in removeFloor and in removeFloorRansac
static constexpr double REGION_OF_INTEREST_RADIUS = 50;//3.8;//11; // 50 in [m] applies in removeFloor and in removeFloorRansac
static constexpr double MAX_HEIGHT_CONE = 1.5; //Since it is the roi, give a huge tolerance, in [m]

//Case using ConeFinder::removeFloor
static const uint16_t   NUMBER_OF_INCREMENTS_IN_PHI = 10; //in [-]
static const uint16_t   NUMBER_OF_INCREMENTS_IN_RADIUS = 15; //in [-]
static constexpr double THRESHOLD_FIND_FLOOR = 0.075; //0.075 in [m]
//Case using ConeFinder::removeFloorRansac
static constexpr double THRESHOLD_FIND_FLOOR_RANSAC = 0.03; //in [m]
static constexpr double ANGULAR_THRESHOLD_FIND_FLOOR = 15.0*M_PI/180.0; //Angular threshold to find a perpendicular plane, given in rad

//Parameters radius outlier removal
static constexpr double RADIUS_OUTLIRE_REMOVAL_RADIUS = 0.3; //Radius which is applied to the radius outlier removal filter, given in [m]
static const uint32_t   RADIUS_OUTLIER_REMOVAL_MIN_NUMBER_OF_POINTS = 5;  //Minimal numer of points within radius for radius outlire removal filter

//Euclidean clustering
static constexpr double DISTANCE_EUCLIDEAN_CLUSTER = 0.3;
//Parameters for clustering cloud direct
static const int32_t    MINIMAL_CLUSTER_SIZE = 5; //Minimal number of points to be recognized as cluster
static const int32_t    MAXIMAL_CLUSTER_SIZE = 2000; //Maximal points of a cluster
//Parameters for applying foxelgrid first
static constexpr double  LEAFE_SIZE_VOXEL_GRID = 0.1; //Leafe size of the voxelgrid, given in [m]
static const int32_t     MAXIMAL_CLUSTER_SIZE_WITH_VOXEL_GRID = 300;
static const int32_t     MINIMAL_CLUSTER_SIZE_WITH_VOXEL_GRID = 2;


//Parameter for decision if a cloud is a cone or not
//See also the cone specifications above!
static constexpr double UPPER_DIMENSION_TOLERANCE = 1.5 ; //Tolerance factor to decide wether a bounding box can be from a cone or not, given as factor. This factor can be quite near 1, since we only have to expect get a bit of the floor in the cone
static constexpr double LOWER_DIMENSION_TOLERANCE = 0.25; //Tolerance factor to decide wether a bounding box can be from a cone or not, given as factor We have to be aware not throing cones away which are only represented on two lines
static constexpr double SAFETY_FACTOR_NUMBER_OF_POINTS_ESTIMATION = 1; //We select segements by deciding how many points a cone at a certain distance should have. Since we probably lost a line of the lidar during the segmentation or something like this,
//we give here a safety factor which multiply to the upper limit. The lower limit is devided by this factor. So this factor should roughly be in [1,1.2], but not <1!
static const int32_t    SAFETY_TOLERANCE_NUMBER_OF_POINTS = 0;  //Additional to a safety factor we can give here some safety tolerance. This especially affects the cones with only a few points
static const uint32_t   MINIMAL_NUMBER_OF_POINTS_IN_CLUSTER = 3; //At 6.5 m distance to the lidar a cone have 10 points, so lets take 9 for this threshold


//Parameters of racetrack
static constexpr double THRESHOLD_IDENTIFY_TWO_CONES_AS_ONE = 0.5; //0.5 //if we have to add new cones, we must decide if we allready have this cone of our map (so we modify the existing one) or if this is a new cone.
//At the moment this is realized by the distance of its centers. If this distance is less than this value here, we'll expect it to be the same cone (in a later cloud)
//This distance is given in meters.

static const uint8_t    NUMBER_OF_CONES_REPRESENTING_THE_FINISHING_LINE = 4; //The amount of orange cones, which represents the start / finishing line.
static constexpr double MAXIMUM_ALLOWED_RADIUS_TOLERANCE_TO_IDENTIFY_FINISHING_LINE = 0.3; //maximal tolerance in which the cones must be to be identified as finishing line. Given in [m]
static constexpr double MAXIMUM_ALLOWED_ANGULAR_TOLERANCE_RECTANGLE_TO_IDENTIFY_FINISHING_LINE = 15.0*M_PI/180.0; //maximal tolerance of all angles in our rectangle (which is generated by connection the cones centers). Given in [rad]
static constexpr double MINIMUM_AREA_OF_RECTANGLE_OF_ORANGE_CONES = 0.3 * 3; //this is the minimal area the rectangle of the starting line have (if the cones stands with halve of the distance like specified in the rules)
static constexpr double MAXIMUM_AREA_OF_RECTANGLE_OF_ORANGE_CONES = 1.2 * 6; //this is the maximal area the rectangle of the starting line can have (if the orange cones stay in double of the distance like specified in the rules)
static constexpr double TRESHOLD_MAX_RADIUS_ERROR = 0.001; //the max acceptable avergae of squared error on a the radius estiation of a layer. More than this will skip the whole point cloud

static const std::string     ORANGE_SMALL_CONE = "orSma";//This abbraviation must match the abbraviation used in the matlab file (the way we're naming the output of our neuronal network)
static const std::string     ORANGE_BIG_CONE = "orBig";
static const std::string     BLUE_SMALL_CONE = "blSma";
static const std::string     YELLOW_SMALL_CONE = "yeSma";


//The cones have a score system. The higher the score the more we trust this cone.
static constexpr double MINIMAL_SCORE_FOR_CONE_IS_VALID = 73; // 80; 50(for fast recognicing cones, but bad reliability in color), We have a score system
static constexpr double SCORE_PER_POINT_IN_POINTCLOUD = 1;
static constexpr double SCORE_PER_LAYER_CORRECT_LAYER = 20; //A correct layer is not a dummy layer. A dummy layer is if we found a pointcloud but we'were not able to estimate the radius of the segments. Then we add a dummy layer
static constexpr double SCORE_PER_DUMMY_LAYER = 10; //A dummy layer was a layer if we found a pointcloud but we'were not able to estimate the radius of the segments. In the current version of the software this is not in use anymore. Feel free to remove it
//static const uint32_t   MINIMAL_NUMBERS_OF_POINTS_IN_CLOUD_TO_BE_VALID = 40; //20 (for fast recognicing cones, but bad reliability in color) We will switch a cone to valid not before we reached this amount of points

/* Apperiance of the map, default colors and style*/

//Point cloud related
static const std::vector<uint8_t> DEFAULT_MARKER_COLOR {255,0,0};

static const std::vector<std::vector<uint8_t>> DEFAULT_COLORS {{180,0,0},
                                                               {0, 180,0},
                                                               {0,0, 180},
                                                               {180,180, 0},
                                                               {180,0, 180},
                                                               {0,180, 180},
        //{255,255, 255}, White already in use
                                                               {90,0,0},
                                                               {0, 90,0},
                                                               {0,0, 90},
                                                               {90,90, 0},
                                                               {90,0, 90},
                                                               {0,90, 90},
                                                               {0,0,0}};

#endif //FS_ZHAW_LIDAR_PERCEPTION_SYSTEMCONFIGURATION_H
