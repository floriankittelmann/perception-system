//
// Created by florian on 06.04.22.
//

#include "ConeFinder.h"

bool comparePointcloud(pcl::PointCloud<pcl::PointXYZI>::Ptr pcl1, pcl::PointCloud<pcl::PointXYZI>::Ptr pcl2)
{
    pcl::PointXYZI minPoint1, maxPoint1;
    pcl::getMinMax3D(*pcl1, minPoint1, maxPoint1);

    pcl::PointXYZI minPoint2, maxPoint2;
    pcl::getMinMax3D(*pcl2, minPoint2, maxPoint2);
    return (minPoint1._PointXYZI::x < minPoint2._PointXYZI::x);
}

ConeFinder::ConeFinder(pcl::PointCloud<pcl::PointXYZI>::Ptr latestCloud, rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisherDebug){
    this->latestCloud = latestCloud;

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr emtpyCloud(new pcl::PointCloud<pcl::PointXYZRGB>);
    coloredCloud = emtpyCloud;

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr emtpyCloud2(new pcl::PointCloud<pcl::PointXYZRGB>);
    customUsedCloud = emtpyCloud2;

    pcl::PointCloud<pcl::PointXYZI>::Ptr emtpyCloud3(new pcl::PointCloud<pcl::PointXYZI>);
    cloudInProcess = emtpyCloud3;
    publisherDebug_ = publisherDebug;
}


ConeFinder::~ConeFinder(){}

/**
* @brief ConeFinder::removeFloor First this function focus only on Points in the region of interest (ROI). The ROI is given as a radius in meter and an angle. The image bellow shows how you should interprete this function
* This function applies to the cloud which is saved in the membervariable of the cone finder. We're using the Ransac algorithm to remove the floor in this cloud.
* @param phi Angle of ROI, centrical to car, given in [rad]
* @param radius Radius of ROI, given in [m]
* @param maxConeHeight The max height of the cone, given as absolute value in the cloud. Everything above this value will be croped! the value is given in [m]
* @param thresholdZ The threshold for the plane model segmentation, given in [m]
* @param angularThreshold We're looking for a perpendicular plane to the common Z-Axis. Here we can give a maximal threshold of the plane. This avoid identifying a wall or some big plane in the image instead of the floor. Given in [rad]
* @param floor If you wanna know whats identified as floor, you can hand over this pointer to the function. It contains the selected points of the floor
*/
Eigen::VectorXf ConeFinder::removeFloorRansac(
        double phi,
        double radius,
        double thresholdZ,
        double angularThreshold,
        double maxConeHeight,
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr floor
    ){
    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> pointCloudSegmentWise;

    //PassiveTimer duration;
    //duration.start();

    pcl::PointCloud<pcl::PointXYZI>::Ptr cropedCloud(new pcl::PointCloud<pcl::PointXYZI>);
    float angleOfPoint = 0;
    float halvePhiPositive = static_cast<float>(phi/2);
    float halvePhiNegative = static_cast<float>((-1.0)*phi/2);
    float distanceToOriginSquared = 0;
    float radiusSquared = static_cast<float>(radius * radius);

    BOOST_FOREACH (const pcl::PointXYZI& point, latestCloud->points){
        angleOfPoint = atan2(point._PointXYZI::y , point._PointXYZI::x);
        distanceToOriginSquared = point._PointXYZI::x * point._PointXYZI::x + point._PointXYZI::y * point._PointXYZI::y;

        if(point._PointXYZI::z > maxConeHeight){
            //Do nothing we're outside of the roi in Z-dimension

        } else if((angleOfPoint > halvePhiPositive) || (angleOfPoint < halvePhiNegative)) { //Ok we're out of our regioin of interesst in phi
            //Do nothing with this point, we're out of ROI

        } else if(distanceToOriginSquared > radiusSquared) {
            //Do nothing with this point, we're out of ROI

        } else {
            cropedCloud->push_back(point);
        }
    }

    pcl::SampleConsensusModelPerpendicularPlane<pcl::PointXYZI>::Ptr planeModel (new pcl::SampleConsensusModelPerpendicularPlane<pcl::PointXYZI> (cropedCloud));
    std::vector<int> inliers;

    Eigen::VectorXf coefficients;
    planeModel->setAxis(Eigen::Vector3f (0.0, 0.0, 1.0));
    planeModel->setEpsAngle(angularThreshold);

    pcl::RandomSampleConsensus<pcl::PointXYZI> ransac (planeModel);
    ransac.setDistanceThreshold (thresholdZ);
    ransac.computeModel();
    ransac.getInliers(inliers);
    Eigen::VectorXf modelCoeff;
    ransac.getModelCoefficients(modelCoeff);

    pcl::IndicesPtr indices(new pcl::Indices(inliers));

    pcl::ExtractIndices<pcl::PointXYZI> extract;
    extract.setInputCloud (cropedCloud);
    extract.setIndices (indices);

    //Make this first, since we use the cloud to process as buffer
    if(floor != nullptr){
        extract.setNegative (false); //extract the floor
        extract.filter (*cloudInProcess);
        pcl::copyPointCloud(*cloudInProcess, *floor);
    }

    extract.setNegative (true);
    extract.filter (*cloudInProcess);
    pcl::copyPointCloud(*cloudInProcess, *floor);
    return modelCoeff;
}


/**
 * @brief ConeFinder::applyEuclideanClusterVoxelGrid  Let the class apply the eucleadian cluster to a cloud. The cloud (to which we're applying the cluster) is hard coded. Before we're applying the cluster algorithm
 * we applay a simple voxel grid. Afterwards we're building the clusters (in the reduced cloud). At the end we're choosing the segments by its bounding box in the original cloud. This function has the advantage over
 * ConeFinder::applyEuclideanCluster in the speed we can build the cluster.
 * @param clusterTolerance minimal separation between cluster, in [m]
 * @param minimalClusterSize Minimal number of points to be recognices as cluster, given in the amount of points <b>after</b> the voxelgrid is aplied.
 * @param maximalClusterSize Maximal number of points per cluster , given in the amount of points <b>after</b> the voxelgrid is aplied.
 * @param voxelGridSize Size of the voxel grid (leafe size) in [m]
 * @param cloudAfterVoxelGrid optional you can hand in a pointer to a cloud here. If you do, you get back the cloud after the voxel grid
 * @param segmentedCloud optional you can hand in a pointer to a cloud here. If you do, you get back a colored segmented cloud
 * @return
 */
uint32_t ConeFinder::applyEuclideanClusterVoxelGrid(
        double clusterTolerance,
        int32_t minimalClusterSize,
        int32_t maximalClusterSize,
        double voxelGridSize,
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloudAfterVoxelGrid,
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr segmentedCloud
    ){
    //First we wanna sample the current active cloud down and store the reduced cloud as a local copy
    pcl::PointCloud<pcl::PointXYZI>::Ptr downSampledCloud (new pcl::PointCloud<pcl::PointXYZI>);
    pcl::VoxelGrid<pcl::PointXYZI> voxelGrid;
    voxelGrid.setInputCloud (cloudInProcess);
    float gridSize = static_cast<float>(voxelGridSize);
    voxelGrid.setLeafSize(gridSize, gridSize, gridSize);
    voxelGrid.filter(*downSampledCloud);

    if(cloudAfterVoxelGrid != nullptr){
        pcl::copyPointCloud(*downSampledCloud, *cloudAfterVoxelGrid);
    }

    //After this we apply the euclidean cluster to the reduced cloud (this saves a lot of time)
    std::vector<pcl::Indices> clusterIndicesDownSampledCloud;
    getEuclideanClusteredCloud(downSampledCloud, clusterIndicesDownSampledCloud, clusterTolerance, minimalClusterSize, maximalClusterSize);
    pcl::PointCloud<pcl::PointXYZI>::Ptr singleSegmentOfCloud (new pcl::PointCloud<pcl::PointXYZI>);

    //Since we wanna work in the original cloud, we now have to select our found clusters in the cloud which is currently active
    //Therefore we're looking for min and max values (of the bounding box, and add halve a leave.
    //Afterwards we applay a crop box filter to our found min and max values and select the indices of the active cloud (not the down sampled one)
    //This indices we're going to save in our member variable
    pcl::CropBox<pcl::PointXYZI> boxFilter;
    boxFilter.setInputCloud(cloudInProcess); //as we can see here, the pointer we give to the filter is const (not written cursive). So we'll let the original cloud untouched

    std::vector<pcl::PointXYZI> minPoints, maxPoints;
    pcl::PointXYZI minPointOfCurrentSegment, maxPointOfCurrenSegment;
    float halveALeafe = static_cast<float>(voxelGridSize/2); //The halve size of a leave of the voxel grid
    std::vector<pcl::Indices> clusterIndicesLocal;
    std::vector<int32_t> currentIndicesInt;

    BOOST_FOREACH(const pcl::Indices &indicesOfSegment, clusterIndicesDownSampledCloud){
        pcl::copyPointCloud(*downSampledCloud, indicesOfSegment, *singleSegmentOfCloud);
        pcl::getMinMax3D(*singleSegmentOfCloud, minPointOfCurrentSegment, maxPointOfCurrenSegment);

        //Since we build the voxelgrid we have to increase (or decreas) all points by halve a leafe size (leafe size is the length of an edge of the voxel grid)
        float minX = minPointOfCurrentSegment._PointXYZI::x - halveALeafe;
        float minY = minPointOfCurrentSegment._PointXYZI::y - halveALeafe;
        float minZ = minPointOfCurrentSegment._PointXYZI::z - halveALeafe;

        float maxX = maxPointOfCurrenSegment._PointXYZI::x + halveALeafe;
        float maxY = maxPointOfCurrenSegment._PointXYZI::y + halveALeafe;
        float maxZ = maxPointOfCurrenSegment._PointXYZI::z + halveALeafe;

        boxFilter.setMin(Eigen::Vector4f(minX, minY, minZ, 1.0));
        boxFilter.setMax(Eigen::Vector4f(maxX, maxY, maxZ, 1.0));

        boxFilter.filter(currentIndicesInt);
        clusterIndicesLocal.push_back(pcl::Indices(currentIndicesInt));
    }

    if(segmentedCloud != nullptr) {
        segmentedCloud->clear();
        segmentedCloud->resize(0);
        uint64_t selectedColor = 0;

        for (uint32_t count = 0; count < clusterIndicesLocal.size(); count++) {
            if( selectedColor >= DEFAULT_COLORS.size()){
                selectedColor = 0;
            }

            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloudCluster (new pcl::PointCloud<pcl::PointXYZRGB>);
            pcl::PointXYZRGB aSinglePoint;

            aSinglePoint._PointXYZRGB::r = DEFAULT_COLORS[selectedColor][0];
            aSinglePoint._PointXYZRGB::g = DEFAULT_COLORS[selectedColor][1];
            aSinglePoint._PointXYZRGB::b = DEFAULT_COLORS[selectedColor][2];

            pcl::copyPointCloud(*cloudInProcess, clusterIndicesLocal[count], *cloudCluster);
            BOOST_FOREACH(pcl::PointXYZRGB &point, *cloudCluster){
                point._PointXYZRGB::r = DEFAULT_COLORS[selectedColor][0];
                point._PointXYZRGB::g = DEFAULT_COLORS[selectedColor][1];
                point._PointXYZRGB::b = DEFAULT_COLORS[selectedColor][2];
            }

            selectedColor++;
            *segmentedCloud += *cloudCluster;
            cloudCluster->clear();
            cloudCluster->resize(0);
        }
    }

    clusterIndices.swap(clusterIndicesLocal);
    return static_cast<uint32_t>(clusterIndices.size());
}

/**
 * @brief getEuclideanClusteredCloud Applay an euclidean Cluster filter to a cloud
 * @param source cloud to be filtered
 * @param A vector containing all indices of the cluster (Refering to the source-cloud)
 * @param clusterTolerance minimal separation between cluster, in [m]
 * @param minClusterSize smaller clusters gets removed
 * @param maxClusterSize bigger clusters gets removed
 * @param segmentedCloud destination for the segmented cloud. There are (currently) 14 different colors, if there are more segments it starts again with the first choosen color (red). If this is the nullptr this part is skipped. Use this pointer to verify your algorithm
 * @return the number of clusters, which were found in the cloud
 */
uint32_t ConeFinder::getEuclideanClusteredCloud(
        pcl::PointCloud<pcl::PointXYZI>::ConstPtr source,
        std::vector<pcl::Indices> &clusterIndices,
        double clusterTolerance,
        int32_t minClusterSize,
        int32_t maxClusterSize,
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr segmentedCloud
    ){
    pcl::PointCloud<pcl::PointXYZI>::Ptr localCopyOfSource (new pcl::PointCloud<pcl::PointXYZI>);
    copyPointCloud(*source, *localCopyOfSource);

    pcl::PointCloud<pcl::PointXYZ>::Ptr tempCloud (new pcl::PointCloud<pcl::PointXYZ>);

    // Creating the KdTree object for the search method of the extraction
    pcl::search::KdTree<pcl::PointXYZI>::Ptr tree (new pcl::search::KdTree<pcl::PointXYZI>);
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr clusterCloudCombined (new pcl::PointCloud<pcl::PointXYZRGB>);

    tree->setInputCloud (localCopyOfSource);

    std::vector<pcl::PointIndices> clusterIndicesLocal;

    pcl::EuclideanClusterExtraction<pcl::PointXYZI> ec;
    ec.setClusterTolerance (clusterTolerance);
    ec.setMinClusterSize (minClusterSize);
    ec.setMaxClusterSize (maxClusterSize);
    ec.setSearchMethod (tree);
    ec.setInputCloud (localCopyOfSource);
    ec.extract (clusterIndicesLocal);

    if(segmentedCloud != nullptr) {
        segmentedCloud->clear();
        segmentedCloud->resize(0);
        uint64_t selectedColor = 0;

        for (uint32_t count = 0; count < clusterIndicesLocal.size(); count++) {
            if( selectedColor >= DEFAULT_COLORS.size()){
                selectedColor = 0;
            }

            pcl::PointCloud<pcl::PointXYZRGB>::Ptr cloudCluster (new pcl::PointCloud<pcl::PointXYZRGB>);
            pcl::PointXYZRGB aSinglePoint;

            aSinglePoint._PointXYZRGB::r = DEFAULT_COLORS[selectedColor][0];
            aSinglePoint._PointXYZRGB::g = DEFAULT_COLORS[selectedColor][1];
            aSinglePoint._PointXYZRGB::b = DEFAULT_COLORS[selectedColor][2];

            pcl::copyPointCloud(*cloudInProcess, clusterIndicesLocal[count], *cloudCluster);
            BOOST_FOREACH(pcl::PointXYZRGB &point, *cloudCluster){
                point._PointXYZRGB::r = DEFAULT_COLORS[selectedColor][0];
                point._PointXYZRGB::g = DEFAULT_COLORS[selectedColor][1];
                point._PointXYZRGB::b = DEFAULT_COLORS[selectedColor][2];
            }

            selectedColor++;
            *segmentedCloud += *cloudCluster;
            cloudCluster->clear();
            cloudCluster->resize(0);
        }
    }

    localCopyOfSource->clear();
    localCopyOfSource->resize(0);

    //Apply Typecast from vector<pcl::PointIndices> to vector<pcl::Indices>
    std::vector<pcl::Indices> clusterIdxLocal;
    for(uint32_t count = 0; count < clusterIndicesLocal.size(); count++){
        clusterIdxLocal.push_back(clusterIndicesLocal[count].indices);
    }

    clusterIndices.swap(clusterIdxLocal);
    clusterCloudCombined->clear();
    clusterCloudCombined->resize(0);

    return static_cast<uint32_t>(clusterIndices.size());
}

bool ConeFinder::isDimensionOfConeOK(pcl::PointCloud<pcl::PointXYZI>::ConstPtr pclCluster, int minimalPointsExpected){
    uint32_t lostByDimension = 0;
    uint32_t lostByPoints = 0;
    uint32_t lostByMinimalPointNumber = 0;
    bool isACone = false;
    size_t nofPointsInCloud = pclCluster->size();
    if(nofPointsInCloud < minimalPointsExpected){
        isACone = false;
        lostByMinimalPointNumber++;
    } else if(clusterHasDimensionsOfCone(pclCluster, LOWER_DIAMTER_SMALL_CONE, HEIGHT_SMALL_CONE, LOWER_DIMENSION_TOLERANCE, UPPER_DIMENSION_TOLERANCE)){
        isACone = true;
    } else if(clusterHasDimensionsOfCone(pclCluster, LOWER_DIAMTER_BIG_CONE, HEIGHT_BIG_CONE, LOWER_DIMENSION_TOLERANCE, UPPER_DIMENSION_TOLERANCE)){
        isACone = true;
    }  else {
        isACone = false;
        lostByDimension++;
    }
    return isACone;
}

/**
 * @brief focusOnPotentiallyCones This function dates up the pointlcoud by focusing only on possible cones
 * @param You propably would now on which segments of the point cloud your focusing at. For this case you can hand in a pointer here. If this is not zero, its filled with the points, from which we're expecting them to be a cone
 * @return Number of the possible clouds, which could represent cones
 */
uint32_t ConeFinder::focusOnPotentiallyCones(Eigen::VectorXf modelFloor, pcl::PointCloud<pcl::PointXYZRGB>::Ptr outputCloud){
    std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> objectsSeparated;
    std::vector<bool> segmentIsPotentionallyACone;
    std::vector<double> distanceCenterPoints;
    std::vector<double> zAboveFloorPoints;

    for(uint32_t count = 0; count < clusterIndices.size(); count++){
        pcl::PointCloud<pcl::PointXYZI>::Ptr currentObject (new pcl::PointCloud<pcl::PointXYZI>);
        objectsSeparated.push_back(currentObject);
        copyPointCloud(*cloudInProcess, clusterIndices[count], *objectsSeparated[count]);

        double xCenterCurrent = 0;
        double yCenterCurrent = 0;
        double zCentroidCurrent = 0;
        getEstimatedCenterpointOfCone(objectsSeparated[count], xCenterCurrent, yCenterCurrent, zCentroidCurrent);
        distanceCenterPoints.push_back(xCenterCurrent);
        double floorZCoordinate = -(modelFloor[0]*xCenterCurrent + modelFloor[1]*yCenterCurrent + modelFloor[3]) / modelFloor[2];
        double zAboveFloor = zCentroidCurrent - floorZCoordinate;
        zAboveFloorPoints.push_back(zAboveFloor);
    }

    double zAboveFloorSum = 0;
    int zAboveFloorCount = 0;
    double distanceWithGoodAccuracy = 15;
    for(uint32_t count = 0; count < clusterIndices.size(); count++){
        bool isACone = false;
        if(distanceCenterPoints[count] < distanceWithGoodAccuracy){
            bool isTooClose = distanceCenterPoints[count] < 0.25;
            isACone = this->isDimensionOfConeOK(objectsSeparated[count], 5);
            if(isACone && !isTooClose){
                zAboveFloorCount++;
                zAboveFloorSum = zAboveFloorSum + zAboveFloorPoints[count];
            }
        }
        segmentIsPotentionallyACone.push_back(isACone);
    }

    if (zAboveFloorCount != 0){
        double threeshold = 0.1;
        double zAboveFloorMedium = zAboveFloorSum / (double)zAboveFloorCount;
        double upperBound = zAboveFloorMedium + threeshold;
        double lowerBound = zAboveFloorMedium - threeshold;
        for(uint32_t count = 0; count < clusterIndices.size(); count++) {
            if (distanceCenterPoints[count] >= distanceWithGoodAccuracy) {
                double zCurrent = zAboveFloorPoints[count];
                bool isACone = false;
                if (upperBound >= zCurrent && lowerBound <= zCurrent){
                    isACone = this->isDimensionOfConeOK(objectsSeparated[count], 1);
                    segmentIsPotentionallyACone[count] = isACone;
                }

            }
        }
    }

    assert(segmentIsPotentionallyACone.size() == clusterIndices.size() && std::string("Something went terible wrong, propably an else case have been forgotten, in line "+ std::to_string(__LINE__) + " in file "+ __FILE__).c_str());

    /* generat the output, update the member variables and count the estimated number of segments */
    uint32_t numberOfPotentialCones = 0;
    cloudsOfCones.clear();
    cloudsOfCones.shrink_to_fit();

    for(uint32_t count = 0; count < segmentIsPotentionallyACone.size(); count++){
        if(segmentIsPotentionallyACone[count]){
            pcl::PointCloud<pcl::PointXYZI>::Ptr aSingleCone (new pcl::PointCloud<pcl::PointXYZI>);
            numberOfPotentialCones++;
            copyPointCloud(*objectsSeparated[count], *aSingleCone);
            cloudsOfCones.push_back(aSingleCone);
        } else {} //Do nothingg
    }

    //If the output cloud is requested, generate it here
    if(outputCloud != nullptr) {
        pcl::PointCloud<pcl::PointXYZRGB>::Ptr localCopyOutputCloud (new pcl::PointCloud<pcl::PointXYZRGB>);

        for(uint32_t count = 0; count < segmentIsPotentionallyACone.size(); count ++) {
            if(segmentIsPotentionallyACone[count]){
                //Do only coloring stuff for documentation
                pcl::PointXYZRGB singlePoint;
                singlePoint._PointXYZRGB::r = 0;//DEFAULT_COLORS[count % DEFAULT_COLORS.size()][0];
                singlePoint._PointXYZRGB::g = 255;//DEFAULT_COLORS[count % DEFAULT_COLORS.size()][1];
                singlePoint._PointXYZRGB::b = 0;//DEFAULT_COLORS[count % DEFAULT_COLORS.size()][2];

                BOOST_FOREACH(const pcl::PointXYZI &pt, objectsSeparated[count]->points){
                    singlePoint._PointXYZRGB::x = pt._PointXYZI::x;
                    singlePoint._PointXYZRGB::y = pt._PointXYZI::y;
                    singlePoint._PointXYZRGB::z = pt._PointXYZI::z;
                    localCopyOutputCloud->push_back(singlePoint);
                }
            } else {} //Do nothing, segment is not a cone
        }

        //Make sure cloud is not empty (ROS crashes on an empty cloud)
        if(localCopyOutputCloud->size() == 0){
            pcl::PointXYZRGB aSinglePoint;
            aSinglePoint._PointXYZRGB::x = 0;
            aSinglePoint._PointXYZRGB::y = 0;
            aSinglePoint._PointXYZRGB::z = 0;
            aSinglePoint._PointXYZRGB::r = 255;
            aSinglePoint._PointXYZRGB::g = 255;
            aSinglePoint._PointXYZRGB::b = 255;
            localCopyOutputCloud->push_back(aSinglePoint);
        }
        localCopyOutputCloud->swap(*outputCloud);
    } else{} //Do nothing no output required


    return numberOfPotentialCones;
}

/**
 * @brief ConeFinder::clusterHasDimensionsOfCone An easy way to check if a certain gloud could be a cone, is by checking it's bounding box. If the box mets an known cone within a certain tolerance the cloud can be a cone, otherwise we can be quite sure, that we found something else.
 * Since we have discrete noisy data we have to add a tolerance. We'll return true if we fullfill the given bounding box in both dimension. Bellow you can find the way we'use the tolerance factor:<br>
 * Measure the bounding box of the cloude => <i>measuredBoundingBox</i><br>
 * A single dimension is true if (eg. horizontal dimension):<br>
 * (<i>measuredBoundingBox * lowerToleranceFactor </i>) &lt; <i>boundingBoxHorizontal</i> &lt; (<i>measuredBoundingBox * upperToleranceFactor </i>)<br>
 * Further this function does not allow finding a cone which is not on the ground.
 * @param cloud the cloud which we wanna check, if it's probable a cone
 * @param boundingBoxHorizontal the horizontal dimension of the bounding box (diameter of cone), given in [m]
 * @param boundingBoxVertical the vertical dimension of the bounding box (height of cone), given in [m]
 * @param lowerToleranceFactor since we have discrete and noisy data, we should add some tolerance to the estimated box. This factor applies to the found values, to estimate the lower limit (to be detected as cone), it should be in [0,1]
 * @param upperToleranceFactor since we have discrete and noisy data, we should add some tolerance to the estimated box.  This factor applies to the found values, to estimate the upper limit (to be detected as cone), it should be in [1,5]
 * @return true if the dimension could represent a cone, false if not.
 */
bool ConeFinder::clusterHasDimensionsOfCone(
        pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud,
        double boundingBoxHorizontal,
        double boundingBoxVertical,
        double lowerToleranceFactor,
        double upperToleranceFactor
    ){
    pcl::PointXYZI minPoint, maxPoint;
    pcl::getMinMax3D(*cloud, minPoint, maxPoint);

    float dX = maxPoint._PointXYZI::x - minPoint._PointXYZI::x;
    float dY = maxPoint._PointXYZI::y - minPoint._PointXYZI::y;
    float dZ = maxPoint._PointXYZI::z - minPoint._PointXYZI::z;
    float width = std::max(dY, dX); //use the maximum, since we have a round shaped object

    bool heightOK = true;
    /*if ( (boundingBoxVertical * lowerToleranceFactor <= dZ) && (dZ <= boundingBoxVertical * upperToleranceFactor)){
        heightOK = true;
    } else {
        heightOK = false;
    }*/

    bool widthOk = false;
    if((boundingBoxHorizontal * lowerToleranceFactor <= width) && (width <= boundingBoxHorizontal * upperToleranceFactor)){
        widthOk = true;
    }

    bool levelOfConeOk = false;
    if(static_cast<double>(maxPoint._PointXYZI::z) < (HEIGHT_BIG_CONE - HEIGHT_OPTICAL_CENTER_ABOVE_GROUND)){
        levelOfConeOk = true;
    }

    return (widthOk && heightOK && levelOfConeOk);
}

/**
 * @brief ConeFinder::getEstimatedCenterpointOfCone This function tries simply to estimated the center of a cone. therefore we're taking the radius and use our knowledge of the centroid to calculate a better estimaten for the center
 * @param cloud the cloud for which we wanna have the estimation
 * @param xCenterEstimation destiatno for the estimated for center in x direction, given in [m]
 * @param yCenterEstimation destiatno for the estimated for center in y direction, given in [m]
 * @param zCenterEstimation destiatno for the estimated for center in z direction, given in [m]
 * @param estimatedRadiusOfCone if we have a good idea for the radius we can give this idea here, otherwise we're using the average radius of small cones
 */
void ConeFinder::getEstimatedCenterpointOfCone(pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud, double &xCenterEstimation, double &yCenterEstimation, double &zCenterEstimation, double estimatedRadiusOfCone){
    double xCentroid, yCentroid, zCentroid;
    getCenteroidOfCloud(cloud, xCentroid, yCentroid, zCentroid);
    double angleToCenter = atan2(yCentroid, xCentroid);
    double distanceCentroidToRadius = estimatedRadiusOfCone * 2  / (M_PI); //on a semi circle the distance from the center to the centroid is r * l / b (r = radius, l = length of the sekante, b = length of bogen)

    xCenterEstimation = cos(angleToCenter) * distanceCentroidToRadius + xCentroid;
    yCenterEstimation = sin(angleToCenter) * distanceCentroidToRadius + yCentroid;
    zCenterEstimation = zCentroid;
}

/**
 * @brief ConeFinder::estimatePointsOfCone If we wanna check if a cluster can be a cone, one possibility is doing it by the number of points. Since we know the resolution we can estimate how many points represents a cone.
 * @param distanceToLidar The distance of the lidar to the center off all points (radius), ginve in [m]. Here you can just use the average off all points
 * @param upperPointLimit Reference to the variable in which we would have the upper limit of the points, after this function has been finished
 * @param lowerPointLimit Reference to the variable in which we would have
 * @param safetyFactor since we propably lose some points (which theoretically of course should be segmented) we use a safety factor at the end of the function, to extend the field of possible values
 * @param additionalAllowedOffset for Cones which are far away, we might not are in tolerance with a single factor, since it might have 10 instead of 11 points, but using a factor will not even change the resulte. therefore we have an allowable static offset
 */
void ConeFinder::estimatePointsOfCone(double distanceToLidar,  uint32_t& upperPointLimit, uint32_t& lowerPointLimit, double safetyFactor, uint16_t additionalAllowedOffset){
    //This new function follows the documentation of the master thesis
    upperPointLimit = 0;
    lowerPointLimit = 0;
    double heightOneLayer = 2*tan(VERTICAL_RESOLUTION_OF_LIDAR/2)*distanceToLidar;
    for(uint32_t count = 0; count < NUMBER_OF_BEAMS_OF_VELODYNE; count++){
        double h = HEIGHT_OPTICAL_CENTER_ABOVE_GROUND + tan( (-1)*VERTICAL_VIELD_OF_VIEW_LIDAR / 2 + count * VERTICAL_RESOLUTION_OF_LIDAR) * distanceToLidar;
        //Process upper limit
        if( (h < (-1)*heightOneLayer) || (h > HEIGHT_BIG_CONE) ){
            //Do nothing, skip this
        } else {
            upperPointLimit += static_cast<uint32_t>(35.1 / distanceToLidar + 1); //round up, see documentation for constant 35.1
        }

        //process lower limit
        if( ( h < heightOneLayer) || (h > HEIGHT_SMALL_CONE) ) {
            //Do nothing, skip this
        } else {
            lowerPointLimit += 28.8 / distanceToLidar; //round down, see documentation for constant 28.8
        }
    }

    lowerPointLimit = std::max(uint32_t(0), static_cast<uint32_t>(1.0/safetyFactor * (lowerPointLimit-additionalAllowedOffset) +0.5));
    upperPointLimit = std::max(uint32_t(0), static_cast<uint32_t>(safetyFactor * (upperPointLimit+additionalAllowedOffset)+0.5));

    return;
}

/**
 * @brief ConeFinder::getCenteroidOfCloud Calculate the centroid of a cloud
 * @param cloud Cloud to calculate the centroid from
 * @param xCentroid reference to the variable in which we wanna save the center in x-Dirction, return in [units of cloud]
 * @param yCentroid reference to the variable in which we wanna save the center in y-Dirction, return in [units of cloud]
 * @param zCentroid reference to the variable in which we wanna save the center in z-Dirction, return in [units of cloud]
 */
void ConeFinder::getCenteroidOfCloud(pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud, double &xCentroid, double &yCentroid, double &zCentroid){
    double xCentroidLocal = 0;
    double yCentroidLocal = 0;
    double zCentroidLocal = 0;
    pcl::PointXYZI pt;


    BOOST_FOREACH(const pcl::PointXYZI &pt, cloud->points){
        xCentroidLocal += static_cast<double>(pt._PointXYZI::x);
        yCentroidLocal += static_cast<double>(pt._PointXYZI::y);
        zCentroidLocal += static_cast<double>(pt._PointXYZI::z);
    }

    if(cloud->size() > 0){
        xCentroidLocal = xCentroidLocal / cloud->size();
        yCentroidLocal = yCentroidLocal / cloud->size();
        zCentroidLocal = zCentroidLocal / cloud->size();
    } else {
        //assert(false && string("something went terible wrong, got a cloud with size 0, in line" + to_string(__LINE__)+ "of file "+__FILE__).c_str());
    }

    xCentroid = xCentroidLocal;
    yCentroid = yCentroidLocal;
    zCentroid = zCentroidLocal;
}

/**
 * @brief getCloudCones Get the vector with pointers to pointclouds. Each of the pointers contains a reference of a cloud, which was classified as a cone (of the track)
 * @return vector with pointers
 */
std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> ConeFinder::getCloudCones(){
    return cloudsOfCones;
}

/**
 * @brief ConeFinder::processSeparatedLayersOfCone This function extract features from a point cloud, which contains a single layer of the lidar, which represents the cone on one point
 * @param coneAsPointCloudLayers Hand in a vector containing pointers to pointclouds, each of the cloud, should represent one ray of the lidar on a cone
 * @param coneAsLayers a reference to write in the extracted parameters
 * @param treshold maximale acceptable error on squared radius error, if this fails for a layer, we interupt the process and return false
 * @return true on success, false if at least one layer was not processed successfully.
 */
bool ConeFinder::processSeparatedLayersOfCone(const std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> coneAsPointCloudLayers, std::vector<Cone::LayerOfCone> &coneAsLayers, double treshold){
    std::vector<Cone::LayerOfCone> coneAsLayerLocal;

    std::vector<double> allPossibleRadius;
    double radiusIncrement = 0.0005;
    for(double currentRadius = UPPER_RADIUS_SMALL_CONE; currentRadius < LOWER_RADIUS_BIG_CONE + radiusIncrement; currentRadius += radiusIncrement){
        allPossibleRadius.push_back(currentRadius);
    }

    //We now have the clouds of each ring separatet. lets find its radius and center points.
    for(uint32_t ringCount = 0; ringCount < coneAsPointCloudLayers.size(); ringCount++){
        //therefore we need an inital value to start, using the centroid will be a good idea

        double xCenter = 0;
        double yCenter = 0;
        double zCentroid = 0;
        //double  radius = 0;
        ConeFinder::getEstimatedCenterpointOfCone(coneAsPointCloudLayers[ringCount], xCenter, yCenter, zCentroid);

        std::vector<double> errorOfRadius;
        double dX = 0;
        double dY = 0;
        //std::cout << "All Possiuble Radius Size: " << allPossibleRadius.size() << std::endl;
        for(uint32_t radiusCount = 0; radiusCount < allPossibleRadius.size() ; radiusCount++){
            errorOfRadius.push_back(0);
            BOOST_FOREACH(const pcl::PointXYZI &pt, coneAsPointCloudLayers[ringCount]->points){
                dX = xCenter - pt._PointXYZI::x;
                dY = yCenter - pt._PointXYZI::y;
                //build error
                double error = ( sqrt(dX*dX + dY*dY) - allPossibleRadius[radiusCount]);
                //And now square it
                errorOfRadius[radiusCount] += error*error;

            }
            //calculate averaged squared error
            errorOfRadius[radiusCount] /= coneAsPointCloudLayers[ringCount]->size();
        }

        //Now easy can figure out which radius fits the best, lets add it to our local vector
        double minValue = 999999999;
        double bestRadius = UPPER_RADIUS_SMALL_CONE;
        for(uint32_t radiusCount = 0; radiusCount < allPossibleRadius.size() ; radiusCount++){
            if(errorOfRadius[radiusCount] < minValue){
                //Oh we found a new best fitting radius, lets take this
                minValue = errorOfRadius[radiusCount];
                bestRadius = allPossibleRadius[radiusCount];
            }
        }

        if(minValue > treshold){
            return false;
        } else {} //Do nothing, proceed as normal

        Cone::LayerOfCone aSingleLayer;
        aSingleLayer.xCenter = xCenter;
        aSingleLayer.yCenter = yCenter;
        aSingleLayer.radius = bestRadius;
        aSingleLayer.zCentroid = zCentroid;
        coneAsLayerLocal.push_back(aSingleLayer);
        //std::cout << coneAsLayerLocal.size() << std::endl;
    }
    coneAsLayerLocal.swap(coneAsLayers);
    return true;
}