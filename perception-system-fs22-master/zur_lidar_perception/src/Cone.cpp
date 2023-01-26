/*
 * Cone.h
 * Copyright (c) 2020, ZHAW
 * All rights reserved.
 *
 *  Created on: 03.07.2020
 *      Author: Jérome Perdrizat
 */

#include "Cone.h"


#define C_OUT(varName) std::cout<<"Cone: Line: "<<__LINE__<<"  "<< #varName <<": "<<varName<<std::endl
#define TRACE std::cout<<"Cone: Trace line: "<<__LINE__<<std::endl;
#define TRACE_C(comment) std::cout<<"Cone: Comment: "<<#comment <<"  Trace line: "<<__LINE__<<std::endl;


using namespace std;

__inline__ double getHeightOfSegmentDependingOnRadius(double radius){
    //We previously solved the equation for the big cone. This equation leads to the function h(r) = m*r+q using the small cone results in
    //     0.283 = m*0.025 + q
    //         0 = m*0.078 + q
    //Solved for the big cone, since the error to the small cone in this case is acceptable
    //the result is h(r) = -5.33962*r + 0.416491
    //If we apply this to a small cone, we just aligne it on top with e little error (the small cone is now able to be 0.3385 m height, not only 0.28 m, but this does not matter for the histograms)
    //Otherwise when using the small cone, we'll get negative values for the big cone, and this seems worse
    return (-5.33962*radius + 0.416491);
}

/**
 * @brief Cone::Cone An object to represent a single cone of the race track. This cone has attributes (like position, size and color). further it containts its own point cloud, which you should grow continously
 * @param cloudOfCone the inital cloud of the cone, we will let it grow on each step
 * @param coneAsPointCloudLayers to have the most important data of the cone easy acceable we parametrizes the cone, in different layers. Each layer represent a single ray of the lidar whcih hit the cone
 * @param idOfCone to identify this cone we need unique ID. You can give it an id here, but you're responsible to keep it unique!
 */
Cone::Cone(pcl::PointCloud<pcl::PointXYZI>::Ptr cloudOfCone, std::vector<LayerOfCone> coneAsParametericLayers, uint64_t idOfCone){
    pcl::PointCloud<pcl::PointXYZI>::Ptr emptyCloud (new pcl::PointCloud<pcl::PointXYZI>);
    this->cloudOfCone = emptyCloud;
    stateOfCone = CONE_EXISTS;
    xCenterOnInstantiation = 0;
    xCenterMostPrecise = 0;
    yCenterOnInstantiation = 0;
    yCenterMostPrecise = 0;
    numberOfPoints = 0;
    distanceToOrigin = 0;

    histogramGenerated = false;
    this->idOfCone = idOfCone;
    coneColor = COLOR_UNKNOWN;
    coneSize = SIZE_UNKNOWN;

    double xCenterAverageOnInstantiation = 0;
    double yCenterAverageOnInstantiation = 0;

    if(coneAsParametericLayers.size() == 0){
        //RCLCPP_INFO(node_->get_logger(), "You should not hand in an empty vector to function updateMemberVariables in file Cone.cpp");
        //If this happen we would have a division by zero
        return;
    } else {}// do nothign

    for (uint32_t count = 0; count < coneAsParametericLayers.size(); count++){
        xCenterAverageOnInstantiation += coneAsParametericLayers[count].xCenter;
        yCenterAverageOnInstantiation += coneAsParametericLayers[count].yCenter;
    }

    xCenterOnInstantiation = xCenterAverageOnInstantiation / coneAsParametericLayers.size();
    yCenterOnInstantiation = yCenterAverageOnInstantiation / coneAsParametericLayers.size();

    scoreOfCone = 0;

    addNewData(cloudOfCone, coneAsParametericLayers);
}


/**
 * @brief Cone::Cone Constructor for a dummy cone. You add no point cloud just a center and a cone type
 * @param xCenter center in x-Dimension, given in [m]
 * @param yCenter center in y-Dimension, given in [m]
 * @param idOfCone to identify this cone we need unique ID. You can give it an id here, but you're responsible to keep it unique!
 * @param coneColor Color of the cone
 * @param coneSize Size of the cone
 */
/*Cone::Cone(double xCenter, double yCenter, uint64_t idOfCone, Color coneColor, Size coneSize){
    xCenterOnInstantiation = xCenter;
    xCenterMostPrecise = xCenter;
    yCenterOnInstantiation = yCenter;
    yCenterMostPrecise = yCenter;
    this->coneColor = coneColor;
    this->coneSize = coneSize;
    this->idOfCone = idOfCone;
    stateOfCone = CONE_EXISTS;

    pcl::PointCloud<pcl::PointXYZI>::Ptr emptyCloud (new pcl::PointCloud<pcl::PointXYZI>);
    this->cloudOfCone = emptyCloud;
    numberOfPoints = 0;
    distanceToOrigin = 0;
    histogramGenerated = false;
}*/




Cone::~Cone(){
}

/**
 * @brief Cone::getXCenterOnInstantiation Return the xCenter of the first instantiation of this cone. This is never updated
 * @return xCenter in [m] as distance to origin of pointcloud
 */
double Cone::getXCenterOnInstantiation() const{
    return xCenterOnInstantiation;
}

/**
 * @brief Cone::getYCenterOnInstantiation Return the xCenter of the first instantiation of this cone. This is never updated
 * @return YCenter in [m] as distance to origin of pointcloud
 */
double Cone::getYCenterOnInstantiation() const{
    return yCenterOnInstantiation;
}

/**
 * @brief Cone::getXCenterMostPrecise Return the xCenter which we expect to be most precise. Since we add every new measurement to this center
 * @return xCenter in [m] as distance to origin of pointcloud
 */
double Cone::getXCenterMostPrecise() const{
    return xCenterMostPrecise;
}

/**
 * @brief Cone::getXCenterMostPrecise Return the xCenter which we expect to be most precise. Since we add every new measurement to this center
 * @return xCenter in [m] as distance to origin of pointcloud
 */
double Cone::getYCenterMostPrecise() const{
    return yCenterMostPrecise;
}

/**
 * @brief Box::getPointerToCloudOfBox return the pointer to the image, which is used for the feature detection
 * @return pointer to final image. This pointer is Const!
 */
pcl::PointCloud<pcl::PointXYZI>::Ptr Cone::getPointerToCloud(){
    return cloudOfCone;
}

/**
 * @brief Cone::getDistanceToOrigin This function returns the actual most precise value from this cone to the origin
 * @return distance to origin (in common the map frame) in [m]
 */
double Cone::getDistanceToOrigin() const{
    return distanceToOrigin;
}

/**
 * @brief Cone::isValid Check if this cone is valid. It is invalid if it got no data until now, or if we identified it as a doubled cone
 * @return true if it's valid, false if not
 */
bool Cone::isValid(){
    return ( (stateOfCone == CONE_IS_VALID) || (stateOfCone == CONE_IS_LOCKED));
}

/**
 * @brief Cone::setInvalid Set the isValid flag of this cone to false.
 */
void Cone::setInvalid(){
    stateOfCone = IS_SET_INVALID_MANUALLY;
}

/**
 * @brief Cone::isSetInvalidManually Checks if we manually set this cone invalid
 * @return true if is set invalid manually, false if not
 */
bool Cone::isSetInvalidManually() const{
    return (stateOfCone == IS_SET_INVALID_MANUALLY);
}

/**
 * @brief Cone::coneIsLocked Check if cone is locked
 * @return true if locked, false if not
 */
bool Cone::coneIsLocked(){
    return (stateOfCone == CONE_IS_LOCKED);
}

/**
 * @brief Cone::lockCone Lock this cone. No modifications are possible anymore
 */
void Cone::lockCone(){
    stateOfCone = CONE_IS_LOCKED;
}

/**
 * @brief Cone::getIdOfCone get the cones current id
 * @return id of the cone
 */
uint64_t Cone::getIdOfCone(){
    return idOfCone;
}

/**
 * @brief Cone::forceState this function forces a certain state to the cone.
 * @warning Caution adding new data will still change back the state to the default value
 * @param targetState state to be forecd
 */
void Cone::forceState(Cone::StateOfCone targetState){
    stateOfCone = targetState;
}

/**
 * @brief Cone::checkDistanceToCenter Sometimes we wanna check how far a position is located from the cones center.
 * @param xVal X-Coordinate of the target position, given in [m]
 * @param yVal Y-Coordinate of the target position, given in [m]
 * @return distance to target position, in [m]
 */
double Cone::getDistanceToCenter(double xVal, double yVal) const{
    double dx = xVal - xCenterMostPrecise;
    double dy = yVal - yCenterMostPrecise;
    return sqrt(dx*dx +  dy*dy);
}

/**
 * @brief Cone::getDistanceToCenter This function checks the distance of the two centers. (The center of this cone and the center of the cone which is given as argument)
 * @param otherCone Cone to check the distance to this center
 * @return distance of the two centers, given in [m]
 */
double Cone::getDistanceOfCenters(const Cone &otherCone) const{
    double dx = otherCone.getXCenterMostPrecise() - xCenterMostPrecise;
    double dy = otherCone.getYCenterMostPrecise() - yCenterMostPrecise;
    return sqrt(dx*dx +  dy*dy);
}


/**
 * @brief Cone::setColorOfCone Set cone to a certain color. Calling this function locks the cone
 * @param color color which we wanna set to the cone
 */
void Cone::setColorOfCone(Cone::Color color){
    coneColor = color;
}

/**
 * @brief Cone::setSizeOfCone Set cone to a certain size
 * @param size size we wanna set to the cone
 */
void Cone::setSizeOfCone(Cone::Size size){
    coneSize = size;
}

/**
 * @brief Cone::getColorOfCone get the color of this cone
 * @return color of cone as value of enum
 */
Cone::Color Cone::getColorOfCone() const{
    return coneColor;
}

/**
 * @brief Cone::getSizeOfCone get the size of this cone Calling this function locks the cone
 * @return size of cone as value of enum
 */
Cone::Size Cone::getSizeOfCone() const {
    return coneSize;
}

/**
 * @brief Cone::setIdOfCone Forces a new Id to this cone. Be carfully when using this function. This could lead to unexpected behaviour
 * @param newId
 */
void Cone::setIdOfCone(uint64_t newId){
    idOfCone = newId;
}

/**
 * brief Cone::getStateOfCone Get the current state of the cone
 * @return Active state of cone
 */
Cone::StateOfCone Cone::getStateOfCone() const {
    return stateOfCone;
}

/**
 * @brief Cone::getScoreOfCone return the current active plausibility score of this cone
 * @return
 */
double Cone::getScoreOfCone() const{
    return scoreOfCone;
}


/**
 * @brief Cone::getScoreByLayer Get the score value provided by the layers
 * @return score by layers in point
 */
double Cone::getScoreByLayer() const{
    return SCORE_PER_LAYER_CORRECT_LAYER * countCorrectLayers(allLayers);
}

/**
 * @brief Cone::getScoreByPoints Get the score value provided by points in cloud
 * @return score by points in cloud
 */
double Cone::getScoreByPoints() const {
    return SCORE_PER_POINT_IN_POINTCLOUD * cloudOfCone->size();
}

/**
 * @brief Cone::fitCircle This function is sourced from <a href="https://www.google.co.uk/url?sa=t&rct=j&q=&esrc=s&source=web&cd=&cad=rja&uact=8&ved=2ahUKEwjvx8meyobrAhVMsKQKHQEkCNcQFjACegQIBhAB&url=http%3A%2F%2Fwww.mit.edu%2Fcourse%2F6%2F6.837%2Fsrc%2Fglut-3.7%2Fprogs%2Fexamples%2Fcirclefit.c&usg=AOvVaw1hoE3B5MO7mgcDYj7Vimma"> MIT </a>
 * It provides a numerical solver to fit a parametric circle into given points. The circle is parametric in it's center (X and Y axis) and it's Radius
 * @param cloud A cloud from which we're expecting to contain points of a twodimensional circle
 * @param xInitialValue start point for the iteration in X, given in [m]. A good value here is the centroid of all points.
 * @param yInitialValue start point for the iteration in Y, given in [m]. A good value here is the centroid of all points.
 * @param maxIterations After maximal this number of iteration the algorithm stops
 * @param tolerance Tolerance which must be satisfied to stop iteration and accept result
 * @param xCenter target for the xCenter of the found circle, given in [m]
 * @param yCenter target for the yCenter of the found circle, given in [m]
 * @param radius target for the radius of the circle, given in [m]
 * @return the number of iteration, if the tolerance was satisfied, otherwise it returns -1
 */
int32_t Cone::fitCircleToRing(pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud, double xInitialValue, double yInitialValue, uint32_t maxIterations, double tolerance, double &xCenter, double &yCenter, double &radius)
{
    double a = 0;
    double b = 0;
    double r = 0;

    /* compute the average of the data points */
    int32_t i = 0;
    uint32_t j = 0;

    uint64_t N = cloud->size();


    /* initial guess */
    a = xInitialValue;
    b = yInitialValue;

    for (j = 0; j < maxIterations; j++) {
        /* update the iterates */
        double a0 = a;
        double b0 = b;

        /* compute average L, dL/da, dL/db */
        double LAvr = 0.0;
        double LaAvr = 0.0;
        double LbAvr = 0.0;

        for (i = 0; i < N; i++) {
            double dx = cloud->at(i)._PointXYZI::x - a;
            double dy =cloud->at(i)._PointXYZI::y - b;
            double L = sqrt(dx * dx + dy * dy);
            if (fabs(L) > tolerance) {
                LAvr += L;
                LaAvr -= dx / L;
                LbAvr -= dy / L;
            }
        }

        LAvr /= N;
        LaAvr /= N;
        LbAvr /= N;

        a = xInitialValue + LAvr * LaAvr;
        b = yInitialValue + LAvr * LbAvr;
        r = LAvr;

        if (fabs(a - a0) <= tolerance && fabs(b - b0) <= tolerance){
            break;
        } else {} //Do nothing
    }

    xCenter = a;
    yCenter = b;
    radius = r;

    return (j < maxIterations ? j : -1);
}

/**
 * @brief Cone::separateLayers This function trys to estimate the different layers of a cone. Each of the layers represents one of the 16 rays of the lidar. To segment the cloud, we're using z-Values, as limits
 * @param cloud this cloud should contain a single cone, segmented and classified before
 * @param ringsOfCone the target for the pointers to return the ring. Each entry of the vector represents the pointer to one of the rings
 * @param lowerLimits This vector should contains the lower limits of the z-Values we're estimating for each ring
 * @param upperLimits  This vector should contains the upper limits of the z-Values we're estimating for each ring
 * @warning This two vectors (lowerLimits and upperLimits) might be modified. If there is now data within a certain segment, the segmend gets killed
 */
void Cone::separateLayers(pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud, std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &ringsOfCone, vector<float> &lowerLimits, vector<float> &upperLimits){
    //First instantiate clouds for all Pointers. Since we know that it must have the same amount of rings on lider, as the size of found segments in the histogram, we can use this value
    for (uint32_t activeRing = 0; activeRing < lowerLimits.size(); activeRing++){
        pcl::PointCloud<pcl::PointXYZI>::Ptr aSingleRing (new pcl::PointCloud<pcl::PointXYZI>);
        ringsOfCone.push_back(aSingleRing);
    }
//    cout<<"Cloud originally has: "<<cloud->size()<<" points. and we're using the following limits: "<<endl;
//    for (uint32_t segmentCount = 0; segmentCount < lowerLimits.size(); segmentCount ++)
//        cout<<"lower: "<<lowerLimits[segmentCount]<<"     upper: "<<upperLimits[segmentCount]<<endl;

    //Now we have an empty cloud for each of the ring (of the current cone)
    float zValue = 0;
    BOOST_FOREACH(const pcl::PointXYZI &point, cloud->points){
        zValue = point._PointXYZI::z;
        for (uint32_t segmentCount = 0; segmentCount < lowerLimits.size(); segmentCount ++) {
            if( (zValue >= lowerLimits[segmentCount]) && (zValue <= upperLimits[segmentCount])){
                ringsOfCone[segmentCount]->push_back(point);
            }
        }
    }


    //Now we might have some rings which not contains any data, lets delete it right now
    for(int32_t count = static_cast<int32_t>(ringsOfCone.size() - 1); count >= 0; count--){
//        cout<<"Ring "<<count<<" has: "<<ringsOfCone[static_cast<uint32_t>(count)]->size()<<" points. Lowre Limit : "<<lowerLimits[count]<<"   upperLimit: "<<upperLimits[count]<<endl;
        if(ringsOfCone[static_cast<uint32_t>(count)]->size() == 0){
            ringsOfCone.erase(ringsOfCone.begin() + count);
            lowerLimits.erase(lowerLimits.begin() + count);
            upperLimits.erase(upperLimits.begin() + count);
        }
    }

    ringsOfCone.shrink_to_fit();
    upperLimits.shrink_to_fit();
    lowerLimits.shrink_to_fit();

    return;
}

/**
 * @brief Cone::getScoreOfCone Calculate the current score of this cone
 * @param allLayers From this layers we wanna calulate the score
 * @param numberOfPoints This number of points also affects the score
 * @return The score of the given set of parameters
 */
double Cone::getScoreOfCone(const std::vector<std::vector<LayerOfCone>> &allLayers, uint64_t numberOfPoints){
    double scoreByPoints = SCORE_PER_POINT_IN_POINTCLOUD * numberOfPoints;
    double scoreByValidLayers = SCORE_PER_LAYER_CORRECT_LAYER * countCorrectLayers(allLayers);
    double scoreByDummyLayers = SCORE_PER_DUMMY_LAYER * countDummyLayers(allLayers);

    tempScorePoints = scoreByPoints;
    tempScoreByValidLayers = scoreByValidLayers;
    tempScoreByDummyLayers = scoreByDummyLayers;
    return (scoreByPoints + scoreByValidLayers + scoreByDummyLayers);
}

/**
 * @brief Cone::getColorOfConeAsString Returns the color of this cone as sting
 * @return string of color
 */
std::string Cone::getColorOfConeAsString() const{
    return getColorAsString(coneColor);
}

/**
 * @brief Cone::getSizeOfConeAsString Returns the size of this cone as sting
 * @return string of size
 */
std::string Cone::getSizeOfConeAsString() const{
    return getSizesAsString(coneSize);
}

/**
 * @brief Cone::getColorAsString get the string of the name from an enum value
 * @param color color to be cast into a string
 * @return string of color value
 */
std::string Cone::getColorAsString(Color color) const{
    switch(color){
        case YELLOW: return "YELLOW";
        case BLUE: return "BLUE";
        case ORANGE: return "ORANGE";
        case COLOR_UNKNOWN: return "COLOR_UNKNOWN";
        default:
            cout<<"you forgot to implement this case for the color value. Happend on line: "<<__LINE__<<" in file: "<<__FILE__<<std::endl;
            return "dontKnow";
    }
    return "dontKnow";
}

/**
 * @brief Cone::getSizesAsString get the string of the name from an enum value
 * @param size size to be cast into a string
 * @return string of size value
 */
std::string Cone::getSizesAsString(Size size) const{
    switch(size){
        case SMALL: return "SMALL";
        case BIG: return "BIG";
        case SIZE_UNKNOWN: return "SIZE_UNKNOWN";
        default:
            cout<<"you forgot to implement this case for the size value. Happend on line: "<<__LINE__<<" in file: "<<__FILE__<<std::endl;
            return "dontKnow";
    }
    return "dontKnow";
}


/**
 * @brief Cone::getStateOfParameters Checks what is the appropriate state, depending on some values
 * @param currentState The state from which we wanna check the next state
 * @param score score for which we wanna see whats the next state
 * @param numberOfPoints The number of points in our clouds
 * @return The state depending on the current state and on the score
 */
Cone::StateOfCone Cone::getStateOfParameters(StateOfCone currentState, double score, uint64_t numberOfPoints){

    switch(currentState){
        case CONE_IS_LOCKED: return CONE_IS_LOCKED;

        case CONE_EXISTS://We're using a fallthrough here, since we have the same criteria for decision
        case CONE_IS_VALID:
            if( score >= MINIMAL_SCORE_FOR_CONE_IS_VALID ){
                return CONE_IS_VALID;

            } else {
                return CONE_EXISTS;
            }
            break;

        case IS_SET_INVALID_MANUALLY:
            return IS_SET_INVALID_MANUALLY;
            break;

        default:
            cout<<"You shouldn't see this, maybe you forgott to add the case here on line: "<<__LINE__<<" in file: "<<__FILE__<<endl;
    }

    //This never should be reached, but for sure:
    return CONE_EXISTS;



}

/**
 * @brief Cone::mergeWithExistingCone Merge a cone with an allery existing one. This means it takes its layer data, its center data, etc. and add it to its own data.
 * In this process we wighten the centers etc. by the amount of points of both clouds (the more points, the more the value is wighten)
 * You should set the cone given in "existingCone" to invalid after this operation. As soon as we have set a size or a color, the cone is market as Locked;
 * @param coneToMeltDown The cone we wanna merge with this one.
 * @return true if merging succesfull, false if not (one of the cones is allready locked)
 */
bool Cone::mergeWithExistingCone(Cone& coneToMeltDown){
    //Dont merge a locked cone
    if( (stateOfCone == CONE_IS_LOCKED) || (coneToMeltDown.getStateOfCone() == CONE_IS_LOCKED)){
        return false;
    } else{}

    uint64_t pointsOfOtherCone = coneToMeltDown.getPointerToCloud()->size();
    uint64_t pointsOfThisCloud = numberOfPoints;
    numberOfPoints = numberOfPoints+ pointsOfOtherCone;
    *cloudOfCone = *cloudOfCone + *coneToMeltDown.getPointerToCloud();

    //Lets modify the centers by the cones wight
    xCenterMostPrecise = 1.0*xCenterMostPrecise *pointsOfThisCloud  / (pointsOfThisCloud + pointsOfOtherCone) + 1.0*coneToMeltDown.getXCenterMostPrecise() *pointsOfOtherCone  / (pointsOfThisCloud + pointsOfOtherCone);
    yCenterMostPrecise = 1.0*yCenterMostPrecise *pointsOfThisCloud  / (pointsOfThisCloud + pointsOfOtherCone) + 1.0*coneToMeltDown.getYCenterMostPrecise() *pointsOfOtherCone  / (pointsOfThisCloud + pointsOfOtherCone);

    std::vector<std::vector<LayerOfCone>> layerConeToMelt;
    coneToMeltDown.getAllLayers(layerConeToMelt);

    //Now we will add all layers
    for(uint32_t outerCount = 0; outerCount < layerConeToMelt.size(); outerCount++){
        allLayers.push_back(layerConeToMelt[outerCount]);
    }

    coneToMeltDown.setInvalid();

    coneColor = coneToMeltDown.getColorOfCone();
    coneSize = coneToMeltDown.getSizeOfCone();

    scoreOfCone = getScoreOfCone(allLayers, numberOfPoints);
    stateOfCone = getStateOfParameters(stateOfCone, scoreOfCone, numberOfPoints);

    return true;
}

/**
 * @brief Cone::getAllLayers A simple function to copy all (parameteric) layers to a certain destianion
 * @param dest the destination for the layers
 */
void Cone::getAllLayers(std::vector<std::vector<LayerOfCone>> & dest){
    dest = allLayers;
}

/**
 * @brief Cone::addNewData If we allerdy have a cone on a certain position, we might wanna only add some data to it. If cone is locked we dont add anything to it.
 * @param cloudOfCone cloud to add to an existing cone
 * @param coneLayerParametric the layers of the cone in a paramteric form to add
 * @return the number of points the cloud of this cone now have
 */
uint64_t Cone::addNewData(pcl::PointCloud<pcl::PointXYZI>::Ptr cloudOfCone, const std::vector<Cone::LayerOfCone> coneLayerParametric){

    if(stateOfCone == CONE_IS_LOCKED){
        return numberOfPoints;
    } else {} //Do nothing cone is still in build step

    numberOfPoints += cloudOfCone->size();

    double estimatedCenterNewDataX = 0;
    double estimatedCenterNewDataY = 0;
    double estimatedErrorNewDataZ = 0;

    for(uint32_t count = 0; count < coneLayerParametric.size(); count++){
        estimatedCenterNewDataX += coneLayerParametric[count].xCenter;
        estimatedCenterNewDataY += coneLayerParametric[count].yCenter;
        double estimatedHeightThisSegment = getHeightOfSegmentDependingOnRadius(coneLayerParametric[count].radius);
        estimatedErrorNewDataZ += estimatedHeightThisSegment - coneLayerParametric[count].zCentroid;
    }

    estimatedCenterNewDataX /= coneLayerParametric.size();
    estimatedCenterNewDataY /= coneLayerParametric.size();
    estimatedErrorNewDataZ /= coneLayerParametric.size();

    uint64_t totalNumberOfLayers = coneLayerParametric.size();
    uint64_t numberOfExistingLayers = 0;


    for(uint32_t imageCount =0; imageCount < allLayers.size(); imageCount++){
        totalNumberOfLayers += allLayers[imageCount].size();
        numberOfExistingLayers += allLayers[imageCount].size();
    }

    double existingCenterX = xCenterMostPrecise;
    double existingCenterY = yCenterMostPrecise;

    xCenterMostPrecise = xCenterMostPrecise * numberOfExistingLayers / totalNumberOfLayers + estimatedCenterNewDataX * coneLayerParametric.size() / totalNumberOfLayers;
    yCenterMostPrecise = yCenterMostPrecise * numberOfExistingLayers / totalNumberOfLayers + estimatedCenterNewDataY * coneLayerParametric.size() / totalNumberOfLayers;
    distanceToOrigin = sqrt(xCenterMostPrecise - yCenterMostPrecise);

    double xTranslationNewCloud = xCenterMostPrecise - estimatedCenterNewDataX;
    double yTranslationNewCloud = yCenterMostPrecise - estimatedCenterNewDataY;

    double xTranslationExistingCloud = xCenterMostPrecise - existingCenterX;
    double yTranslationExistingCloud = yCenterMostPrecise - existingCenterY;

    double errorInZ = 0;
    for(uint32_t count = 0; count < coneLayerParametric.size(); count++){
        errorInZ = errorInZ + ( getHeightOfSegmentDependingOnRadius(coneLayerParametric[count].radius) - coneLayerParametric[count].zCentroid);
    }
    double zTranslation = errorInZ / coneLayerParametric.size();

    //First lets move the existing cloud into the new estimated center
    Eigen::Vector3f translationExistingCloud;
    translationExistingCloud(0) = xTranslationExistingCloud;
    translationExistingCloud(1) = yTranslationExistingCloud;
    translationExistingCloud(2) = zTranslation;
    transformPointCloud(*this->cloudOfCone, *this->cloudOfCone, translationExistingCloud, Eigen::Quaternionf::Identity());


    Eigen::Vector3f translationNewCloud;
    translationNewCloud(0) = xTranslationNewCloud;
    translationNewCloud(1) = yTranslationNewCloud;
    translationNewCloud(2) = estimatedErrorNewDataZ;

    transformPointCloud(*cloudOfCone, *cloudOfCone, translationNewCloud, Eigen::Quaternionf::Identity());
    *this->cloudOfCone = *this->cloudOfCone + *cloudOfCone;
    allLayers.push_back(coneLayerParametric);

    //Now we wanna update the state of this cone

    scoreOfCone = getScoreOfCone(this->allLayers, this->numberOfPoints);

    stateOfCone = getStateOfParameters(stateOfCone, scoreOfCone, numberOfPoints);

    return numberOfPoints;
}

/**
 * @brief Cone::getStateAsString Get a state of the cone as string
 * @param state state to parse into a string
 * @return string representing the enum-constant
 */
std::string Cone::getStateAsString(StateOfCone state){
    switch(state){
        case CONE_EXISTS: return "CONE_EXISTS";
        case CONE_IS_VALID:return "CONE_IS_VALID";
        case CONE_IS_LOCKED:return "CONE_IS_LOCKED";
        case IS_SET_INVALID_MANUALLY: return "IS_SET_INVALID_MANUALLY";
        default: return "Dont now this state, you should implement this, see line: "+to_string(__LINE__)+"  in file: "+string(__FILE__);
    }
}

/**
 * @brief Cone::countDummyLayers A Function to count how many dummy layers we have in all of our layers. A dummy layer is if we found a pointcloud but we'were not able to estimate the radius of the segments. Then we add a dummy layer, in the centroid of the cloud
 * @param allLayers vector containing all layers
 * @return number of layers marked as dummy layers
 */
uint32_t Cone::countDummyLayers(const std::vector<std::vector<LayerOfCone>> &allLayers) const {
    uint32_t dummyLayers = 0;
//    for(uint32_t outerCount = 0; outerCount < allLayers.size(); outerCount++){
//        for(uint32_t innerCount = 0; innerCount < allLayers[outerCount].size(); innerCount++){
//            if(allLayers[outerCount][innerCount].isADummyLayer) dummyLayers++;
//        }
//    }

    BOOST_FOREACH(const vector<LayerOfCone> & aSingleAddOperation, allLayers){
        BOOST_FOREACH(const LayerOfCone &aSingleLayer, aSingleAddOperation){
            if(aSingleLayer.isADummyLayer) dummyLayers++;
        }
    }
    return dummyLayers;
}

/**
 * @brief Cone::countCorrectLayers A Function to count how many correct layers we have in all of our layers. For a correct layer we were able to get an radius estimation of the point in our cloud, which seems to be possible
 * @param allLayers vector containing all layers
 * @return number of layers marked as dummy layers
 */
uint32_t Cone::countCorrectLayers(const std::vector<std::vector<LayerOfCone>> &allLayers) const {
    uint32_t correctLayers = 0;

//    uint32_t dummyLayers = 0;
//    for(uint32_t outerCount = 0; outerCount < allLayers.size(); outerCount++){
//        for(uint32_t innerCount = 0; innerCount < allLayers[outerCount].size(); innerCount++){
//            if( ! allLayers[outerCount][innerCount].isADummyLayer) correctLayers++;
//        }
//    }
    BOOST_FOREACH(const vector<LayerOfCone> & aSingleAddOperation, allLayers){
        BOOST_FOREACH(const LayerOfCone &aSingleLayer, aSingleAddOperation){
            if(!aSingleLayer.isADummyLayer) correctLayers++;
        }
    }
    return correctLayers;
}

/**
 * @brief Cone::setConeId Each cone should have a unique id. This ID helps to identify it on the racetrack. Since we might wanna modify the racetrack we should be able to change this id
 * @param id new id of cone.
 * @warning Caution: You're responsible for keeping the id correct. There is no change. In case the id will not match the cone, the drawn id on the image is wrong.
 */
void Cone::setConeId(uint64_t id){
    idOfCone = id;
}

/**
 * @brief Cone::estimateHightAboveGroundOfRing We have an estimated radius of a ring (captured by the Lidar) now we can estimate the height of this ring above the floor, depending on the cones parameters
 * @param coneLowerDiameter The lower diameter of the cone, right on the floor, given in [m]
 * @param coneUpperDiameter The upper diameter of the cone, on top of the cone, given in [m]
 * @param coneHeight The height of the cone, given in [m]
 * @param radiusOfRing From this ring we wanna know where it is locatetat (at which height), given in [m]
 * @return height above floor of this ring, given in [m]
 */
double Cone::estimateHightAboveGroundOfRing(double coneLowerDiameter, double coneUpperDiameter, double coneHeight, double radiusOfRing){
    //return min( coneHeight * (coneLowerDiameter/2 - radiusOfRing) / (coneLowerDiameter/2 - coneUpperDiameter/2) , 0.0);
    double lowerRadius = coneLowerDiameter / 2;
    double upperRadius = coneUpperDiameter / 2 ;



    /*
     * Imagin you have a laying cone. Now it's easy to estimate a radius depending on x, r(x) wherase x is the hight above ground. (Dont forget at the end there is no tip, the top of the cone is flat (so we have a smaller radius)
     * The smaller radius is on the upper side of the cone. No it is easy to calculate the function
     * r(x) = m*x + q
     * By inverting this function we got x, whats representing the hight above the ground
     *
     *         ^ r
     *         |
     *         |
     *         |
  *lowerRadius |...
     *         |   ''''....
  *upperRadius |           ''''|
     *         |----------------------------> x
     *         0 (floor)     height of cone
     * */

    double m = (upperRadius - lowerRadius ) /coneHeight;
    double q = lowerRadius;
    double x = (radiusOfRing - q) / m;
    return x;

}

