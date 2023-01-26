/*
 * Cone.h
 * Copyright (c) 2020, ZHAW
 * All rights reserved.
 *
 *  Created on: 03.07.2020
 *      Author: Jérome Perdrizat
 */

#ifndef CONE_H
#define CONE_H

#include <iostream>
#include <fstream>
#include <unistd.h>
#include <stdio.h>
#include <string.h>
#include <vector>
#include <sstream>

#include <pcl/pcl_base.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

//min cut
#include <pcl/filters/passthrough.h>
#include <pcl/segmentation/min_cut_segmentation.h>

//cropbox
#include <pcl/filters/crop_box.h>
#include <pcl/common/transforms.h>
#include "rclcpp/rclcpp.hpp"

//#include <velodyne_pointcloud/pointcloudXYZIRT.h>

#include "SystemConfiguration.h"
//#include "Histogram.h"


class Cone{

    public:
        /* Attributes a cone could have */
        enum Color{
            YELLOW,
            BLUE,
            ORANGE,
            COLOR_UNKNOWN
        };

        enum Size{
            SMALL,
            BIG,
            SIZE_UNKNOWN
        };

        enum StateOfCone{
            CONE_EXISTS,
            CONE_IS_VALID,
            CONE_IS_LOCKED,
            IS_SET_INVALID_MANUALLY
        };

        //A struct which represents a single ring on the lidar of a cone.
        struct LayerOfCone{
            double xCenter = 0;
            double yCenter = 0;
            double zCentroid = 0;
            double radius = 0;
            bool   isADummyLayer = false; //
        };

        /* All static functions */
        static int32_t fitCircleToRing(
                pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud,
                double xInitialValue,
                double yInitialValue,
                uint32_t maxIterations,
                double tolerance,
                double &xCenter,
                double &yCenter,
                double &radius);

        static void separateLayers(
                pcl::PointCloud<pcl::PointXYZI>::ConstPtr cloud,
                std::vector<pcl::PointCloud<pcl::PointXYZI>::Ptr> &ringsOfCone,
                std::vector<float> &lowerLimits,
                std::vector<float> &upperLimits);

        static std::string getTimeClassCompiled();

        /* Common constructiors and functions */
        Cone(
                pcl::PointCloud<pcl::PointXYZI>::Ptr cloudOfCone,
                std::vector<LayerOfCone> coneAsPointCloudLayers,
                uint64_t idOfCone);
        //Cone(double xCenter, double yCenter, uint64_t idOfCone, Color coneColor = COLOR_UNKNOWN, Size coneSize = SIZE_UNKNOWN);
        ~Cone();

        uint64_t addNewData(pcl::PointCloud<pcl::PointXYZI>::Ptr cloudOfCone, const std::vector<Cone::LayerOfCone> coneLayerParametric);
        pcl::PointCloud<pcl::PointXYZI>::Ptr getPointerToCloud();

        void            setConeId(uint64_t id);
        uint64_t        getIdOfCone();
        void            setIdOfCone(uint64_t newId);
        double          getXCenterOnInstantiation() const ;
        double          getYCenterOnInstantiation() const;
        double          getXCenterMostPrecise() const;
        double          getYCenterMostPrecise() const;
        double          getDistanceToOrigin() const;
        Cone::Color     getColorOfCone() const;
        Cone::Size      getSizeOfCone() const;
        std::string     getColorOfConeAsString() const;
        std::string     getSizeOfConeAsString() const;
        Cone::StateOfCone getStateOfCone() const;
        double          getScoreOfCone() const;
        double          getScoreByLayer() const;
        double          getScoreByPoints() const;

        bool            isReadyToGenerateHistogram();
        bool            isHistogramGenerated();
        void            clearHistogram();

        double          getDistanceToCenter(double xVal, double yVal) const;
        double          getDistanceOfCenters(const Cone &otherCone) const;

        bool            mergeWithExistingCone(Cone& coneToMeltDown);
        void            getAllLayers(std::vector<std::vector<LayerOfCone>> & dest);

        void            setColorOfCone(Cone::Color color);
        void            setSizeOfCone(Cone::Size size);


        bool            coneIsLocked();
        bool            isValid();
        void            lockCone();
        bool            isSetInvalidManually() const;
        void            forceState(Cone::StateOfCone targetState);

        void            setInvalid();

        uint64_t        numberOfPoints;

        double          tempScorePoints = 0;
        double          tempScoreByValidLayers = 0;
        double          tempScoreByDummyLayers = 0;
        bool            appearsTheFirstTimeOnTheTrack = true;

        static double   estimateHightAboveGroundOfRing(double coneLowerDiameter, double coneUpperDiameter, double coneHeight, double radiusOfRing);

    private:
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloudOfCone;

        //this vector represents all parametrical found layers. To be able tracking when we add a certain entry, it's realized as Matrix.
        //allLayers[i] representing the vector of layers we got from on cloud
        //allLayers[i][j] representing the layer j of the cloud we add as number i
        std::vector<std::vector<LayerOfCone>> allLayers;
        double          xCenterOnInstantiation;
        double          xCenterMostPrecise;
        double          yCenterOnInstantiation;
        double          yCenterMostPrecise;

        double          distanceToOrigin;
        double          scoreOfCone;

        Color           coneColor;
        Size            coneSize;


        uint64_t        idOfCone;
        StateOfCone     stateOfCone;

        bool            histogramGenerated;

        uint32_t        countDummyLayers(const std::vector<std::vector<LayerOfCone>> &allLayers) const;
        uint32_t        countCorrectLayers(const std::vector<std::vector<LayerOfCone>> &allLayers) const;
        double          getScoreOfCone(const std::vector<std::vector<LayerOfCone>> &allLayers, uint64_t numberOfPoints);
        StateOfCone     getStateOfParameters(StateOfCone currentState, double score, uint64_t numberOfPoints);
        std::string     getStateAsString(StateOfCone state);
        std::string     getColorAsString(Color color) const;
        std::string     getSizesAsString(Size size) const;
};



#endif /*CONE_H*/
