//Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef _HIERARCHICAL_CONSTRUCTING_HPP_
#define _HIERARCHICAL_CONSTRUCTING_HPP_

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>



#include <iostream>
#include <fstream>
#include <stdlib.h>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include <random>


#include <opencv2/opencv.hpp>
#include <opencv2/core/types.hpp>
#include <cv_bridge/cv_bridge.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Quaternion.h>
#include "rvMapStructure.h"


#include <hierarchical_msgs/msg/object_list.hpp>

#include "json.hpp"

#include "map_service_interface/srv/map_query_service.hpp"
#include "map_service_interface/srv/map_update_service.hpp"
#include "map_service_interface/msg/attribute_data.hpp"
#include "map_service_interface/msg/attributes.hpp"
#include "map_service_interface/msg/edges.hpp"
#include "map_service_interface/msg/nodes.hpp"


struct aisle
{
   std::unordered_set<size_t> shelfIds;
   uint64_t id;
   std::vector<cv::Point2f> points;
   float virtualId;
   std::vector<cv::Point2f> cpts;
};

struct shelf
{
    size_t currentId;
    std::vector<float> center;
    float length;
    float angle;
    float height;

    std::vector<float> disxyz;
    std::vector<cv::Point2f> pointsShelf;
};

class HierarchicalConstructingNode
{
public:
    HierarchicalConstructingNode(const std::shared_ptr<rclcpp::Node>& node);
    ~HierarchicalConstructingNode();
private:


    rclcpp::Subscription<hierarchical_msgs::msg::ObjectList>::SharedPtr object_list_sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    void objectListCallback(hierarchical_msgs::msg::ObjectList::SharedPtr object_list_msg);

    void extractShelf(rclcpp::Time);
    void extractItemArea();
    void extractAisle(size_t newestShelfId, const shelf & shelfAttri);
    std::vector<cv::Point2f> fitLineRansac(const std::vector<cv::Point2f>& points, cv::Vec4f& line, std::vector<uchar>& inliers,
    int iterations = 1000, double sigma = 1.0, float minPtInLine = 8);
    double computeRotatedRectArea(cv::RotatedRect rRect);
    double computeShelfPointsArea(std::unordered_set<uint64_t> pointIds);
    double computeShelfPointsArea(std::vector<cv::Point2f> pointsShelf);
    std::vector<cv::Point2f> computePoints(std::unordered_set<uint64_t> pointIds);
    std::vector<std::pair<uint64_t, std::pair<std::string, cv::Point2f>>>  computePointLabelPairs(std::unordered_set<uint64_t> pointIds);
    std::unordered_set<std::string> computeShelfLabels(std::unordered_set<uint64_t> pointIds);
    float computeDisofTwoPoints(cv::Point2f pt1, cv::Point2f pt2);
    float computeScaleofOneItemInShelf(std::string type, std::unordered_set<uint64_t> & shelfId);

    bool transforInt8toFloat(std::vector<int8_t> int8Data, std::vector<float> & floatData, uint16_t length);
    bool transforInt8toUint64(std::vector<int8_t> int8Data, std::vector<uint64_t> & uint64Data, uint16_t length);
    bool transforInt8toString(std::vector<int8_t> int8Data, std::vector<char> & stringData, uint16_t length);
    bool transforFloattoInt8(std::vector<float>  floatData, std::vector<int8_t> & int8Data, uint16_t length);
    bool transforUint64toInt8(std::vector<uint64_t>  uint64Data, std::vector<int8_t> & int8Data, uint16_t length);
    bool transforStringtoInt8(std::vector<char>  stringData, std::vector<int8_t> & int8Data, uint16_t length);

    void clearMap();
    bool readConfigFile(std::string configPath);
    void computeIntersecArea(std::unordered_set<uint64_t> shelfIds1, std::unordered_set<uint64_t> shelfIds2, double & intersecArea);
    void addShelfIntoMap(const shelf & shelfAttri);
    bool addAisleIntoMap(const std::vector<cv::Point2f> & pts, size_t newShelfId, float virtualId, std::vector<cv::Point2f> cpts);
    void addRelationEdgesIntoMap(uint64_t pStart, uint64_t pEnd);
    void computeShelfAttribute(const std::unordered_set<uint64_t>  & shelfId, shelf & shelfAttri);
    void findNewestShelfId(const std::vector<size_t> & newId, size_t & newestId);
    void computeNormalforShelf(const std::unordered_set<uint64_t>  & shelfId, const size_t & shelfIdIndex, const size_t & shelfNewId, const shelf & shelfAttri, const rclcpp::Time & time);
    cv::Point2f computeNormalforSingleShelf(const std::unordered_set<uint64_t>  & shelfId, const shelf & shelfAttri);
    void trackShelf(const std::vector<std::unordered_set<uint64_t>> & shelfId, std::vector<size_t> & newId);
    void mergeShelf(std::vector<std::unordered_set<uint64_t>> & shelfId, std::vector<size_t> & newId);
    void refineShelf(std::vector<cv::Point2f> points, std::vector<uchar> & inliers, std::vector<uint64_t> ids_);
    void refineShelfSecondly(std::unordered_map<uint64_t, size_t> idPairs, std::unordered_set<size_t> & outlierId);
    bool refineShelftoRemoveLargeInterval(std::vector<std::pair<size_t, cv::Point2f>> inlierPointsPairs, std::vector<uchar> & inliers, bool isX);
    void intersecShelfProcessing(std::vector<std::unordered_set<uint64_t>> & shelfId, const std::vector<size_t> & newId);
    void processPreCheckedIntersec(std::vector<std::unordered_set<uint64_t>> & shelfId, const std::vector<size_t> & newId);
    bool calculateControlPts(size_t aisleNum, std::vector<cv::Point2f> pts, std::vector<cv::Point2f> & controlPts);
    bool changeControlPt(uint64_t aisleId, std::vector<cv::Point2f> pts);

    void visualizeAisle(const std::vector<cv::Point2f> &  pts, const std::vector<cv::Point2f> & cpts);
    void visualizeShelf(size_t newestShelfId, const shelf & shelfAttri);

    bool saveMap(std::string path);
    std::string saveJson();
    rv_ms::MapSceneGraph semanticMap;
    std::unordered_map<std::string, std::vector<std::vector<float>>> itemArea;
    std::unordered_set<std::string> objectTypeList;
    uint64_t maxId;
    float thresZ, disThresh, scoreThresh, scoreThreshB, fitLineSigmaOrdinay, fitLineSigmaAccuracy, intersecThreshforMergeLine, intersecThreshforTrackLine;
    float oriShelfDisMin, oriShelfDisMax, additionLengthforXyz, refineShelfDisInterval,
    refindItemAreaDisInterval, aisleMergeThresh, disofIntersecShelfPointsThresh, controlPtDisToAisle, objectDisforMergeShelf, cosValueforMergeShelf;
    int fitLineIterationNum, intersecShelfCheckNumber, intersecShelfItemNumforAdd;
    std::shared_ptr<rclcpp::Node> node_;
    std::vector<std::unordered_set<uint64_t>> preFrameShelfId;
    std::unordered_map<size_t, std::unordered_set<uint64_t>> shelfIdandPoints;
    std::unordered_map<uint64_t, aisle> aisles;
    tf2_ros::Buffer tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::unordered_map<size_t, cv::Point2f> normalofShelf;
    std::unordered_map<size_t, std::pair<size_t, size_t>> normalofShelfVotes;
    std::unordered_map<size_t, uint64_t> currentIdandUId;
    float halfChannelWidth, cosValueforAisle;
    rclcpp::Client<map_service_interface::srv::MapUpdateService>::SharedPtr client;
    std::string config_path;
    std::string map_save_path;
    std::string world_frame_, camera_frame_, base_link_frame_;
    size_t id_arrowShelf, id_arrowChannel, discardObjectNumInArea;
    bool showAisle, showShelf, isYaxis;
    visualization_msgs::msg::MarkerArray marker_array;
    std::unordered_map<std::string, std::vector<float>> shelfColor;
    std::unordered_map<size_t, std::unordered_map<size_t, std::unordered_map<uint64_t, size_t>>> directedGiveId;
};


#endif