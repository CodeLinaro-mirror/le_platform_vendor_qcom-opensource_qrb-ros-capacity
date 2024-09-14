//Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear
#include "hierarchical_constructing/hierarchical_constructing.hpp"


using nlohmann::json;
using namespace rv_ms;


HierarchicalConstructingNode::HierarchicalConstructingNode(const std::shared_ptr<rclcpp::Node>& node): node_(node), tf_buffer_(node_->get_clock())
{
    marker_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("/line_line", 10);
    object_list_sub_ = node_->create_subscription<hierarchical_msgs::msg::ObjectList>("/object_list", 10,
        std::bind(&HierarchicalConstructingNode::objectListCallback, this, std::placeholders::_1));
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);
    client = node_->create_client<map_service_interface::srv::MapUpdateService>("/semantic_map_service/map_update_service");
    config_path = node_->declare_parameter<std::string>("config_path", "");
    readConfigFile(config_path);
    maxId = 0;
    id_arrowShelf = 10000;
    id_arrowChannel = 0;
}


HierarchicalConstructingNode::~HierarchicalConstructingNode()
{
    saveMap(map_save_path);
}


bool HierarchicalConstructingNode::readConfigFile(std::string configPath)
{
    cv::FileStorage fSettings(configPath, cv::FileStorage::READ);
    if(!fSettings.isOpened())
    {
      RCLCPP_INFO(node_->get_logger(), "Failed to open the config file!");
      return false;
    }
    map_save_path = (std::string)fSettings["save_map_path"];
    thresZ = static_cast<float>(fSettings["thresZ"]);
    scoreThresh = static_cast<float>(fSettings["scoreThresh"]);
    scoreThreshB = static_cast<float>(fSettings["scoreThreshB"]);
    halfChannelWidth = static_cast<float>(fSettings["halfChannelWidth"]);
    fitLineSigmaOrdinay = static_cast<float>(fSettings["fitLineSigmaOrdinay"]);
    fitLineSigmaAccuracy = static_cast<float>(fSettings["fitLineSigmaAccuracy"]);
    float iterationNum = static_cast<float>(fSettings["fitLineIterationNum"]);
    fitLineIterationNum = iterationNum;
    intersecThreshforMergeLine = static_cast<float>(fSettings["intersecThreshforMergeLine"]);
    intersecThreshforTrackLine = static_cast<float>(fSettings["intersecThreshforTrackLine"]);
    oriShelfDisMin = static_cast<float>(fSettings["oriShelfDisMin"]);
    oriShelfDisMax = static_cast<float>(fSettings["oriShelfDisMax"]);
    world_frame_  = static_cast<std::string>(fSettings["world_frame"]);
    camera_frame_ = static_cast<std::string>(fSettings["camera_frame"]);
    base_link_frame_  = static_cast<std::string>(fSettings["base_link_frame"]);
    float show_aisle = static_cast<float>(fSettings["showAisle"]);
    showAisle = static_cast<bool>(show_aisle);
    float show_shelf = static_cast<float>(fSettings["showShelf"]);
    showShelf = static_cast<bool>(show_shelf);
    float is_yaxis = static_cast<float>(fSettings["isYaxis"]);
    isYaxis = static_cast<bool>(is_yaxis);
    additionLengthforXyz = static_cast<float>(fSettings["additionLengthforXyz"]);
    refineShelfDisInterval = static_cast<float>(fSettings["refineShelfDisInterval"]);
    refindItemAreaDisInterval = static_cast<float>(fSettings["refindItemAreaDisInterval"]);
    aisleMergeThresh = static_cast<float>(fSettings["aisleMergeThresh"]);
    disofIntersecShelfPointsThresh = static_cast<float>(fSettings["disofIntersecShelfPointsThresh"]);
    intersecShelfCheckNumber = static_cast<float>(fSettings["intersecShelfCheckNumber"]);
    float intersecShelfItemNumforAdd_ = static_cast<float>(fSettings["intersecShelfItemNumforAdd"]);
    intersecShelfItemNumforAdd = intersecShelfItemNumforAdd_;
    float discardObjectNumInArea_ = static_cast<float>(fSettings["discardObjectNumInArea"]);
    discardObjectNumInArea = discardObjectNumInArea_;
    cosValueforAisle = static_cast<float>(fSettings["cosValueforAisle"]);
    controlPtDisToAisle = static_cast<float>(fSettings["controlPtDisToAisle"]);
    objectDisforMergeShelf = static_cast<float>(fSettings["objectDisforMergeShelf"]);
    cosValueforMergeShelf = static_cast<float>(fSettings["cosValueforMergeShelf"]);
    cv::FileNode colorRoot = fSettings["color"];
    for(cv::FileNodeIterator it = colorRoot.begin(); it != colorRoot.end(); ++it)
    {
        std::string key = (*it).name();
        std::vector<float> rgba;
        float r = static_cast<float>(fSettings["color"][key]["r"]);
        float g = static_cast<float>(fSettings["color"][key]["g"]);
        float b = static_cast<float>(fSettings["color"][key]["b"]);
        float a = static_cast<float>(fSettings["color"][key]["a"]);
        rgba.push_back(r);
        rgba.push_back(g);
        rgba.push_back(b);
        rgba.push_back(a);
        shelfColor.insert(std::make_pair(key, rgba));
    }

    return true;
}


bool HierarchicalConstructingNode::saveMap(std::string path)
{
    std::ofstream outfile(path.c_str());
    if(!outfile.is_open())
    {
        return false;
    }
    outfile << saveJson();

    outfile.close();
    return true;
}


std::string HierarchicalConstructingNode::saveJson()
{
    json record;

    record["directed"] = false;
    record["type"] = "semantic map";
    for(std::unordered_map<NodeId, Node>::iterator  iter = semanticMap.nodes.begin(); iter != semanticMap.nodes.end(); ++iter)
    {
        json recordObj;
        recordObj["id"] = iter->first;
        recordObj["layer"] = iter->second.layer;
        recordObj["label"] = iter->second.label;
        for(std::list<Attribute>::iterator iter1 = iter->second.attributes.begin(); iter1 != iter->second.attributes.end(); ++iter1)
        {
            json recordObj1;
            recordObj1["description"] = iter1->description;
            recordObj1["type"] = iter1->type;
            recordObj1["length"] = iter1->length;
            if(iter1->type == "float")
            {
                std::vector<float> data;
                transforInt8toFloat(iter1->data, data, iter1->length);
                for(size_t i = 0; i< iter1->length; ++i)
                {
                    recordObj1["data"].push_back(data[i]);
                }
            }
            else if(iter1->type == "uint64_t")
            {
                std::vector<uint64_t> data;
                transforInt8toUint64(iter1->data, data, iter1->length);
                for(size_t i = 0; i< iter1->length; ++i)
                {
                    recordObj1["data"].push_back(data[i]);
                }
            }
            else if(iter1->type == "char")
            {
                std::vector<char> data;
                transforInt8toString(iter1->data, data, iter1->length);
                for(size_t i = 0; i< iter1->length; ++i)
                {
                    recordObj1["data"].push_back(data[i]);
                }
            }
            recordObj["attributes"].push_back(recordObj1);
        }

        record["nodes"].push_back(recordObj);
    }

    for(std::unordered_map<NodeId, std::unordered_map<NodeId, Edge>>::iterator  iter = semanticMap.edges.begin(); iter != semanticMap.edges.end(); ++iter)
    {
        for(std::unordered_map<NodeId, Edge>::iterator iter1 = iter->second.begin(); iter1 != iter->second.end(); ++ iter1)
        {
            json recordObj;
            recordObj["start"] = iter->first;
            recordObj["end"] = iter1->first;
            for(std::list<Attribute>::iterator iter2 = iter1->second.attributes.begin(); iter2 != iter1->second.attributes.end(); ++iter2)
            {
                json recordObj1;
                recordObj1["description"] = iter2->description;
                recordObj1["type"] = iter2->type;
                recordObj1["length"] = iter2->length;
                if(iter2->type == "float")
                {
                    std::vector<float> data;
                    transforInt8toFloat(iter2->data, data, iter2->length);
                    for(size_t i = 0; i< iter2->length; ++i)
                    {
                        recordObj1["data"].push_back(data[i]);
                    }
                }
                else if(iter2->type == "uint64_t")
                {
                    std::vector<uint64_t> data;
                    transforInt8toUint64(iter2->data, data, iter2->length);
                    for(size_t i = 0; i< iter2->length; ++i)
                    {
                        recordObj1["data"].push_back(data[i]);
                    }
                }
                else if(iter2->type == "char")
                {
                    std::vector<char> data;
                    transforInt8toString(iter2->data, data, iter2->length);
                    for(size_t i = 0; i< iter2->length; ++i)
                    {
                        recordObj1["data"].push_back(data[i]);
                    }
                }
                recordObj["attributes"].push_back(recordObj1);
            }
            record["edges"].push_back(recordObj);
        }
    }
    return record.dump();
}



bool HierarchicalConstructingNode::transforInt8toFloat(std::vector<int8_t> int8Data, std::vector<float> & floatData, uint16_t length)
{
    if(floatData.size() != 0)
        floatData.clear();
    if(int8Data.size() == 0 || (int8Data.size() % sizeof(float) != 0))
        return false;
    floatData.resize(int8Data.size() / sizeof(float));
    memcpy(floatData.data(), int8Data.data(), int8Data.size());
    return true;
}


bool HierarchicalConstructingNode::transforInt8toUint64(std::vector<int8_t> int8Data, std::vector<uint64_t> & uint64Data, uint16_t length)
{
    if(uint64Data.size() != 0)
        uint64Data.clear();
    if(int8Data.size() == 0 || (int8Data.size() % sizeof(uint64_t) != 0))
        return false;
    uint64Data.resize(int8Data.size() / sizeof(uint64_t));
    memcpy(uint64Data.data(), int8Data.data(), int8Data.size());
    return true;
}


bool HierarchicalConstructingNode::transforInt8toString(std::vector<int8_t> int8Data, std::vector<char> & stringData, uint16_t length)
{
    if(stringData.size() != 0)
        stringData.clear();
    if(int8Data.size() == 0 || (int8Data.size() % sizeof(char) != 0))
        return false;
    stringData.resize(int8Data.size() / sizeof(char));
    memcpy(stringData.data(), int8Data.data(), int8Data.size());
    return true;
}


bool HierarchicalConstructingNode::transforFloattoInt8(std::vector<float>  floatData, std::vector<int8_t> & int8Data, uint16_t length)
{
    if(int8Data.size() != 0)
        int8Data.clear();
    if(floatData.size() == 0)
        return false;
    int8Data.resize(floatData.size() * sizeof(float));
    memcpy(int8Data.data(), floatData.data(), floatData.size() * sizeof(float));
    return true;
}


bool HierarchicalConstructingNode::transforUint64toInt8(std::vector<uint64_t>  uint64Data, std::vector<int8_t> & int8Data, uint16_t length)
{
    if(int8Data.size() != 0)
        int8Data.clear();
    if(uint64Data.size() == 0)
        return false;
    int8Data.resize(uint64Data.size() * sizeof(uint64_t));
    memcpy(int8Data.data(), uint64Data.data(), uint64Data.size() * sizeof(uint64_t));
    return true;
}


bool HierarchicalConstructingNode::transforStringtoInt8(std::vector<char>  stringData, std::vector<int8_t> & int8Data, uint16_t length)
{
    if(int8Data.size() != 0)
        int8Data.clear();
    if(stringData.size() == 0)
        return false;
    int8Data.resize(stringData.size() * sizeof(char));
    memcpy(int8Data.data(), stringData.data(), stringData.size() * sizeof(char));
    return true;
}


std::vector<cv::Point2f> HierarchicalConstructingNode::fitLineRansac(const std::vector<cv::Point2f>& points, cv::Vec4f& line, std::vector<uchar>& inliers,
    int iterations, double sigma, float minPtInLine)
{
    unsigned int n = points.size();
    std::vector<cv::Point2f> start_end_point;
    inliers = std::vector<uchar>(n);
    std::vector<uchar> inliers_;

    if (n < 2)
    {
        return start_end_point;
    }

    cv::RNG rng;
    double bestScore = -1.0;
    int besti1 = 0, besti2 = 0;
    for (int k = 0; k < iterations; k++)
    {
        inliers_.clear();
        int i1 = 0, i2 = 0;
        while (i1 == i2)
        {
            i1 = rng(n);
            i2 = rng(n);
        }
        const cv::Point2f& p1 = points[i1];
        const cv::Point2f& p2 = points[i2];

        cv::Point2f dp = p2 - p1;
        dp *= 1. / norm(dp);
        double score = 0;


        for (int i = 0; i < n; i++)
        {
            cv::Point2f v = points[i] - p1;
            double d = v.y * dp.x - v.x * dp.y;
            if (fabs(d) < sigma)
            {
                score += 1;
                inliers_.push_back(true);
            }
            else
                inliers_.push_back(false);
        }

        if ( (score > bestScore) && (score > minPtInLine))
        {
            line = cv::Vec4f(dp.x, dp.y, p1.x, p1.y);
            bestScore = score;
            inliers = inliers_;
            besti1= i1;
            besti2 = i2;
        }
    }
    if((besti1 != 0) || (besti2 != 0))
    {
        cv::Point2f startPoint = points[besti1];
        cv::Point2f endPoint = points[besti2];
        start_end_point.push_back(startPoint);
        start_end_point.push_back(endPoint);
    }

    return start_end_point;
}


bool comparePointsX(const cv::Point2f& lhs, const cv::Point2f & rhs)
{
    return lhs.x < rhs.x;
}


bool comparePointsY(const cv::Point2f& lhs, const cv::Point2f & rhs)
{
    return lhs.y < rhs.y;
}


bool comparePointsPairsX(const std::pair<size_t, cv::Point2f>& lhs, const std::pair<size_t, cv::Point2f> & rhs)
{
    return lhs.second.x < rhs.second.x;
}


bool comparePointsIdPairsY(const std::pair<uint64_t, std::pair<std::string, cv::Point2f>>& lhs, const std::pair<uint64_t, std::pair<std::string, cv::Point2f>> & rhs)
{
    return lhs.second.second.y < rhs.second.second.y;
}


bool comparePointsIdPairsY_(const std::pair<uint64_t, std::pair<std::string, cv::Point2f>>& lhs, const std::pair<uint64_t, std::pair<std::string, cv::Point2f>> & rhs)
{
    return lhs.second.second.y > rhs.second.second.y;
}


bool comparePointsPairsY(const std::pair<size_t, cv::Point2f>& lhs, const std::pair<size_t, cv::Point2f> & rhs)
{
    return lhs.second.y < rhs.second.y;
}


bool compareVectorX(const std::vector<float>& lhs, const std::vector<float> & rhs)
{
    return lhs[0] < rhs[0];
}


bool compareVectorY(const std::vector<float>& lhs, const std::vector<float> & rhs)
{
    return lhs[1] < rhs[1];
}


double HierarchicalConstructingNode::computeRotatedRectArea(cv::RotatedRect rRect)
{
    cv::Point2f vertices[4];
    rRect.points(vertices);
    double area = 0;
    for (int i = 0; i < 4; ++i) {
        int j = (i + 1) % 4;
        area += (vertices[i].x * vertices[j].y - vertices[j].x * vertices[i].y) / 2.0;
    }
    if (area < 0)
        area = -area;
    return area;
}


double HierarchicalConstructingNode::computeShelfPointsArea(std::unordered_set<uint64_t> pointIds)
{
    std::vector<cv::Point2f> pointsShelf1;
    pointsShelf1 = computePoints(pointIds);
    cv::RotatedRect rRect1 = cv::minAreaRect(pointsShelf1);
    cv::Point2f vertices[4];
    rRect1.points(vertices);
    double area = 0;
    for (int i = 0; i < 4; ++i) {
        int j = (i + 1) % 4;
        area += (vertices[i].x * vertices[j].y - vertices[j].x * vertices[i].y) / 2.0;
    }
    if (area < 0)
        area = -area;
    return area;
}


double HierarchicalConstructingNode::computeShelfPointsArea(std::vector<cv::Point2f> pointsShelf)
{
    cv::RotatedRect rRect1 = cv::minAreaRect(pointsShelf);
    cv::Point2f vertices[4];
    rRect1.points(vertices);
    double area = 0;
    for (int i = 0; i < 4; ++i) {
        int j = (i + 1) % 4;
        area += (vertices[i].x * vertices[j].y - vertices[j].x * vertices[i].y) / 2.0;
    }
    if (area < 0)
        area = -area;
    return area;
}


std::vector<cv::Point2f> HierarchicalConstructingNode::computePoints(std::unordered_set<uint64_t> pointIds)
{
    std::vector<cv::Point2f> pointsShelf;
    for(auto nodeIt = semanticMap.nodes.begin(); nodeIt != semanticMap.nodes.end(); ++nodeIt)
    {
        if(!pointIds.count(nodeIt->first))
            continue;
        for(auto atrIt = nodeIt->second.attributes.begin(); atrIt != nodeIt->second.attributes.end(); ++ atrIt)
        {
            if(atrIt->description != "translation")
                continue;
            cv::Point2f point2d;
            std::vector<float> pointPre;
            transforInt8toFloat(atrIt->data, pointPre, atrIt->length);
            point2d.x = pointPre[0];
            point2d.y = pointPre[1];
            pointsShelf.push_back(point2d);
        }
    }
    return pointsShelf;
}


std::vector<std::pair<uint64_t, std::pair<std::string, cv::Point2f>>> HierarchicalConstructingNode::computePointLabelPairs(std::unordered_set<uint64_t> pointIds)
{
    std::vector<std::pair<uint64_t, std::pair<std::string, cv::Point2f>>> points;
    for(auto nodeIt = semanticMap.nodes.begin(); nodeIt != semanticMap.nodes.end(); ++nodeIt)
    {
        if(!pointIds.count(nodeIt->first))
            continue;
        std::pair<uint64_t, std::pair<std::string, cv::Point2f>> pointAndId;
        std::pair<std::string, cv::Point2f> point;
        point.first = nodeIt->second.label;
        for(auto atrIt = nodeIt->second.attributes.begin(); atrIt != nodeIt->second.attributes.end(); ++ atrIt)
        {
            if(atrIt->description != "translation")
                continue;
            cv::Point2f point2d;
            std::vector<float> pointPre;
            transforInt8toFloat(atrIt->data, pointPre, atrIt->length);
            point2d.x = pointPre[0];
            point2d.y = pointPre[1];
            point.second = point2d;
        }
        pointAndId.first = nodeIt->first;
        pointAndId.second = point;
        points.push_back(pointAndId);
    }
    return points;
}


std::unordered_set<std::string> HierarchicalConstructingNode::computeShelfLabels(std::unordered_set<uint64_t> pointIds)
{
    std::unordered_set<std::string> labels;
    for(auto it = pointIds.begin(); it != pointIds.end(); ++ it)
    {
        labels.insert(semanticMap.nodes[*it].label);
    }
    return labels;
}


void HierarchicalConstructingNode::extractItemArea()
{
    for(auto shelfIt = shelfIdandPoints.begin(); shelfIt != shelfIdandPoints.end(); ++shelfIt)
    {
        std::unordered_set<std::string> labels = computeShelfLabels(shelfIt->second);
        for(auto obTypeIt = labels.begin(); obTypeIt != labels.end(); ++ obTypeIt)
        {
            std::list<Attribute> attributes;
            std::vector<std::vector<float>> translations;
            for(auto iter = shelfIt->second.begin(); iter != shelfIt->second.end(); iter++)
            {
                if(semanticMap.nodes[*iter].label == *obTypeIt)
                {
                    for(std::list<Attribute>::iterator iter1 = semanticMap.nodes[*iter].attributes.begin(); iter1 != semanticMap.nodes[*iter].attributes.end(); ++ iter1)
                    {
                        if(iter1->description == "translation")
                        {
                            std::vector<float> data;
                            transforInt8toFloat(iter1->data, data, iter1->length);
                            translations.push_back(data);
                        }
                    }
                }
            }

            std::vector<float> zs;
            std::vector<std::vector<std::vector<float>>> translationsSeg;
            for(size_t i = 0; i< translations.size(); i++)
            {
                float z = translations[i][2];
                bool isFound = false;
                for(size_t j = 0;j < zs.size(); ++j)
                {
                    if(fabs(z - zs[j]) < thresZ)
                    {
                        isFound = true;
                        translationsSeg[j].push_back(translations[i]);
                        break;
                    }
                }
                if(!isFound)
                {
                    zs.push_back(z);
                    std::vector<std::vector<float>> t1;
                    t1.push_back(translations[i]);
                    translationsSeg.push_back(t1);
                }
            }
            for(size_t j = 0; j< translationsSeg.size(); ++j)
            {
                float maxX = -std::numeric_limits<float>::max(), maxY = -std::numeric_limits<float>::max(),
                minX = std::numeric_limits<float>::max(), minY = std::numeric_limits<float>::max();
                size_t maxXId, maxYId, minXId, minYId;
                for(size_t i = 0; i< translationsSeg[j].size(); i++)
                {
                    std::vector<float> trans = translationsSeg[j][i];
                    if(trans[0] > maxX)
                    {
                        maxX = trans[0];
                        maxXId = i;
                    }

                    if(trans[0] < minX)
                    {
                        minX = trans[0];
                        minXId = i;
                    }

                    if(trans[1] > maxY)
                    {
                        maxY = trans[1];
                        maxYId = i;
                    }

                    if(trans[1] < minY)
                    {
                        minY = trans[1];
                        minYId = i;
                    }
                }
               
                if(fabs(maxX - minX) > fabs(maxY - minY))
                {
                    std::sort(translationsSeg[j].begin(), translationsSeg[j].end(), compareVectorX);
                }
                else
                {
                    std::sort(translationsSeg[j].begin(), translationsSeg[j].end(), compareVectorY);
                }

                std::vector<std::vector<float>> ps;
                std::vector<std::vector<std::vector<float>>> pointsSeg;
                for(size_t itemId = 0; itemId < translationsSeg[j].size(); ++itemId)
                {
                    cv::Point2f pt;
                    pt.x = translationsSeg[j][itemId][0];
                    pt.y = translationsSeg[j][itemId][1];
                    if(ps.size() == 0)
                    {
                        ps.push_back(translationsSeg[j][itemId]);
                    }
                    else
                    {
                        cv::Point2f pt_;
                        pt_.x = ps.back()[0];
                        pt_.y = ps.back()[1];
                        float dis;
                        dis = std::sqrt((pt.x - pt_.x) * (pt.x - pt_.x) + (pt.y - pt_.y) * (pt.y - pt_.y));
                        if(dis > refindItemAreaDisInterval)
                        {
                            pointsSeg.push_back(ps);
                            ps.clear();
                            ps.push_back(translationsSeg[j][itemId]);
                        }
                        else
                        {
                            ps.push_back(translationsSeg[j][itemId]);
                        }
                    }
                }

                if(ps.size() != 0)
                   pointsSeg.push_back(ps);

                for(size_t itemAreaId = 0; itemAreaId < pointsSeg.size(); ++itemAreaId)
                {
                    if(pointsSeg[itemAreaId].size() <= discardObjectNumInArea)
                       continue;
                    std::vector<float> scope;
                    scope.push_back(pointsSeg[itemAreaId].front()[0]);
                    scope.push_back(pointsSeg[itemAreaId].front()[1]);
                    scope.push_back(pointsSeg[itemAreaId].front()[2]);
                    scope.push_back(pointsSeg[itemAreaId].back()[0]);
                    scope.push_back(pointsSeg[itemAreaId].back()[1]);
                    scope.push_back(pointsSeg[itemAreaId].back()[2]);

                    std::string itemArea_ = *obTypeIt + "_area";
                    if(itemArea.count(itemArea_))
                    {
                        itemArea[itemArea_].push_back(scope);
                    }
                    else
                    {
                        std::vector<std::vector<float>> scopes;
                        scopes.push_back(scope);
                        itemArea.insert(std::make_pair(itemArea_, scopes));
                    }
                    rv_ms::Node nodeIns;
                    nodeIns.layer = 3;
                    nodeIns.label = *obTypeIt + "_area";
                    rv_ms::Attribute attri;
                    attri.description = "node_scope";
                    attri.length = 6;
                    attri.type = "float";
                    transforFloattoInt8(scope, attri.data, attri.length);
                    std::list<rv_ms::Attribute> attributes;
                    attributes.push_back(attri);
                    nodeIns.attributes = attributes;

                    ++maxId;
                    semanticMap.nodes.insert(std::make_pair(maxId, nodeIns));
                    //Insert edges between item area and shelf
                    rv_ms::Edge edgeIns;
                    rv_ms::Attribute attriEdge;
                    std::list<rv_ms::Attribute> attributesEdge;
                    attriEdge.description = "relation";
                    attriEdge.length = 1;
                    attriEdge.type = "char";
                    std::vector<char> dataPre;
                    dataPre.push_back('p');
                    transforStringtoInt8(dataPre, attriEdge.data, attriEdge.length);
                    attributesEdge.push_back(attriEdge);
                    edgeIns.attributes = attributesEdge;
                    semanticMap.edges[currentIdandUId[shelfIt->first]].insert(std::make_pair(maxId, edgeIns));

                    dataPre.clear();
                    dataPre.push_back('c');
                    transforStringtoInt8(dataPre, attriEdge.data, attriEdge.length);
                    attributesEdge.clear();
                    attributesEdge.push_back(attriEdge);
                    edgeIns.attributes = attributesEdge;
                    semanticMap.edges[maxId].insert(std::make_pair(currentIdandUId[shelfIt->first], edgeIns));

                    for(auto it = semanticMap.edges[currentIdandUId[shelfIt->first]].begin();
                    it != semanticMap.edges[currentIdandUId[shelfIt->first]].end(); ++it)
                    {
                        for(auto attriIt = it->second.attributes.begin(); attriIt != it->second.attributes.end(); ++ attriIt)
                        {
                            if(attriIt->description != "relation")
                                continue;
                            std::vector<char> dataPre1;
                            transforInt8toString(attriIt->data, dataPre1, attriIt->length);
                            if(dataPre1[0] != 'c')
                                continue;
                            dataPre1.clear();
                            dataPre1.push_back('p');
                            transforStringtoInt8(dataPre1, attriEdge.data, attriEdge.length);
                            attributesEdge.clear();
                            attributesEdge.push_back(attriEdge);
                            edgeIns.attributes = attributesEdge;
                            semanticMap.edges[it->first].insert(std::make_pair(maxId, edgeIns));

                            dataPre1.clear();
                            dataPre1.push_back('c');
                            transforStringtoInt8(dataPre1, attriEdge.data, attriEdge.length);
                            attributesEdge.clear();
                            attributesEdge.push_back(attriEdge);
                            edgeIns.attributes = attributesEdge;
                            semanticMap.edges[maxId].insert(std::make_pair(it->first, edgeIns));
                            break;
                        }
                    }
                }
            }
        }
    }
}

void HierarchicalConstructingNode::computeIntersecArea(std::unordered_set<uint64_t> shelfIds1, std::unordered_set<uint64_t> shelfIds2, double & intersecArea)
{
    std::vector<cv::Point2f> pointsShelf;
    pointsShelf = computePoints(shelfIds1);
    cv::RotatedRect rRect1 = cv::minAreaRect(pointsShelf);

    std::vector<cv::Point2f> pointsShelf1;
    pointsShelf1 = computePoints(shelfIds2);
    cv::RotatedRect rRect2 = cv::minAreaRect(pointsShelf1);
    std::vector<cv::Point2f> intersecRegion;
    cv::rotatedRectangleIntersection(rRect1, rRect2, intersecRegion);

    if(intersecRegion.size() == 0)
        intersecArea = 0;
    else
        intersecArea = cv::contourArea(intersecRegion);
}


void HierarchicalConstructingNode::computeNormalforShelf(const std::unordered_set<uint64_t>  & shelfId, const size_t & shelfIdIndex, const size_t & shelfNewId, const shelf & shelfAttri, const rclcpp::Time & time)
{
    size_t shelfPointsSize = shelfAttri.pointsShelf.size();
    //RCLCPP_INFO(node_->get_logger(), "shelf points number is %d", shelfPointsSize);
    if(shelfPointsSize >= oriShelfDisMin)
    {
        rclcpp::Time time_to_lookup = time;

        cv::Point2f vector1, vector2;
        vector1.x = -(shelfAttri.pointsShelf.back().y - shelfAttri.pointsShelf.front().y);
        vector1.y = (shelfAttri.pointsShelf.back().x - shelfAttri.pointsShelf.front().x);
        vector2.x = (shelfAttri.pointsShelf.back().y - shelfAttri.pointsShelf.front().y);
        vector2.y = -(shelfAttri.pointsShelf.back().x - shelfAttri.pointsShelf.front().x);

        for(auto nodeIt = semanticMap.nodes.begin(); nodeIt != semanticMap.nodes.end(); ++nodeIt)
        {
            if(!shelfId.count(nodeIt->first))
                continue;
            for(auto atrIt = nodeIt->second.attributes.begin(); atrIt != nodeIt->second.attributes.end(); ++ atrIt)
            {
                if(atrIt->description != "normal")
                    continue;

                cv::Point2f point;
                std::vector<float> dataPre;
                transforInt8toFloat(atrIt->data, dataPre, atrIt->length);
                point.x = dataPre[0];
                point.y = dataPre[1];

                cv::Point2f robotPose, normal;
                normal.x = point.x;
                normal.y = point.y;

                float cosAngle1 = (vector1.x * normal.x + vector1.y *  normal.y)
                                    /(std::sqrt(vector1.x*vector1.x+vector1.y*vector1.y)
                                    *std::sqrt(normal.x * normal.x + normal.y * normal.y));

                float cosAngle2 = (vector2.x * normal.x + vector2.y *  normal.y)
                                    /(std::sqrt(vector2.x*vector2.x+vector2.y*vector2.y)
                                    *std::sqrt(normal.x * normal.x + normal.y * normal.y));

                if(cosAngle1 > cosAngle2)
                {
                    if(normalofShelfVotes.count(shelfNewId))
                        normalofShelfVotes[shelfNewId].first++;
                    else
                        normalofShelfVotes.insert(std::make_pair(shelfNewId, std::make_pair(1, 0)));
                }
                else
                {
                    if(normalofShelfVotes.count(shelfNewId))
                        normalofShelfVotes[shelfNewId].second++;
                    else
                        normalofShelfVotes.insert(std::make_pair(shelfNewId, std::make_pair(0, 1)));
                }

            }
        }

        if(normalofShelfVotes[shelfNewId].first > normalofShelfVotes[shelfNewId].second)
             normalofShelf[shelfNewId] = vector1;
        else
             normalofShelf[shelfNewId] = vector2;
    }
}


cv::Point2f HierarchicalConstructingNode::computeNormalforSingleShelf(const std::unordered_set<uint64_t>  & shelfId, const shelf & shelfAttri)
{
    size_t shelfPointsSize = shelfAttri.pointsShelf.size();
    //RCLCPP_INFO(node_->get_logger(), "shelf points number is %d", shelfPointsSize);
    cv::Point2f normalforShelf;
    normalforShelf.x = 0;
    normalforShelf.y = 0;
    if(shelfPointsSize >= oriShelfDisMin)
    {
        cv::Point2f vector1, vector2;
        vector1.x = -(shelfAttri.pointsShelf.back().y - shelfAttri.pointsShelf.front().y);
        vector1.y = (shelfAttri.pointsShelf.back().x - shelfAttri.pointsShelf.front().x);
        vector2.x = (shelfAttri.pointsShelf.back().y - shelfAttri.pointsShelf.front().y);
        vector2.y = -(shelfAttri.pointsShelf.back().x - shelfAttri.pointsShelf.front().x);
        size_t norNum1 = 0, norNum2 = 0;
        for(auto nodeIt = semanticMap.nodes.begin(); nodeIt != semanticMap.nodes.end(); ++nodeIt)
        {
            if(!shelfId.count(nodeIt->first))
                continue;
            for(auto atrIt = nodeIt->second.attributes.begin(); atrIt != nodeIt->second.attributes.end(); ++ atrIt)
            {
                if(atrIt->description != "normal")
                    continue;

                cv::Point2f point;
                std::vector<float> dataPre;
                transforInt8toFloat(atrIt->data, dataPre, atrIt->length);
                point.x = dataPre[0];
                point.y = dataPre[1];

                cv::Point2f robotPose, normal;
                normal.x = point.x;
                normal.y = point.y;

                float cosAngle1 = (vector1.x * normal.x + vector1.y *  normal.y)
                                    /(std::sqrt(vector1.x*vector1.x+vector1.y*vector1.y)
                                    *std::sqrt(normal.x * normal.x + normal.y * normal.y));

                float cosAngle2 = (vector2.x * normal.x + vector2.y *  normal.y)
                                    /(std::sqrt(vector2.x*vector2.x+vector2.y*vector2.y)
                                    *std::sqrt(normal.x * normal.x + normal.y * normal.y));

                if(cosAngle1 > cosAngle2)
                {
                    norNum1++;
                }
                else
                {
                    norNum2++;
                }

            }
        }

        if(norNum1 > norNum2)
             normalforShelf = vector1;
        else
             normalforShelf = vector2;
    }

    return normalforShelf;
}


bool HierarchicalConstructingNode::refineShelftoRemoveLargeInterval(std::vector<std::pair<size_t, cv::Point2f>> inlierPointsPairs, std::vector<uchar> & inliers, bool isX)
{
    bool isDone = false;
    std::vector<std::pair<size_t, cv::Point2f>> ps;
    std::vector<std::vector<std::pair<size_t, cv::Point2f>>> pointsSeg;
    for(size_t i = 0; i< inlierPointsPairs.size(); i++)
    {
        cv::Point2f pt = inlierPointsPairs[i].second;
        if(ps.size() == 0)
        {
            ps.push_back(inlierPointsPairs[i]);
        }
        else
        {
            cv::Point2f pt_ = ps.back().second;
            float dis;
            if(isX)
             dis = fabs(pt.x - pt_.x);
            else
             dis = fabs(pt.y - pt_.y);
            if(dis > refineShelfDisInterval)
            {
                pointsSeg.push_back(ps);
                ps.clear();
                ps.push_back(inlierPointsPairs[i]);
            }
            else
            {
                ps.push_back(inlierPointsPairs[i]);
            }
        }
    }
    if(ps.size() != 0)
       pointsSeg.push_back(ps);

    if(pointsSeg.size() != 1)
    {
        isDone = true;
        size_t maxNum = 0;
        size_t maxId;
        for(size_t i =0; i< pointsSeg.size(); ++i)
        {
        if(pointsSeg[i].size() > maxNum)
        {
            maxNum = pointsSeg[i].size();
            maxId = i;
        }
        }

        for(size_t i = 0; i< inliers.size(); ++i)
        {
            bool isFound = false;
            for(size_t j = 0; j< pointsSeg[maxId].size(); ++j)
            {
                if( pointsSeg[maxId][j].first == i)
                {
                    isFound = true;
                    break;
                }
            }
            inliers[i] = isFound;
        }
    }
    return isDone;
}



void HierarchicalConstructingNode::refineShelfSecondly(std::unordered_map<uint64_t, size_t> idPairs, std::unordered_set<size_t> & outlierId)
{
    std::unordered_set<uint64_t> shelfId;
    for(auto it = idPairs.begin(); it != idPairs.end(); ++it)
    {
       shelfId.insert(it->first);
    }
    std::vector<std::pair<std::string, float>> outlierList;
    std::unordered_set<std::string> labels = computeShelfLabels(shelfId);
    for(auto obTypeIt = labels.begin(); obTypeIt != labels.end(); ++ obTypeIt)
    {
        std::list<Attribute> attributes;
        std::vector<std::vector<float>> translations;
        for(auto iter = shelfId.begin(); iter != shelfId.end(); iter++)
        {
            if(semanticMap.nodes[*iter].label == *obTypeIt)
            {
                for(std::list<Attribute>::iterator iter1 = semanticMap.nodes[*iter].attributes.begin(); iter1 != semanticMap.nodes[*iter].attributes.end(); ++ iter1)
                {
                    if(iter1->description == "translation")
                    {
                        std::vector<float> data;
                        transforInt8toFloat(iter1->data, data, iter1->length);
                        translations.push_back(data);
                    }
                }
            }
        }

        std::vector<float> zs;
        std::vector<std::vector<std::vector<float>>> translationsSeg;
        for(size_t i = 0; i< translations.size(); i++)
        {
            float z = translations[i][2];
            bool isFound = false;
            for(size_t j = 0;j < zs.size(); ++j)
            {
                if(fabs(z - zs[j]) < thresZ)
                {
                    isFound = true;
                    translationsSeg[j].push_back(translations[i]);
                    break;
                }
            }
            if(!isFound)
            {
                zs.push_back(z);
                std::vector<std::vector<float>> t1;
                t1.push_back(translations[i]);
                translationsSeg.push_back(t1);
            }
        }

        for(size_t j = 0; j< translationsSeg.size(); ++j)
        {
            //RCLCPP_INFO(node_->get_logger(), "number is %d", translationsSeg[j].size());
            //RCLCPP_INFO(node_->get_logger(), "type is %s", (*obTypeIt).c_str());
            if(translationsSeg[j].size() > discardObjectNumInArea)
               continue;


            float z = translationsSeg[j][0][2];
            outlierList.push_back(std::make_pair(*obTypeIt, z));
        }
    }

    //remvoe outlier
    for(auto nodeIt = semanticMap.nodes.begin(); nodeIt != semanticMap.nodes.end(); ++nodeIt)
    {
        if(!shelfId.count(nodeIt->first))
            continue;

        for(size_t i =0; i< outlierList.size(); ++i)
        {
            if(outlierList[i].first != nodeIt->second.label)
               continue;

            for(auto atrIt = nodeIt->second.attributes.begin(); atrIt != nodeIt->second.attributes.end(); ++ atrIt)
            {
                if(atrIt->description != "translation")
                    continue;


                std::vector<float> pointPre;
                transforInt8toFloat(atrIt->data, pointPre, atrIt->length);
                float z = pointPre[2];
                if(fabs(z - outlierList[i].second) > thresZ)
                   continue;
                outlierId.insert(idPairs[nodeIt->first]);
            }
        }
    }
}



void HierarchicalConstructingNode::refineShelf(std::vector<cv::Point2f> points, std::vector<uchar> & inliers, std::vector<uint64_t> ids_)
{

    if(points.size() != inliers.size())
       return;

    std::vector<std::pair<size_t, cv::Point2f>> inlierPointsPairs;
    float maxX = -100000, minX = 10000, maxY = -10000, minY = 10000;
    bool isInlierIn = false;
    for(size_t inId = 0; inId< inliers.size(); ++inId)
    {
        if(inliers[inId])
        {
            isInlierIn = true;
            inlierPointsPairs.push_back(std::make_pair(inId, points[inId]));
            if(points[inId].x > maxX)
               maxX = points[inId].x;
            if(points[inId].y > maxY)
               maxY = points[inId].y;
            if(points[inId].x < minX)
               minX = points[inId].x;
            if(points[inId].y < minY)
               minY = points[inId].y;
        }

    }
    //RCLCPP_INFO(node_->get_logger(), "inlier number is %d", inlierPointsPairs.size());
    if(!isInlierIn)
       return;

    float disx = maxX - minX;
    float disy = maxY - minY;
    bool isX = disx > disy ? true : false;

    if(isX)
        std::sort(inlierPointsPairs.begin(), inlierPointsPairs.end(), comparePointsPairsX);
    else
        std::sort(inlierPointsPairs.begin(), inlierPointsPairs.end(), comparePointsPairsY);
    bool isDone = refineShelftoRemoveLargeInterval(inlierPointsPairs,inliers, isX);

    if(!isDone)
    {
        if(isX)
          std::sort(inlierPointsPairs.begin(), inlierPointsPairs.end(), comparePointsPairsY);
        else
          std::sort(inlierPointsPairs.begin(), inlierPointsPairs.end(), comparePointsPairsX);
        isDone = refineShelftoRemoveLargeInterval(inlierPointsPairs,inliers, !isX);
    }

    // //remove the item whose area is small
    isInlierIn = false;
    std::unordered_set<uint64_t> idTrue;
    std::unordered_map<uint64_t, size_t> idPair;
    for(size_t inId = 0; inId< inliers.size(); ++inId)
    {
        if(inliers[inId])
        {
            isInlierIn = true;
            idTrue.insert(ids_[inId]);
            idPair[ids_[inId]] = inId;
        }
    }

     if(!isInlierIn)
       return;

    std::unordered_set<size_t>  outlierId;
    refineShelfSecondly(idPair, outlierId);

    for(auto it = outlierId.begin(); it != outlierId.end(); ++it)
    {
        inliers[*it] = 0;
    }
}


void HierarchicalConstructingNode::processPreCheckedIntersec(std::vector<std::unordered_set<uint64_t>> & shelfId, const std::vector<size_t> & newId)
{
    std::unordered_map<size_t, size_t> newId_;
    for(size_t id1 = 0; id1 < newId.size(); ++id1)
    {
        newId_[newId[id1]] = id1;
    }
    for(auto it = directedGiveId.begin(); it != directedGiveId.end(); ++it)
    {
        for(auto it1 = it->second.begin(); it1 != it->second.end(); ++it1)
        {
            for(auto it2 = it1->second.begin();it2 != it1->second.end(); ++it2)
            {
                if(it2->second > intersecShelfItemNumforAdd)
                {
                    shelfId[newId_[it1->first]].insert(it2->first);
                    shelfId[newId_[it->first]].erase(it2->first);
                    shelfIdandPoints[it1->first].insert(it2->first);
                    shelfIdandPoints[it->first].erase(it2->first);
                }

            }
        }
    }
}


void HierarchicalConstructingNode::extractShelf(rclcpp::Time time)
{
    //filter all point2f of all object node
    std::vector<cv::Point2f> points;
    std::vector<uint64_t> ids;
    for(auto nodeIt = semanticMap.nodes.begin(); nodeIt != semanticMap.nodes.end(); ++nodeIt)
    {
       for(auto atrIt = nodeIt->second.attributes.begin(); atrIt != nodeIt->second.attributes.end(); ++ atrIt)
       {
           if(atrIt->description != "translation")
              continue;

           cv::Point2f point;
           std::vector<float> dataPre;
           transforInt8toFloat(atrIt->data, dataPre, atrIt->length);
           point.x = dataPre[0];
           point.y = dataPre[1];
           points.push_back(point);
           ids.push_back(nodeIt->first);
       }
    }

    std::vector<cv::Point2f> pointVector(points);
    size_t noinlierNum = pointVector.size();
    size_t prenoinlierNum = pointVector.size();
    std::vector<std::unordered_set<uint64_t>> shelfId;
    std::vector<std::unordered_set<std::string>> shelfIdandLabels;
    std::vector<std::vector<cv::Point2f>> shelfPoints;
    bool isContinue;
    do
    {
        isContinue = false;
        prenoinlierNum = noinlierNum;
        std::vector<uchar> inliers;
        cv::Vec4f lineParams;
        std::vector<cv::Point2f> line2p = fitLineRansac(pointVector, lineParams, inliers, fitLineIterationNum, fitLineSigmaOrdinay, scoreThresh);

        noinlierNum = 0;
        std::unordered_set<uint64_t> partShelfId;
        std::unordered_set<std::string> partShelfLabels;

        std::vector<uint64_t> ids_b;
        std::vector<cv::Point2f> pointVector_b;

        size_t inlierNum_ = 0;
        for(size_t inId = 0; inId<inliers.size(); ++inId)
        {
            if(inliers[inId])
                inlierNum_++;
        }
        //RCLCPP_INFO(node_->get_logger(), "all number is %d", pointVector.size());
        //RCLCPP_INFO(node_->get_logger(), "inlier number is %d", inlierNum_);
        if(inlierNum_ != 0)
        {
            refineShelf(pointVector, inliers, ids);
        }

        //calculate the number of inlier

        for(size_t inId = 0; inId<inliers.size(); ++inId)
        {
            if(!inliers[inId])
                noinlierNum++;
        }

        //RCLCPP_INFO(node_->get_logger(), "no inlier number is %d", noinlierNum);
        //if find new line
        if(prenoinlierNum != noinlierNum)
        {
            for(size_t inId1 = 0; inId1 < pointVector.size(); ++inId1)
            {
                if(inliers[inId1])
                {
                     partShelfId.insert(ids[inId1]);
                     partShelfLabels.insert(semanticMap.nodes[ids[inId1]].label);
                }
                else
                {
                     pointVector_b.push_back(pointVector[inId1]);
                     ids_b.push_back(ids[inId1]);
                }
            }
            pointVector = pointVector_b;
            ids = ids_b;
            bool isMerge = false;
            size_t mergeId;

            //To see whether this new line can be merged with the other already found lines
            for(size_t spId = 0; spId < shelfId.size(); ++ spId)
            {
                double intersect_Area = 0;
                computeIntersecArea(shelfId[spId], partShelfId, intersect_Area);
                double area = computeShelfPointsArea(shelfId[spId]);
                double area1 = computeShelfPointsArea(partShelfId);
                if( (intersect_Area / area) > intersecThreshforMergeLine && (intersect_Area / area1) > intersecThreshforMergeLine) //the second value bigger
                {
                    isMerge = true;
                    shelfId[spId].insert(partShelfId.begin(), partShelfId.end());
                    shelfIdandLabels[spId].insert(partShelfLabels.begin(), partShelfLabels.end());
                    break;
                }
            }

            if(!isMerge)
            {
               shelfId.push_back(partShelfId);
               shelfIdandLabels.push_back(partShelfLabels);
               shelfPoints.push_back(line2p);
            }
        }
    }while(prenoinlierNum != noinlierNum);

    //Shelf Id tracking
    std::vector<size_t> newId;
    trackShelf(shelfId, newId);

    //processPreCheckedIntersec(shelfId, newId);
    //intersecShelfProcessing(shelfId, newId);

    //size_t newestId = 0;
    //findNewestShelfId(newId, newestId);
    for(size_t i = 0;i<shelfPoints.size();++i)
    {
        //RCLCPP_INFO(node_->get_logger(), "shelf size is %d", shelfPoints.size());
        shelf shelfAttri;
        shelfAttri.currentId = newId[i];
        computeShelfAttribute(shelfId[i], shelfAttri);
        addShelfIntoMap(shelfAttri);

        computeNormalforShelf(shelfId[i], i, newId[i], shelfAttri, time);

        extractAisle(newId[i], shelfAttri);

        if(showShelf)
           visualizeShelf(newId[i], shelfAttri);
    }
    if(showAisle)
    {
        for(auto it = aisles.begin(); it != aisles.end(); ++it)
        {
            visualizeAisle(it->second.points, it->second.cpts);
        }
    }
    //RCLCPP_INFO(node_->get_logger(), "aisle size is %d", aisles.size());
    //RCLCPP_INFO(node_->get_logger(), "normal shelf size is %d", normalofShelf.size());
    preFrameShelfId = shelfId;
    marker_pub_->publish(marker_array);
}


float HierarchicalConstructingNode::computeDisofTwoPoints(cv::Point2f pt1, cv::Point2f pt2)
{
    float distance = std::pow((pt1.x - pt2.x), 2) + std::pow((pt1.y - pt2.y), 2);
    distance = std::sqrt(distance);
    return distance;
}


float HierarchicalConstructingNode::computeScaleofOneItemInShelf(std::string type, std::unordered_set<uint64_t> & shelfId)
{
    size_t allCount = 0, count = 0;
    for(auto nodeIt = semanticMap.nodes.begin(); nodeIt != semanticMap.nodes.end(); ++nodeIt)
    {
        if(!shelfId.count(nodeIt->first))
            continue;
        ++allCount;
        if(nodeIt->second.label == type)
        ++count;
    }
    float scale = ((float)count) / allCount;
    return scale;
}


void HierarchicalConstructingNode::intersecShelfProcessing(std::vector<std::unordered_set<uint64_t>> & shelfId, const std::vector<size_t> & newId)
{
    for(size_t id = 0;id< shelfId.size(); ++id)
    {
        for(size_t ids = id + 1; ids < shelfId.size(); ++ids)
        {
            double intersect_Area = 0;
            computeIntersecArea(shelfId[id], shelfId[ids], intersect_Area);
            //if(intersect_Area == 0)
            //   continue;
            //RCLCPP_INFO(node_->get_logger(), "Go into intersec of shelf %d and shelf %d is %f", newId[id], newId[ids], intersect_Area);
            std::vector<std::pair<uint64_t, std::pair<std::string, cv::Point2f>>> pointsShelf1 = computePointLabelPairs(shelfId[id]);
            std::vector<std::pair<uint64_t, std::pair<std::string, cv::Point2f>>> pointsShelf2 = computePointLabelPairs(shelfId[ids]);
            std::sort(pointsShelf1.begin(), pointsShelf1.end(), comparePointsIdPairsY);
            std::sort(pointsShelf2.begin(), pointsShelf2.end(), comparePointsIdPairsY);
            std::vector<float> dis;
            dis.resize(4);
            dis[0] = computeDisofTwoPoints(pointsShelf1.front().second.second, pointsShelf2.front().second.second);
            dis[1] = computeDisofTwoPoints(pointsShelf1.front().second.second, pointsShelf2.back().second.second);
            dis[2] = computeDisofTwoPoints(pointsShelf1.back().second.second, pointsShelf2.front().second.second);
            dis[3] = computeDisofTwoPoints(pointsShelf1.back().second.second, pointsShelf2.back().second.second);

            size_t num = 0, id_ = 0;
            for(size_t i = 0;i<dis.size(); ++i)
            {
                if(dis[i] < disofIntersecShelfPointsThresh)
                {
                    ++num;
                    id_ = i;
                }

            }

            if( (num != 1) && (intersect_Area == 0))
               continue;

            if( (num == 0) && (intersect_Area != 0))
            {
                for(size_t i = 0;i<dis.size(); ++i)
                {
                    if(dis[i] < refineShelfDisInterval)
                    {
                        ++num;
                        id_ = i;
                    }

                }
                if(num == 0)
                  continue;
            }

            std::unordered_set<std::string> identicalTypes;
            if(id_ == 1)
            {
               std::sort(pointsShelf2.begin(), pointsShelf2.end(), comparePointsIdPairsY_);
            }
            else if(id_ == 2)
            {
               std::sort(pointsShelf1.begin(), pointsShelf1.end(), comparePointsIdPairsY_);
            }
            else if(id_ == 3)
            {
               std::sort(pointsShelf1.begin(), pointsShelf1.end(), comparePointsIdPairsY_);
               std::sort(pointsShelf2.begin(), pointsShelf2.end(), comparePointsIdPairsY_);
            }

            for(size_t id1 = 0; id1 < scoreThresh; ++id1)
            {
                for(size_t id2 = 0; id2 < scoreThresh; ++id2)
                {
                    if(pointsShelf1[id1].second.first == pointsShelf2[id2].second.first)
                        identicalTypes.insert(pointsShelf1[id1].second.first);
                }
            }

            if(identicalTypes.size() == 0)
               continue;
            //RCLCPP_INFO(node_->get_logger(), "Go into intersec size %d", identicalTypes.size());
            for(auto it = identicalTypes.begin(); it != identicalTypes.end(); ++it)
            {
                float scale1 = computeScaleofOneItemInShelf(*it, shelfId[id]);
                float scale2 = computeScaleofOneItemInShelf(*it, shelfId[ids]);
                //RCLCPP_INFO(node_->get_logger(), "shelfid %d and shelf id %d :scale is %f %f name is %s", newId[id], newId[ids], scale1, scale2, (*it).c_str());
                if(scale1 > 2*scale2)
                {
                    for(size_t checkId = 0; checkId < intersecShelfCheckNumber; ++checkId)
                    {
                        if(pointsShelf2[checkId].second.first == *it)
                        {
                            shelfId[id].insert(pointsShelf2[checkId].first);
                            shelfId[ids].erase(pointsShelf2[checkId].first);
                            shelfIdandPoints[newId[id]].insert(pointsShelf1[checkId].first);
                            shelfIdandPoints[newId[ids]].erase(pointsShelf1[checkId].first);
                            if(directedGiveId.count(newId[ids]) && directedGiveId[newId[ids]].count(newId[id]) && directedGiveId[newId[ids]][newId[id]].count(pointsShelf2[checkId].first))
                                directedGiveId[newId[ids]][newId[id]][pointsShelf2[checkId].first]++;
                            else
                            {
                                directedGiveId[newId[ids]][newId[id]][pointsShelf2[checkId].first] = 1;
                            }


                        }
                    }
                }
                else if(scale2 > 2*scale1)
                {
                    for(size_t checkId = 0; checkId < intersecShelfCheckNumber; ++checkId)
                    {
                        //RCLCPP_INFO(node_->get_logger(), "type name is %s",pointsShelf1[checkId].second.first.c_str());
                        if(pointsShelf1[checkId].second.first == *it)
                        {
                            shelfId[ids].insert(pointsShelf1[checkId].first);
                            shelfId[id].erase(pointsShelf1[checkId].first);
                            shelfIdandPoints[newId[ids]].insert(pointsShelf1[checkId].first);
                            shelfIdandPoints[newId[id]].erase(pointsShelf1[checkId].first);
                            if(directedGiveId.count(newId[id]) && directedGiveId[newId[id]].count(newId[ids]) && directedGiveId[newId[id]][newId[ids]].count(pointsShelf1[checkId].first))
                                directedGiveId[newId[id]][newId[ids]][pointsShelf1[checkId].first]++;
                            else
                            {
                                directedGiveId[newId[id]][newId[ids]][pointsShelf1[checkId].first] = 1;
                            }
                        }
                    }
                }
            }
        }
    }
}


void HierarchicalConstructingNode::mergeShelf(std::vector<std::unordered_set<uint64_t>> & shelfId, std::vector<size_t> & newId)
{
    std::vector<std::unordered_set<size_t>> mergeShelfIds;
    for(size_t i = 0; i < shelfId.size() - 1; ++i)
    {
        for(size_t j = i + 1; j < shelfId.size(); ++j)
        {
            bool condition1 = false, condition2 = false;
            double intersecArea = 0;
            computeIntersecArea(shelfId[i], shelfId[j], intersecArea);
            if(intersecArea != 0)
                condition1 = true;
            if(!condition1)
            {
                for(auto it1 = shelfId[i].begin(); it1 != shelfId[i].end(); ++it1)
                {
                    for(auto it2 = shelfId[j].begin(); it2 != shelfId[j].end(); ++it2)
                    {
                        double dis = 0;
                        std::vector<float> dataPre, dataPre1;
                        for(auto atrIt = semanticMap.nodes[*it1].attributes.begin(); atrIt != semanticMap.nodes[*it1].attributes.end(); ++ atrIt)
                        {
                            if(atrIt->description != "translation")
                                continue;
                            transforInt8toFloat(atrIt->data, dataPre, atrIt->length);
                        }
                        for(auto atrIt = semanticMap.nodes[*it2].attributes.begin(); atrIt != semanticMap.nodes[*it2].attributes.end(); ++ atrIt)
                        {
                            if(atrIt->description != "translation")
                                continue;
                            transforInt8toFloat(atrIt->data, dataPre1, atrIt->length);
                        }
                        dis = std::sqrt( (dataPre[0] - dataPre1[0]) * (dataPre[0] - dataPre1[0]) + (dataPre[1] - dataPre1[1]) * (dataPre[1] - dataPre1[1])
                        + (dataPre[2] - dataPre1[2]) * (dataPre[2] - dataPre1[2]) );

                        if(dis < objectDisforMergeShelf)
                        {
                            condition1 = true;
                            break;
                        }
                    }
                    if(condition1)
                       break;
                }
            }

            //compute normal
            shelf shelfAttri, shelfAttri1;
            computeShelfAttribute(shelfId[i], shelfAttri);
            computeShelfAttribute(shelfId[j], shelfAttri1);
            cv::Point2f normal1 = computeNormalforSingleShelf(shelfId[i], shelfAttri);
            cv::Point2f normal2 = computeNormalforSingleShelf(shelfId[j], shelfAttri1);
            float cosAngle = (normal1.x * normal2.x + normal1.y *  normal2.y)
                                    /(std::sqrt(normal1.x*normal1.x+normal1.y*normal1.y)
                                    *std::sqrt(normal2.x * normal2.x + normal2.y * normal2.y));
            if(cosAngle > cosValueforMergeShelf)
               condition2 = true;

            if(condition1 && condition2)
            {
               bool isFound = false;
               for(size_t mId = 0; mId < mergeShelfIds.size(); ++mId)
               {
                  if(mergeShelfIds[mId].count(i) || mergeShelfIds[mId].count(j))
                  {
                     mergeShelfIds[mId].insert(i);
                     mergeShelfIds[mId].insert(j);
                     isFound = true;
                     break;
                  }
               }
               if(!isFound)
               {
                  std::unordered_set<size_t> shelfIds_;
                  shelfIds_.insert(i);
                  shelfIds_.insert(j);
                  mergeShelfIds.push_back(shelfIds_);
               }

            }
        }
    }
}


void HierarchicalConstructingNode::trackShelf(const std::vector<std::unordered_set<uint64_t>> & shelfId, std::vector<size_t> & newId)
{
    std::unordered_set<size_t> usedShelfId;
    if(preFrameShelfId.size() != 0)
    {
        std::unordered_set<size_t> remainedIds;
        std::vector<size_t> newId_;
        for(auto id = 0; id < shelfId.size(); ++id)
        {
            bool isFound = false;
            float maxScore = -1;
            uint64_t maxIdScore = 0;
            for(auto it1 = shelfIdandPoints.begin(); it1 != shelfIdandPoints.end(); ++it1)
            {
               double area = computeShelfPointsArea(it1->second);
               double intersect_Area = 0;
               computeIntersecArea(shelfId[id], it1->second, intersect_Area);
               double scale = intersect_Area / area;
               if(scale > maxScore)
               {
                  maxScore = scale;
                  maxIdScore = it1->first;
               }
            }

            if(maxScore > intersecThreshforTrackLine)
            {
                newId_.push_back(maxIdScore);
                usedShelfId.insert(maxIdScore);
                isFound = true;
            }

            if(!isFound)
            {
                remainedIds.insert(id);
            }
        }

        if(remainedIds.size() != 0)
        {
            size_t count = 0;
            for(auto id = 0; id < shelfId.size(); ++id)
            {
                if(!remainedIds.count(id))
                {
                    newId.push_back(newId_[count]);
                    ++count;
                    continue;
                }

                float maxScore = 0;
                uint64_t maxIdScore = 0;
                for(auto it1 = shelfIdandPoints.begin(); it1 != shelfIdandPoints.end(); ++it1)
                {
                    if(usedShelfId.count(it1->first))
                       continue;
                    double area = computeShelfPointsArea(it1->second);
                    double intersect_Area = 0;
                    computeIntersecArea(shelfId[id], it1->second, intersect_Area);
                    double scale = intersect_Area / area;
                    if(scale > maxScore)
                    {
                        maxScore = scale;
                        maxIdScore = it1->first;
                    }
                }

                if(maxScore != 0)
                {
                    newId.push_back(maxIdScore);
                    usedShelfId.insert(maxIdScore);
                }
                else
                {
                    newId.push_back(shelfIdandPoints.size() + 1);
                }
            }
        }
        else
        {
            newId = newId_;
        }
        shelfIdandPoints.clear();

        std::unordered_set<size_t> biggerId, normalId;
        for(size_t newIdId = 0; newIdId < newId.size(); ++newIdId)
        {
            if(newId[newIdId] > newId.size())
               biggerId.insert(newIdId);
            else
               normalId.insert(newId[newIdId]);
        }

        for(size_t newIdId = 0; newIdId < newId.size(); ++newIdId)
        {
            if(biggerId.count(newIdId))
            {
                for(size_t givenId = 1; givenId < newId.size() + 1; ++givenId)
                {
                    if(normalId.count(givenId))
                       continue;
                    newId[newIdId] = givenId;
                    normalId.insert(givenId);
                    break;
                }
            }
        }



        for(auto id = 0; id < shelfId.size(); ++id)
        {
            shelfIdandPoints.insert(std::make_pair(newId[id], shelfId[id]));
        }
    }
    else if(shelfId.size() != 0)
    {
        for(size_t i = 0; i < shelfId.size(); ++i)
        {
           shelfIdandPoints.insert(std::make_pair(i + 1, shelfId[i]));
           newId.push_back(i + 1);
        }
    }
}


void HierarchicalConstructingNode::visualizeShelf(size_t newestShelfId, const shelf & shelfAttri)
{
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = node_->now();
    marker.ns = "arrows";
    marker.id = id_arrowShelf;
    id_arrowShelf++;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = shelfAttri.center[0];
    marker.pose.position.y = shelfAttri.center[1];
    marker.pose.position.z = shelfAttri.center[2];

    marker.pose.orientation.w = 1;
    //marker.pose.orientation.w = cos(shelfAttri.angle*M_PI/180.0 );
    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    //marker.pose.orientation.z = sin(shelfAttri.angle*M_PI/180.0);
    marker.pose.orientation.z = 0;



    marker.scale.x = shelfAttri.disxyz[0];
    marker.scale.y = shelfAttri.disxyz[1];
    marker.scale.z = shelfAttri.disxyz[2];

    if(!isYaxis)
    {
        marker.scale.x = shelfAttri.length;
        marker.scale.y = 0.3;
        marker.scale.z = shelfAttri.height;

        marker.pose.orientation.w = cos(shelfAttri.angle / 2.0 );
        marker.pose.orientation.z = sin(shelfAttri.angle / 2.0 );

    }

    std::string shelfId = "shelf" + std::to_string(newestShelfId);

    if(!shelfColor.count(shelfId))
    {
        marker.color.r = shelfColor.begin()->second[0];
        marker.color.g = shelfColor.begin()->second[1];
        marker.color.b = shelfColor.begin()->second[2];
        marker.color.a = shelfColor.begin()->second[3];
    }
    else
    {
        marker.color.r = shelfColor[shelfId][0];
        marker.color.g = shelfColor[shelfId][1];
        marker.color.b = shelfColor[shelfId][2];
        marker.color.a = shelfColor[shelfId][3];
    }

    marker_array.markers.push_back(marker);


    //add text for each shelf
    marker.header.frame_id = "map";
    marker.header.stamp = node_->now();
    marker.ns = "text";
    marker.id = id_arrowShelf;
    id_arrowShelf++;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = shelfAttri.center[0];
    marker.pose.position.y = shelfAttri.center[1];
    marker.pose.position.z = shelfAttri.center[2] + 0.4;
    marker.pose.orientation.x = 0.0;
    marker.pose.orientation.y = 0.0;
    marker.pose.orientation.z = 0.0;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.3;
    marker.scale.y = 0.3;
    marker.scale.z = 0.3;

    std::string text = "Shelf" + std::to_string(newestShelfId);
    marker.text = text.c_str();
    marker.frame_locked = true;
    marker_array.markers.push_back(marker);
}


void HierarchicalConstructingNode::computeShelfAttribute(const std::unordered_set<uint64_t>  & shelfId, shelf & shelfAttri)
{
    float maxX = -100000, minX = 10000, maxY = -10000, minY = 10000, maxZ = -10000, minZ = 10000;
    std::vector<cv::Point2f> pointsShelf;
    for(auto nodeIt = semanticMap.nodes.begin(); nodeIt != semanticMap.nodes.end(); ++nodeIt)
    {
        if(!shelfId.count(nodeIt->first))
            continue;
        for(auto atrIt = nodeIt->second.attributes.begin(); atrIt != nodeIt->second.attributes.end(); ++ atrIt)
        {
            if(atrIt->description != "translation")
                continue;

            cv::Point3f point;
            std::vector<float> dataPre;
            transforInt8toFloat(atrIt->data, dataPre, atrIt->length);
            point.x = dataPre[0];
            point.y = dataPre[1];
            point.z = dataPre[2];

            if(point.x > maxX)
                maxX = point.x;
            if(point.x < minX)
                minX = point.x;
            if(point.y > maxY)
                maxY = point.y;
            if(point.y < minY)
                minY = point.y;
            if(point.z > maxZ)
                maxZ = point.z;
            if(point.z < minZ)
                minZ = point.z;

            cv::Point2f point2d;
            point2d.x = dataPre[0];
            point2d.y = dataPre[1];
            pointsShelf.push_back(point2d);
        }
    }
    std::vector<uchar> inliersM;
    cv::Vec4f lineParamsM, lineParamsM1;
    std::vector<cv::Point2f> line2pM = fitLineRansac(pointsShelf, lineParamsM, inliersM, fitLineIterationNum, fitLineSigmaAccuracy, scoreThreshB);
    cv::fitLine(pointsShelf, lineParamsM1, cv::DIST_L2, 0, 0.01, 0.01);

    float disx = maxX - minX;
    float disy = maxY - minY;
    float disz = maxZ - minZ;
    if(disx > disy)
            std::sort(pointsShelf.begin(), pointsShelf.end(), comparePointsX);
    else
            std::sort(pointsShelf.begin(), pointsShelf.end(), comparePointsY);
    float centerX = minX + 0.5 * disx;
    float centerY = minY + 0.5 * disy;
    float centerZ = minZ + 0.5 * disz;

    float angle = 0;
    //if(line2pM.size() == 0)
    angle = atan2(pointsShelf.back().y - pointsShelf.front().y, pointsShelf.back().x - pointsShelf.front().x);
    // else
    //     angle = atan2(line2pM[1].x - line2pM[0].x, line2pM[1].y - line2pM[0].y);

    shelfAttri.center.push_back(centerX);
    shelfAttri.center.push_back(centerY);
    shelfAttri.center.push_back(centerZ);
    shelfAttri.angle = angle;
    shelfAttri.length = std::sqrt(disx*disx + disy*disy) + additionLengthforXyz;
    shelfAttri.height = disz + additionLengthforXyz;
    shelfAttri.pointsShelf = pointsShelf;
    shelfAttri.disxyz.push_back(disx + additionLengthforXyz);
    shelfAttri.disxyz.push_back(disy + additionLengthforXyz + 0.1);
    shelfAttri.disxyz.push_back(disz + additionLengthforXyz);
}


void HierarchicalConstructingNode::findNewestShelfId(const std::vector<size_t> & newId, size_t & newestId)
{
    newestId = 0;
    size_t maxIdScoreForNew = 0;
    for(size_t i = 0; i< newId.size(); ++i)
    {
          if(newId[i] > maxIdScoreForNew)
          {
             maxIdScoreForNew = newId[i];
             newestId = i;
          }
    }
}


bool HierarchicalConstructingNode::changeControlPt(uint64_t aisleId, std::vector<cv::Point2f> pts)
{
    if(!semanticMap.nodes.count(aisleId))
    {
        RCLCPP_INFO(node_->get_logger(), "aisleId %d does not exist", aisleId);
        return false;
    }
    for(auto it = semanticMap.nodes[aisleId].attributes.begin(); it != semanticMap.nodes[aisleId].attributes.end(); ++it)
    {
        if(it->description != "controlPoints")
           continue;

        std::vector<float> dataPre;
        dataPre.push_back(pts[0].x);
        dataPre.push_back(pts[0].y);
        dataPre.push_back(pts[1].x);
        dataPre.push_back(pts[1].y);
        transforFloattoInt8(dataPre, it->data, it->length);
    }
    return true;
}


bool HierarchicalConstructingNode::addAisleIntoMap(const std::vector<cv::Point2f> & pts, size_t newShelfId, float virtualId, std::vector<cv::Point2f> cpts)
{
    if(pts.size() != 2)
       return false;
    if(cpts.size() != 2)
       return false;
    ++maxId;
    rv_ms::Node nodeIns;
    nodeIns.layer = 5;
    nodeIns.label = "aisle";
    rv_ms::Attribute attri;
    attri.description = "point";
    attri.length = 4;
    attri.type = "float";
    std::vector<float> dataPre;
    dataPre.push_back(pts[0].x);
    dataPre.push_back(pts[0].y);
    dataPre.push_back(pts[1].x);
    dataPre.push_back(pts[1].y);
    transforFloattoInt8(dataPre, attri.data, attri.length);
    std::list<rv_ms::Attribute> attributes;
    attributes.push_back(attri);

    attri.description = "virtualId";
    attri.length = 1;
    attri.type = "float";
    std::vector<float> dataPre1;
    if(virtualId == 0)
        virtualId = maxId;
    dataPre1.push_back(virtualId);
    transforFloattoInt8(dataPre1, attri.data, attri.length);
    attributes.push_back(attri);

    attri.description = "controlPoints";
    attri.length = 4;
    attri.type = "float";
    std::vector<float> dataPre2;
    dataPre2.push_back(cpts[0].x);
    dataPre2.push_back(cpts[0].y);
    dataPre2.push_back(cpts[1].x);
    dataPre2.push_back(cpts[1].y);
    transforFloattoInt8(dataPre2, attri.data, attri.length);
    attributes.push_back(attri);

    nodeIns.attributes = attributes;
    semanticMap.nodes.insert(std::make_pair(maxId, nodeIns));

    aisle chan;
    chan.shelfIds.insert(newShelfId);
    chan.id = maxId;
    chan.points.push_back(pts[0]);
    chan.points.push_back(pts[1]);
    chan.virtualId = virtualId;
    chan.cpts.push_back(cpts[0]);
    chan.cpts.push_back(cpts[1]);
    aisles.insert(std::make_pair(maxId, chan));
    return true;
}


void HierarchicalConstructingNode::addRelationEdgesIntoMap(uint64_t pStart, uint64_t pEnd)
{
    rv_ms::Edge edgeIns;
    rv_ms::Attribute attriEdge;
    std::list<rv_ms::Attribute> attributesEdge;
    attriEdge.description = "relation";
    attriEdge.length = 1;
    attriEdge.type = "char";
    std::vector<char> dataPre;
    dataPre.push_back('p');
    transforStringtoInt8(dataPre, attriEdge.data, attriEdge.length);
    attributesEdge.push_back(attriEdge);
    edgeIns.attributes = attributesEdge;
    semanticMap.edges[pStart].insert(std::make_pair(pEnd, edgeIns));

    dataPre.clear();
    dataPre.push_back('c');
    transforStringtoInt8(dataPre, attriEdge.data, attriEdge.length);
    attributesEdge.clear();
    attributesEdge.push_back(attriEdge);
    edgeIns.attributes = attributesEdge;
    semanticMap.edges[pEnd].insert(std::make_pair(pStart, edgeIns));
}


void HierarchicalConstructingNode::visualizeAisle(const std::vector<cv::Point2f> &  pts, const std::vector<cv::Point2f> & cpts)
{
    visualization_msgs::msg::Marker marker_;
    marker_.header.frame_id = "map";
    marker_.header.stamp = node_->now();
    marker_.ns = "line";
    marker_.id = id_arrowChannel;
    id_arrowChannel++;
    marker_.type = visualization_msgs::msg::Marker::ARROW;
    marker_.action = visualization_msgs::msg::Marker::ADD;


    marker_.scale.x = 0.05;
    marker_.scale.y = 0.08;
    marker_.scale.z = 0.1;

    geometry_msgs::msg::Point point_, point_1;
    point_.x = pts[0].x;
    point_.y = pts[0].y;
    point_.z = 0.0;

    point_1.x = pts[1].x;
    point_1.y = pts[1].y;
    point_1.z = 0.0;
    marker_.points.push_back(point_);
    marker_.points.push_back(point_1);
    marker_.color.r = 0.2f;
    marker_.color.g = 1.0f;
    marker_.color.b = 0.2f;
    marker_.color.a = 1.0;
    marker_array.markers.push_back(marker_);
    marker_.points.clear();
    marker_.header.stamp = node_->now();
    marker_.id = id_arrowChannel;
    id_arrowChannel++;
    marker_.points.push_back(point_1);
    marker_.points.push_back(point_);
    marker_array.markers.push_back(marker_);

    //add control points for aisle
    marker_.header.stamp = node_->now();
    marker_.ns = "control_point";
    marker_.id = id_arrowChannel;
    id_arrowChannel++;
    marker_.type = visualization_msgs::msg::Marker::SPHERE;
    marker_.action = visualization_msgs::msg::Marker::ADD;
    marker_.pose.position.x = cpts[0].x;
    marker_.pose.position.y = cpts[0].y;
    marker_.pose.position.z = 0.0;
    marker_.pose.orientation.x = 0.0;
    marker_.pose.orientation.y = 0.0;
    marker_.pose.orientation.z = 0.0;
    marker_.pose.orientation.w = 1.0;
    marker_.scale.x = 0.2;
    marker_.scale.y = 0.2;
    marker_.scale.z = 0.2;
    marker_.color.r = 0.2f;
    marker_.color.g = 1.0f;
    marker_.color.b = 0.2f;
    marker_.color.a = 1.0;
    marker_array.markers.push_back(marker_);

    //add text for control point
    marker_.header.stamp = node_->now();
    marker_.ns = "text";
    marker_.id = id_arrowChannel;
    id_arrowChannel++;
    marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker_.action = visualization_msgs::msg::Marker::ADD;
    marker_.pose.position.x = cpts[0].x;
    marker_.pose.position.y = cpts[0].y;
    marker_.pose.position.z = 0.2;
    marker_.pose.orientation.x = 0.0;
    marker_.pose.orientation.y = 0.0;
    marker_.pose.orientation.z = 0.0;
    marker_.pose.orientation.w = 1.0;
    marker_.scale.x = 0.1;
    marker_.scale.y = 0.1;
    marker_.scale.z = 0.1;


    marker_.color.r = 1.0f;
    marker_.color.g = 0.0f;
    marker_.color.b = 0.2f;
    marker_.color.a = 1.0;

    std::string textpt = "control_point";
    marker_.text = textpt.c_str();
    marker_.frame_locked = true;
    marker_array.markers.push_back(marker_);

    marker_.header.stamp = node_->now();
    marker_.ns = "control_point";
    marker_.id = id_arrowChannel;
    id_arrowChannel++;
    marker_.type = visualization_msgs::msg::Marker::SPHERE;
    marker_.action = visualization_msgs::msg::Marker::ADD;
    marker_.pose.position.x = cpts[1].x;
    marker_.pose.position.y = cpts[1].y;
    marker_.pose.position.z = 0.0;
    marker_.pose.orientation.x = 0.0;
    marker_.pose.orientation.y = 0.0;
    marker_.pose.orientation.z = 0.0;
    marker_.pose.orientation.w = 1.0;
    marker_.scale.x = 0.2;
    marker_.scale.y = 0.2;
    marker_.scale.z = 0.2;
    marker_.color.r = 0.2f;
    marker_.color.g = 1.0f;
    marker_.color.b = 0.2f;
    marker_.color.a = 1.0;
    marker_array.markers.push_back(marker_);

    //add text for control point
    marker_.header.stamp = node_->now();
    marker_.ns = "text";
    marker_.id = id_arrowChannel;
    id_arrowChannel++;
    marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker_.action = visualization_msgs::msg::Marker::ADD;
    marker_.pose.position.x = cpts[1].x;
    marker_.pose.position.y = cpts[1].y;
    marker_.pose.position.z = 0.2;
    marker_.pose.orientation.x = 0.0;
    marker_.pose.orientation.y = 0.0;
    marker_.pose.orientation.z = 0.0;
    marker_.pose.orientation.w = 1.0;
    marker_.scale.x = 0.1;
    marker_.scale.y = 0.1;
    marker_.scale.z = 0.1;


    marker_.color.r = 1.0f;
    marker_.color.g = 0.0f;
    marker_.color.b = 0.2f;
    marker_.color.a = 1.0;

    textpt = "control_point";
    marker_.text = textpt.c_str();
    marker_.frame_locked = true;
    marker_array.markers.push_back(marker_);

    //add text for each shelf
    marker_.header.stamp = node_->now();
    marker_.ns = "text";
    marker_.id = id_arrowChannel;
    id_arrowChannel++;
    marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker_.action = visualization_msgs::msg::Marker::ADD;
    marker_.pose.position.x = pts[0].x;
    marker_.pose.position.y = pts[0].y;
    marker_.pose.position.z = 0.2;
    marker_.pose.orientation.x = 0.0;
    marker_.pose.orientation.y = 0.0;
    marker_.pose.orientation.z = 0.0;
    marker_.pose.orientation.w = 1.0;
    marker_.scale.x = 0.2;
    marker_.scale.y = 0.2;
    marker_.scale.z = 0.2;


    marker_.color.r = 0.2f;
    marker_.color.g = 1.0f;
    marker_.color.b = 0.2f;
    marker_.color.a = 1.0;

    std::string text = "aisle";
    marker_.text = text.c_str();
    marker_.frame_locked = true;
    marker_array.markers.push_back(marker_);
}


bool HierarchicalConstructingNode::calculateControlPts(size_t aisleNum, std::vector<cv::Point2f> pts, std::vector<cv::Point2f> & controlPts)
{
    if(aisleNum != 1 && aisleNum != 2)
        return false;
    if(aisleNum == 1 && pts.size() != 2)
        return false;
    if(aisleNum == 2 && pts.size() != 4)
        return false;
    if(controlPts.size() != 0)
        controlPts.clear();
    if(aisleNum == 1)
    {
        cv::Point2f vec1, vec2, cpt1, cpt2;
        vec1 = pts[0] - pts[1];
        vec2 = pts[1] - pts[0];

        vec1 = vec1 / std::sqrt(vec1.x * vec1.x + vec1.y * vec1.y);
        vec2 = vec2 / std::sqrt(vec2.x * vec2.x + vec2.y * vec2.y);

        cpt1 = pts[0] + vec1 * controlPtDisToAisle;
        cpt2 = pts[1] + vec2 * controlPtDisToAisle;
        controlPts.push_back(cpt1);
        controlPts.push_back(cpt2);
    }
    else if(aisleNum == 2)
    {
        cv::Point2f vec1, vec2, cpt1, cpt2;
        vec1 = (pts[2] + pts[0]) / 2.0 - (pts[3] + pts[1]) / 2.0;
        vec2 = (pts[3] + pts[1]) / 2.0 - (pts[2] + pts[0]) / 2.0;

        vec1 = vec1 / std::sqrt(vec1.x * vec1.x + vec1.y * vec1.y);
        vec2 = vec2 / std::sqrt(vec2.x * vec2.x + vec2.y * vec2.y);

        cpt1 = (pts[2] + pts[0]) / 2.0 + vec1 * controlPtDisToAisle;
        cpt2 = (pts[3] + pts[1]) / 2.0 + vec2 * controlPtDisToAisle;
        controlPts.push_back(cpt1);
        controlPts.push_back(cpt2);
    }
    return true;
}


void HierarchicalConstructingNode::extractAisle(size_t newestShelfId, const shelf & shelfAttri)
{
    if(normalofShelf.count(newestShelfId))
    {
        //RCLCPP_INFO(node_->get_logger(), "newest shelf id %d", newestShelfId);
        //calculate two endpoints of the aisle
        cv::Point2f pt1, pt2, vector1;
        vector1 = normalofShelf[newestShelfId];

        pt1.x =  shelfAttri.pointsShelf.front().x + vector1.x / std::sqrt(vector1.x * vector1.x + vector1.y * vector1.y) * halfChannelWidth;
        pt1.y =  shelfAttri.pointsShelf.front().y + vector1.y / std::sqrt(vector1.x * vector1.x + vector1.y * vector1.y) * halfChannelWidth;
        pt2.x =  shelfAttri.pointsShelf.back().x + vector1.x / std::sqrt(vector1.x * vector1.x + vector1.y * vector1.y) * halfChannelWidth;
        pt2.y =  shelfAttri.pointsShelf.back().y + vector1.y / std::sqrt(vector1.x * vector1.x + vector1.y * vector1.y) * halfChannelWidth;


        //Find whether the aisle is already existing
        bool isFound = false;
        float virtualId = 0;
        std::vector<cv::Point2f> controlPoints;
        for(auto chanIt = aisles.begin(); chanIt != aisles.end(); ++ chanIt)
        {
            float dis1 = std::sqrt( (chanIt->second.points[0].x - pt1.x)*(chanIt->second.points[0].x - pt1.x)+
                                    (chanIt->second.points[0].y - pt1.y)*(chanIt->second.points[0].y - pt1.y));
            float dis2 = std::sqrt( (chanIt->second.points[1].x - pt2.x)*(chanIt->second.points[1].x - pt2.x) +
                                    (chanIt->second.points[1].y - pt2.y)*(chanIt->second.points[1].y - pt2.y));
            if(dis1 < aisleMergeThresh && dis2 < aisleMergeThresh)
            {
                cv::Point2f vector2, vector3;
                vector2.x = chanIt->second.points[1].x - chanIt->second.points[0].x;
                vector2.y = chanIt->second.points[1].y - chanIt->second.points[0].y;
                vector3.x = pt2.x - pt1.x;
                vector3.y = pt2.y - pt1.y;
                float cosValue = (vector2.x * vector3.x + vector2.y * vector3.y)/(std::sqrt(vector2.x * vector2.x + vector2.y * vector2.y) *
                std::sqrt(vector3.x * vector3.x + vector3.y * vector3.y));
                if(cosValue > cosValueforAisle)
                {
                    isFound = true;
                    //chanIt->second.shelfIds.insert(newestShelfId);
                    //Insert edges between aisle and shelf
                    //addRelationEdgesIntoMap(chanIt->first, currentIdandUId[newestShelfId]);
                    std::vector<cv::Point2f> ptsforCpt;
                    ptsforCpt.push_back(chanIt->second.points[0]);
                    ptsforCpt.push_back(chanIt->second.points[1]);
                    ptsforCpt.push_back(pt1);
                    ptsforCpt.push_back(pt2);
                    calculateControlPts(2, ptsforCpt, controlPoints);
                    chanIt->second.cpts = controlPoints;
                    changeControlPt(chanIt->first, controlPoints);
                    virtualId = chanIt->second.virtualId;
                }

                break;
            }
        }

        //If matching aisle is not found
        //if(!isFound)
        {
            //add aisle
            std::vector<cv::Point2f> pts;
            pts.push_back(pt1);
            pts.push_back(pt2);
            if(!isFound)
                calculateControlPts(1, pts, controlPoints);
            addAisleIntoMap(pts, newestShelfId, virtualId, controlPoints);
            //Insert edges between aisle and shelf
            addRelationEdgesIntoMap(maxId, currentIdandUId[newestShelfId]);
        }
    }
}


void HierarchicalConstructingNode::addShelfIntoMap(const shelf & shelfAttri)
{
    rv_ms::Node nodeIns;
    nodeIns.layer = 4;
    nodeIns.label = "shelf";
    rv_ms::Attribute attri;
    attri.description = "center";
    attri.length = 3;
    attri.type = "float";
    std::vector<float> centerPt;
    centerPt = shelfAttri.center;
    transforFloattoInt8(centerPt, attri.data, attri.length);

    rv_ms::Attribute attri1;
    attri1.description = "length";
    attri1.length = 1;
    attri1.type = "float";
    std::vector<float> lengthPre;
    lengthPre.push_back(shelfAttri.length);
    transforFloattoInt8(lengthPre, attri1.data, attri1.length);

    rv_ms::Attribute attri2;
    attri2.description = "angle";
    attri2.length = 1;
    attri2.type = "float";
    std::vector<float> anglePre;
    anglePre.push_back(shelfAttri.angle);
    transforFloattoInt8(anglePre, attri2.data, attri2.length);

    rv_ms::Attribute attri3;
    attri3.description = "height";
    attri3.length = 1;
    attri3.type = "float";
    std::vector<float> heightPre;
    heightPre.push_back(shelfAttri.height);
    transforFloattoInt8(heightPre, attri3.data, attri3.length);

    std::list<rv_ms::Attribute> attributes;
    attributes.push_back(attri);
    attributes.push_back(attri1);
    attributes.push_back(attri2);
    attributes.push_back(attri3);
    nodeIns.attributes = attributes;
    ++maxId;
    semanticMap.nodes.insert(std::make_pair(maxId, nodeIns));
    currentIdandUId.insert(std::make_pair(shelfAttri.currentId, maxId));
}


void HierarchicalConstructingNode::clearMap()
{
    semanticMap.nodes.clear();
    semanticMap.edges.clear();
    objectTypeList.clear();
    aisles.clear();
    itemArea.clear();
    currentIdandUId.clear();
    marker_array.markers.clear();
    normalofShelfVotes.clear();
    normalofShelf.clear();
    id_arrowShelf = 10000;
    id_arrowChannel = 0;
}


void HierarchicalConstructingNode::objectListCallback(hierarchical_msgs::msg::ObjectList::SharedPtr object_list_msg)
{
    RCLCPP_INFO(node_->get_logger(), "object list call back");
    clearMap();
    size_t objectSize = object_list_msg->classification.size();
    maxId = 0;
    std::pair<NodeId, Node> counterNode;
    bool isCounterFound = false;
    for(size_t obId = 0; obId < objectSize; ++obId)
    {
      Node nodeIns;
      Attribute attribute;
      nodeIns.layer = 2;
      nodeIns.label = object_list_msg->classification[obId];
      std::vector<float> pos;
      pos.push_back(object_list_msg->x[obId]);
      pos.push_back(object_list_msg->y[obId]);
      pos.push_back(object_list_msg->z[obId]);

      attribute.description = "translation";
      attribute.type = "float";
      attribute.length = 3;
      transforFloattoInt8(pos, attribute.data, attribute.length);
      nodeIns.attributes.push_back(attribute);

      if(nodeIns.label == "counter")
      {
         counterNode = std::make_pair(object_list_msg->id[obId], nodeIns);
         isCounterFound = true;
         continue;
      }

      attribute.description = "normal";
      attribute.type = "float";
      attribute.length = 2;
      pos.clear();
      pos.push_back(object_list_msg->normalx[obId]);
      pos.push_back(object_list_msg->normaly[obId]);
      transforFloattoInt8(pos, attribute.data, attribute.length);
      nodeIns.attributes.push_back(attribute);

      semanticMap.nodes.insert(std::make_pair(object_list_msg->id[obId], nodeIns));
      if(!objectTypeList.count(object_list_msg->classification[obId]))
         objectTypeList.insert(object_list_msg->classification[obId]);
      if(object_list_msg->id[obId] > maxId)
         maxId = object_list_msg->id[obId];

    }
    //RCLCPP_INFO(node_->get_logger(), "maxId object is %d", maxId);
    extractShelf(object_list_msg->header.stamp);
    extractItemArea();
    if(isCounterFound)
        semanticMap.nodes.insert(counterNode);

    //client request add

    if(!client->wait_for_service(std::chrono::seconds(10)))
    {
        RCLCPP_ERROR(node_->get_logger(), "Service not available now");
        return;
    }
    //update
    auto request = std::make_shared<map_service_interface::srv::MapUpdateService::Request>();
    request->operation = 3;
    for(auto it = semanticMap.nodes.begin(); it != semanticMap.nodes.end(); ++it)
    {
       request->nodes.nodeid.push_back(it->first);
       request->nodes.layer.push_back(it->second.layer);
       request->nodes.label.push_back(it->second.label);
       map_service_interface::msg::Attributes attributes;
       for(auto it1 = it->second.attributes.begin(); it1 !=it->second.attributes.end(); ++it1)
       {
          attributes.description.push_back(it1->description);
          attributes.type.push_back(it1->type);
          attributes.length.push_back(it1->length);
          map_service_interface::msg::AttributeData dataint8;
          for(auto id = 0; id < it1->data.size(); ++id)
          {
             dataint8.dataint8.push_back(it1->data[id]);
          }
          attributes.data.push_back(dataint8);
       }
       request->nodes.attributes.push_back(attributes);
    }
    auto result_future = client->async_send_request(request);

    request->operation = 4;

    request->nodes.nodeid.clear();
    request->nodes.label.clear();
    request->nodes.layer.clear();
    request->nodes.attributes.clear();

    for(auto it = semanticMap.edges.begin(); it != semanticMap.edges.end(); ++it)
    {
        for(auto it1 = it->second.begin(); it1 != it->second.end(); ++it1)
        {
            request->edges.start.push_back(it->first);
            request->edges.end.push_back(it1->first);
            map_service_interface::msg::Attributes attributes;
            for(auto it2 = it1->second.attributes.begin(); it2 !=it1->second.attributes.end(); ++it2)
            {
                attributes.description.push_back(it2->description);
                attributes.type.push_back(it2->type);
                attributes.length.push_back(it2->length);
                map_service_interface::msg::AttributeData dataint8;
                for(auto id = 0; id < it2->data.size(); ++id)
                {
                    dataint8.dataint8.push_back(it2->data[id]);
                }
                attributes.data.push_back(dataint8);
            }
            request->edges.attributes.push_back(attributes);
        }

    }

    result_future = client->async_send_request(request);

    request->operation = 2;
    result_future = client->async_send_request(request);
    //update
}














