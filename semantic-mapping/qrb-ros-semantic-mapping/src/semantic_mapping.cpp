//Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear

#include "semantic_mapping/semantic_mapping.hpp"

using nlohmann::json;

SemanticMappingNode::SemanticMappingNode(const std::shared_ptr<rclcpp::Node>& node) : node_(node),tf_buffer_(node_->get_clock())
{
    isWorking = false;
    clickTimes = 0;
    constexpr int kQueueSize = 120;
    colorId = 0;
    //message sync for depth image, color image and detection
    color_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(node_.get(), "/arm_camera/color/image_raw", my_qos);
    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(node_.get(), "/arm_camera/depth/image_raw", my_qos);
    detection_sub_ = std::make_shared<message_filters::Subscriber<manipulator_interfaces::msg::Detection>>(node_.get(), "/yolo/yolo_result", my_qos);
    detection_sync_policy_ = std::make_shared<message_filters::Synchronizer<detectionSyncPolicy>>(detectionSyncPolicy(kQueueSize),
    *color_sub_, *depth_sub_, *detection_sub_);
    pose_counter_sub_ = node_->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/initialpose", 10,
        std::bind(&SemanticMappingNode::poseCounterCallback, this, std::placeholders::_1));
    pose_2D_nav_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>("/goal_pose", 10,
        std::bind(&SemanticMappingNode::navGoalCallback, this, std::placeholders::_1));
    // Register callback for the synchronizer
    detection_sync_policy_->registerCallback(&SemanticMappingNode::detectionCallback, this);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);
    marker_publisher = node_->create_publisher<visualization_msgs::msg::MarkerArray>("/marker_array_topic", 10);
    object_list_publisher = node_->create_publisher<hierarchical_msgs::msg::ObjectList>("/object_list", 10);
    config_path = node_->declare_parameter<std::string>("config_path", "");
    RCLCPP_INFO(node_->get_logger(), "config path %s", config_path.c_str());
    if(!readConfigFile(config_path))
        RCLCPP_INFO(node_->get_logger(), "Read config file failed");
    else
    {
      semantic_mapper = rv_sm::CreateSemanticMapping(configPara);
      semantic_mapper->initialize(intrinsic);
    }
}


void SemanticMappingNode::poseCounterCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr pose_counter_msg)
{
   float x = pose_counter_msg->pose.pose.position.x;
   float y = pose_counter_msg->pose.pose.position.y;
   counterPose.x = x;
   counterPose.y = y;
   semantic_mapper->addCounter(counterPose);
   RCLCPP_INFO(node_->get_logger(), "Add counter position is x: %f, y: %f",x ,y);
}


void SemanticMappingNode::navGoalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr goal_msg)
{
  workingMutex.lock();
  ++clickTimes;
  if(isWorking)
    isWorking = false;
  else if(clickTimes % 3 == 0)
  {
     isWorking = true;
  }

  workingMutex.unlock();
  RCLCPP_INFO(node_->get_logger(), "working is %d", isWorking);
}


SemanticMappingNode::~SemanticMappingNode()
{
   if(saveMapPath.c_str() != "")
   {
      if(semantic_mapper->saveMap(saveMapPath))
      {
        RCLCPP_INFO(node_->get_logger(), "Map saved");
      }
   }
}



bool SemanticMappingNode::readConfigFile(std::string configPath)
{
    cv::FileStorage fSettings(configPath, cv::FileStorage::READ);
    if(!fSettings.isOpened())
    {
      RCLCPP_INFO(node_->get_logger(), "Failed to open the config file!");
      return false;
    }

    float64_t maxIdPre = static_cast<float64_t>(fSettings["maxId"]);
    configPara.maxId = maxIdPre;
    configPara.thresAddObj = static_cast<float>(fSettings["thresAddObj"]);
    configPara.depthBoxScale = static_cast<float>(fSettings["depthBoxScale"]);
    configPara.depthTruncationThre = static_cast<float>(fSettings["depthTruncationThre"]);
    configPara.roiBoxMinThre = static_cast<float>(fSettings["roiBoxMinThre"]);
    configPara.minPixelNumForRoi = static_cast<float>(fSettings["minPixelNumForRoi"]);
    float64_t minObNumPre = static_cast<float64_t>(fSettings["minObservationNum"]);
    configPara.minObservationNum = minObNumPre;
    configPara.widthMinScaleValid = static_cast<float>(fSettings["widthMinScaleValid"]);
    configPara.heightMinScaleValid = static_cast<float>(fSettings["heightMinScaleValid"]);
    configPara.widthMaxScaleValid = static_cast<float>(fSettings["widthMaxScaleValid"]);
    configPara.heightMaxScaleValid = static_cast<float>(fSettings["heightMaxScaleValid"]);
    configPara.areaMinValidScale = static_cast<float>(fSettings["areaMinValidScale"]);
    configPara.ignoreMinHeight = static_cast<float>(fSettings["ignoreMinHeight"]);
    configPara.ignoreMaxHeight = static_cast<float>(fSettings["ignoreMaxHeight"]);
    configPara.depthTruncationThreSmall = static_cast<float>(fSettings["depthTruncationThreSmall"]);

    saveMapPath = static_cast<std::string>(fSettings["save_map_path"]);
    intrinsic.focalLength[0] = static_cast<float>(fSettings["camera_fx"]);
    intrinsic.focalLength[1] = static_cast<float>(fSettings["camera_fy"]);
    intrinsic.principalPoint[0] = static_cast<float>(fSettings["camera_cx"]);
    intrinsic.principalPoint[1] = static_cast<float>(fSettings["camera_cy"]);

    world_frame = static_cast<std::string>(fSettings["world_frame"]);
    camera_frame = static_cast<std::string>(fSettings["camera_frame"]);
    show_flag = static_cast<float>(fSettings["show_flag"]);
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
        objectColor.push_back(rgba);
    }

    fSettings.release();
    return true;
}


bool SemanticMappingNode::transforInt8toFloat(std::vector<int8_t> int8Data, std::vector<float> & floatData, uint16_t length)
{
    if(floatData.size() != 0)
        floatData.clear();
    if(int8Data.size() == 0 || (int8Data.size() % sizeof(float) != 0))
        return false;
    floatData.resize(int8Data.size() / sizeof(float));
    memcpy(floatData.data(), int8Data.data(), int8Data.size());
    return true;
}


void SemanticMappingNode::detectionCallback(const sensor_msgs::msg::Image::SharedPtr rgb_msg, const sensor_msgs::msg::Image::SharedPtr depth_msg,
                                            const manipulator_interfaces::msg::Detection detection_msg)
{
    // workingMutex.lock();
    // if(!isWorking)
    // {
    //     workingMutex.unlock();
    //     return;
    // }
    // workingMutex.unlock();
    double dur;
    clock_t start,end;
    start = clock();
    RCLCPP_INFO(node_->get_logger(), "go into call back function");
    std_msgs::msg::Header color_header = rgb_msg->header;
    cv_bridge::CvImagePtr color_ptr_ = cv_bridge::toCvCopy(rgb_msg, sensor_msgs::image_encodings::BGR8);
    cv_bridge::CvImagePtr depth_ptr_ = cv_bridge::toCvCopy(depth_msg, sensor_msgs::image_encodings::TYPE_16UC1);
    cv::Mat color = color_ptr_->image.clone();
    cv::Mat depth = depth_ptr_->image.clone();
    depth.convertTo(depth, CV_32F, 0.001);

    manipulator_interfaces::msg::Detection det_res = detection_msg;
    std::vector<std::string> objectNames;
    objectNames.reserve(det_res.classification.size());
    int  *roiPtr = new int[4 * det_res.classification.size()];
    for(int roiid = 0;roiid < det_res.classification.size(); roiid++)
    {
      roiPtr[4 * roiid] = det_res.x1[roiid];
      roiPtr[4 * roiid + 1] = det_res.y1[roiid];
      roiPtr[4 * roiid + 2] = det_res.x2[roiid] - det_res.x1[roiid] + 1;
      roiPtr[4 * roiid + 3] = det_res.y2[roiid] - det_res.y1[roiid] + 1;
      objectNames.push_back(det_res.classification[roiid]);
    }

    if(objectNames.size() == 0)
    {
      RCLCPP_INFO(node_->get_logger(), "Object list is NULL!");
      return;
    }

    geometry_msgs::msg::TransformStamped tf_transform;
    rclcpp::Time time_to_lookup = color_header.stamp;
    try {
        tf_transform = tf_buffer_.lookupTransform(world_frame, camera_frame, time_to_lookup, rclcpp::Duration(1,0));
    } catch (tf2::TransformException& ex) {
        RCLCPP_INFO(node_->get_logger(), "Do not find corresponding tf!");
        return;
    }

    cv::Mat pose = cv::Mat::zeros(4,4,CV_32FC1);
    pose.at<float>(0,3) = tf_transform.transform.translation.x;
    pose.at<float>(1,3) = tf_transform.transform.translation.y;
    pose.at<float>(2,3) = tf_transform.transform.translation.z;
    float x = tf_transform.transform.rotation.x;
    float y = tf_transform.transform.rotation.y;
    float z = tf_transform.transform.rotation.z;
    float w = tf_transform.transform.rotation.w;
    //quaternion transfor to rotation matrix
    float r00 = 1 - 2*y*y - 2*z*z;
    float r01 = 2*x*y -2*w*z;
    float r02 = 2*x*z + 2*w*y;
    float r10 = 2*x*y +2*w*z;
    float r11 = 1-2*x*x -2*z*z;
    float r12 = 2*y*z -2*w*x;
    float r20 = 2*x*z - 2*w*y;
    float r21 = 2*y*z + 2*w*x;
    float r22 = 1-2*x*x-2*y*y;
    pose.at<float>(0,0) = r00;
    pose.at<float>(0,1) = r01;
    pose.at<float>(0,2) = r02;
    pose.at<float>(1,0) = r10;
    pose.at<float>(1,1) = r11;
    pose.at<float>(1,2) = r12;
    pose.at<float>(2,0) = r20;
    pose.at<float>(2,1) = r21;
    pose.at<float>(2,2) = r22;
    pose.at<float>(3,3) = 1.0;

    semantic_mapper->integrateFrame((float*)pose.data, roiPtr, objectNames, color.data, (float*)depth.data, color.cols, color.rows);
    RCLCPP_INFO(node_->get_logger(), "Integrated frame!");

    //publish object list topic
    std::unordered_map<NodeId, Node> nodes_ = semantic_mapper->getMapNodes();
    hierarchical_msgs::msg::ObjectList object_list;
    for(auto i = nodes_.begin();i != nodes_.end();++i)
    {
      object_list.header.frame_id = "map";
      object_list.header.stamp = time_to_lookup;
      object_list.classification.push_back(i->second.label);
      object_list.id.push_back(i->first);
      for(auto attriIt = i->second.attributes.begin(); attriIt != i->second.attributes.end(); ++attriIt)
      {
        if(i->second.label == "counter")
        {
          object_list.normalx.push_back(0.0);
          object_list.normaly.push_back(0.0);
        }

        if(attriIt->description == "translation")
        {
          std::vector<float> dataPre;
          transforInt8toFloat(attriIt->data, dataPre, attriIt->length);
          object_list.x.push_back(dataPre[0]);
          object_list.y.push_back(dataPre[1]);
          object_list.z.push_back(dataPre[2]);
        }
        else if(attriIt->description == "normal")
        {
          std::vector<float> dataPre;
          transforInt8toFloat(attriIt->data, dataPre, attriIt->length);
          object_list.normalx.push_back(dataPre[0]);
          object_list.normaly.push_back(dataPre[1]);
        }
      }
    }
    object_list_publisher->publish(object_list);


    if(show_flag)
    {
        size_t colorNum = objectColor.size();
        visualization_msgs::msg::MarkerArray marker_array;
        size_t id = 0;
        for(auto i = nodes_.begin();i != nodes_.end();++i)
        {
          for(auto attriIt = i->second.attributes.begin(); attriIt != i->second.attributes.end(); ++attriIt)
          {
            if(attriIt->description != "translation")
              continue;
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "map";
            marker.header.stamp = node_->now();
            marker.ns = "basic_shapes";
            marker.id = id;
            id++;
            marker.type = visualization_msgs::msg::Marker::CUBE;
            marker.action = visualization_msgs::msg::Marker::ADD;
            std::vector<float> dataPre;
            transforInt8toFloat(attriIt->data, dataPre, attriIt->length);
            marker.pose.position.x = dataPre[0];
            marker.pose.position.y = dataPre[1];
            marker.pose.position.z = dataPre[2];
            marker.scale.x = 0.1;
            marker.scale.y = 0.1;
            marker.scale.z = 0.1;
            if(i->second.label == "counter")
            {
                marker.scale.x = 0.5;
                marker.scale.y = 0.5;
                marker.scale.z = 0.2;
            }

            if(colorIdCorre.count(i->second.label))
            {
              marker.color.r = objectColor[colorIdCorre[i->second.label]][0];
              marker.color.g = objectColor[colorIdCorre[i->second.label]][1];
              marker.color.b = objectColor[colorIdCorre[i->second.label]][2];
              marker.color.a = objectColor[colorIdCorre[i->second.label]][3];
            }
            else
            {
              if(colorId == colorNum)
              {
                colorId = 0;
              }
              colorIdCorre.insert(std::make_pair(i->second.label, colorId));
              ++colorId;

              marker.color.r = objectColor[colorIdCorre[i->second.label]][0];
              marker.color.g = objectColor[colorIdCorre[i->second.label]][1];
              marker.color.b = objectColor[colorIdCorre[i->second.label]][2];
              marker.color.a = objectColor[colorIdCorre[i->second.label]][3];
            }

            marker_array.markers.push_back(marker);
            if(i->second.label == "counter")
            {
                marker.scale.x = 0.5;
                marker.scale.y = 0.5;
                marker.scale.z = 0.2;
                //add text for each shelf
                marker.header.frame_id = "map";
                marker.header.stamp = node_->now();
                marker.ns = "text";
                marker.id = 100000;
                marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
                marker.action = visualization_msgs::msg::Marker::ADD;
                marker.pose.position.z += 0.4;
                marker.pose.orientation.x = 0.0;
                marker.pose.orientation.y = 0.0;
                marker.pose.orientation.z = 0.0;
                marker.pose.orientation.w = 1.0;

                std::string text = "counter";
                marker.text = text.c_str();
                marker.frame_locked = true;
                marker_array.markers.push_back(marker);
            }

          }
      }

          marker_publisher->publish(marker_array);
      }
    delete [] roiPtr;
}












