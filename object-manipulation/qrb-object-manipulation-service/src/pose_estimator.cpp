// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "object_manipulation_service/pose_estimator.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <iostream>

namespace enc = sensor_msgs::image_encodings;
using namespace std::placeholders;

PoseEstimator::PoseEstimator(const std::shared_ptr<rclcpp::Node>& node) : node_(node), pose_estimation_flag_(false), dbg_motion(false), tf_buffer_(node_->get_clock())
{
    grasp_pose_estimator = rv_gpe::CreateGraspPoseEstimation();
    color_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(node_.get(), "/arm_camera/color/image_raw", my_qos);
    depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(node_.get(), "/arm_camera/depth/image_raw", my_qos);
    detection_sub_ = std::make_shared<message_filters::Subscriber<manipulator_interfaces::msg::Detection>>(node_.get(), "/yolo/yolo_result", my_qos);
    sync_ = std::make_shared<message_filters::Synchronizer<MySyncPolicy>>(MySyncPolicy(20), *color_sub_, *depth_sub_, *detection_sub_);
    camera_info_sub_ = node_->create_subscription<sensor_msgs::msg::CameraInfo>(
        "/arm_camera/color/camera_info", 10, std::bind(&PoseEstimator::cameraInfoCallback, this, std::placeholders::_1));
    // Register callback for the synchronizer
    sync_->registerCallback(&PoseEstimator::receiveNewData, this);
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);
    // res_pub = node_->create_publisher<sensor_msgs::msg::Image>("/yolo/labeled_color_image", rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(my_qos)));
	stop_proc = false;
	image_updated = false;
	pose_esti_thread = std::make_shared<std::thread>(
    std::mem_fn(&PoseEstimator::pose_estimation_proc), this);
    std::cout << "begin to load product list" << std::endl;
    std::string package_share_directory = ament_index_cpp::get_package_share_directory("object_manipulation_service");
    dbg_dir_path_ = package_share_directory + "/log/";
    std::string items_path = package_share_directory + "/config/product.yaml";
    std::cout << items_path << std::endl;
    products.loadYaml(items_path);
    RCLCPP_INFO(node_->get_logger(), "product list loaded!");
    RCLCPP_INFO(node_->get_logger(), "PoseEstimator inited");
}

PoseEstimator::~PoseEstimator()
{
	stop_proc = true;
	{
		std::lock_guard<std::mutex> lk(mut);
		image_updated = true;
		data_cond.notify_all();
	}
	pose_esti_thread->join();	
}

void PoseEstimator::startPoseEstimation()
{
    pose_estimation_flag_ = true;
}

void PoseEstimator::endPoseEstimation()
{
    bottles.clear();
    pose_estimation_flag_ = false;
}

void PoseEstimator::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg) 
{
    // rvCameraIntrinsic intrinsic;
    intrinsic.principalPoint[0] = msg->k[2];
    intrinsic.principalPoint[1] = msg->k[5];
    intrinsic.focalLength[0] = msg->k[0];
    intrinsic.focalLength[1] = msg->k[4];
    grasp_pose_estimator->setIntrinsic(&intrinsic);
    RCLCPP_INFO(node_->get_logger(), "Intrinsic settled");
    camera_info_received_ = true;
    camera_info_sub_.reset();
}

void PoseEstimator::setApproximateOrientation(tf2::Quaternion perpendicularOrientation)
{
    approximateOrientation.x = perpendicularOrientation.getX();
    approximateOrientation.y = perpendicularOrientation.getY();
    approximateOrientation.z = perpendicularOrientation.getZ();
    approximateOrientation.w = perpendicularOrientation.getW();
}

void PoseEstimator::setDbgMotion(bool dbg_flag)
{
    if(dbg_flag)
    {
        dbg_motion = true;
    }
    else
    {
        dbg_motion = false;
    }
}

void PoseEstimator::clearBottles()
{
    bottles.clear();
}

geometry_msgs::msg::Pose PoseEstimator::generateNewPose_xyz(geometry_msgs::msg::Pose goal, double x, double y, double z)
{
    geometry_msgs::msg::Pose result;
    tf2::Transform delta_pose;
    delta_pose.setOrigin(tf2::Vector3(x, y, z));
    delta_pose.setRotation(tf2::Quaternion(0, 0, 0, 1));

    tf2::Transform target_pose;
    target_pose.setOrigin(tf2::Vector3(goal.position.x, goal.position.y, goal.position.z));
    target_pose.setRotation(tf2::Quaternion(goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w));

    tf2::Transform result_pose;
    result_pose = target_pose * delta_pose;

    result.position.x = result_pose.getOrigin().getX();
    result.position.y = result_pose.getOrigin().getY();
    result.position.z = result_pose.getOrigin().getZ();
    result.orientation.x = result_pose.getRotation().getX();
    result.orientation.y = result_pose.getRotation().getY();
    result.orientation.z = result_pose.getRotation().getZ();
    result.orientation.w = result_pose.getRotation().getW();

    return result;
}

rv_gpe::Shape PoseEstimator::convertTypeToShape(std::string classification)
{
    rv_prod::ProductItem item;
    rv_gpe::Shape result;
    if(products.getItem(classification, item))
    {
        if(item.shape == rv_prod::CYLINDER)
        {
            result.type = rv_gpe::Type::BOTTLE;
            result.height = item.height;
            result.radius = item.diameter/2;
        }
        else if(item.shape == rv_prod::CUBE)
        {
            result.type = rv_gpe::Type::BOX;
            result.width = item.width;
            result.length = item.length;
            result.height = item.height;
        }
    }
    return result;
}

/// @brief save raw data
/// @param color_img color_image
/// @param depth_img depth_image
/// @param detection_res yolo detection result
void PoseEstimator::receiveNewData(const sensor_msgs::msg::Image::SharedPtr color_img,
                  const sensor_msgs::msg::Image::SharedPtr depth_img,
                  const manipulator_interfaces::msg::Detection detection_res)
{
    if(pose_estimation_flag_)
    {
		{
			std::lock_guard<std::mutex> lk(mut);
			
			cv_bridge::CvImagePtr color_ptr_ = cv_bridge::toCvCopy(color_img, enc::BGR8);
			cv_bridge::CvImagePtr depth_ptr_ = cv_bridge::toCvCopy(depth_img, enc::TYPE_16UC1);
            color_image = color_ptr_->image.clone();
            depth_image = depth_ptr_->image.clone();
            det_res = detection_res;
            colorimg_header = color_img->header;
            depthimg_header = depth_img->header;
			image_updated = true;
			data_cond.notify_all();
		}
        RCLCPP_INFO(node_->get_logger(), "receive new data for robot arm: color image time stamp is %f", colorimg_header.stamp.sec+colorimg_header.stamp.nanosec/1e9);
        RCLCPP_INFO(node_->get_logger(), "receive new data for robot arm: depth image time stamp is %f", depth_img->header.stamp.sec+ depth_img->header.stamp.nanosec/1e9);
        // auto& stamp = color_header.stamp;
        // std::stringstream ss;
        // ss<< stamp.sec << "." << std::setw(9) << std::setfill('0') << stamp.nanosec;
        
        // cv::imwrite(dbg_dir_path_ + "/color/" + ss.str() + ".png", color);
        // cv::imwrite(dbg_dir_path_ + "/depth/" + ss.str() + ".png", depth);
    }
}

void PoseEstimator::estimateOnePoint(cv::Mat color, cv::Mat depth, rv_gpe::BBox2D bbox2d, rvPose6DQT tfCameraToArm, geometry_msgs::msg::Pose & graspPose)
{    
    depth.convertTo(depth, CV_32F, 0.001);
    if(dbg_motion)
    {
        double min;
        double max;
        cv::Mat depth_save = depth.clone();
        cv::minMaxIdx(depth_save, &min, &max);
        RCLCPP_INFO(node_->get_logger(), "min is %f, max is %f", min, max);
        RCLCPP_INFO(node_->get_logger(), "(155, 213) depth %f", depth.at<float>(213, 155));
        double scale = 255. / (max - min);
        depth_save.convertTo(depth_save, CV_8UC1, scale, -min * scale);
        cv::Mat colorsMap;
        cv::applyColorMap(depth_save, colorsMap, cv::COLORMAP_JET);
        cv::imwrite(dbg_dir_path_ + "depth_save_behind.png", colorsMap);
    }
    cv::Mat colorIntrinsic;
    cv::Mat pose;
    pose = cv::Mat::zeros(4,4,CV_32FC1);
    colorIntrinsic = cv::Mat::zeros(3,3,CV_32FC1);
    colorIntrinsic.at<float>(0,0) = intrinsic.focalLength[0];
    colorIntrinsic.at<float>(1,1) = intrinsic.focalLength[1];
    colorIntrinsic.at<float>(0,2) = intrinsic.principalPoint[0];
    colorIntrinsic.at<float>(1,2) = intrinsic.principalPoint[1];
    colorIntrinsic.at<float>(2,2) = 1.0;
    pose.at<float>(0,3) = tfCameraToArm.robotPos.x;
    pose.at<float>(1,3) = tfCameraToArm.robotPos.y;
    pose.at<float>(2,3) = tfCameraToArm.robotPos.z;
    float x = tfCameraToArm.rx;
    float y = tfCameraToArm.ry;
    float z = tfCameraToArm.rz;
    float w = tfCameraToArm.rw;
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

    int col = (bbox2d.x1 + bbox2d.x2) / 2;
    int row = (bbox2d.y1 + bbox2d.y2) / 2;
    float voxel_depth;
    if(depth.at<float>(row, col) == 0)
    {
        voxel_depth = depth.at<float>(row+1, col+1);
        RCLCPP_INFO(node_->get_logger(), "centor point x is %d, y is %d", col+1, row+1);
    }
    else
    {
        voxel_depth = depth.at<float>(row, col);
        RCLCPP_INFO(node_->get_logger(), "centor point x is %d, y is %d", col, row);
    }
    float inv_fx = 1.0f / colorIntrinsic.at<float>(0, 0);
    float inv_fy = 1.0f / colorIntrinsic.at<float>(1, 1);
    float ox = colorIntrinsic.at<float>(0, 2);
    float oy = colorIntrinsic.at<float>(1, 2);
    float y_invz = (row - oy) * inv_fy;
    float x_invz = (col - ox) * inv_fx;
    //transfer
    float x_arm = pose.at<float>(0,0) * x_invz * voxel_depth + pose.at<float>(0,1) * y_invz * voxel_depth + pose.at<float>(0,2) * voxel_depth + pose.at<float>(0,3);
    float y_arm = pose.at<float>(1,0) * x_invz * voxel_depth + pose.at<float>(1,1) * y_invz * voxel_depth + pose.at<float>(1,2) * voxel_depth + pose.at<float>(1,3);
    float z_arm = pose.at<float>(2,0) * x_invz * voxel_depth + pose.at<float>(2,1) * y_invz * voxel_depth + pose.at<float>(2,2) * voxel_depth + pose.at<float>(2,3);
    auto theta = atan2(y_arm, x_arm);
    RCLCPP_INFO(node_->get_logger(), "caculate x_arm: pose.at<float>(0,0) is %f, pose.at<float>(0,1) is %f, pose.at<float>(0,2) is %f, pose.at<float>(0,3) is %f, x_invz is %f, y_invz is %f, voxel_depth is %f", pose.at<float>(0,0), pose.at<float>(0,1), pose.at<float>(0,2), pose.at<float>(0,3), x_invz, y_invz, voxel_depth);
    tf2::Quaternion q;
    q.setRPY(0, 0, theta);
    graspPose.position.x = x_arm;
    graspPose.position.y = y_arm;
    graspPose.position.z = z_arm;
    graspPose.orientation.x = q.getX();
    graspPose.orientation.y = q.getY();
    graspPose.orientation.z = q.getZ();
    graspPose.orientation.w = q.getW();
}


bool PoseEstimator::atEdgeOfImage(int x1, int y1, int x2, int y2)
{
    if(x1 <= 10 || y1 <= 10 || x2 >= 630 || y2 >= 470)
        return true;
    else
        return false;
}

/// @brief calculate grasp pose in arm_base_link
void PoseEstimator::poseEstimation(cv::Mat color, cv::Mat depth, std_msgs::msg::Header color_header, std_msgs::msg::Header depth_header, manipulator_interfaces::msg::Detection det_res)
{
    RCLCPP_INFO(node_->get_logger(), "process data for robot arm: time stamp is %d.%d", color_header.stamp.sec, color_header.stamp.nanosec);
    // cv::Mat color_test = cv::imread("/data/workspace/dbg_dir/pose_estimation/color.png");
    // cv::Mat depth_test = cv::imread("/data/workspace/dbg_dir/pose_estimation/depth.png", -1);
    
    if(dbg_motion)
    {
        // double min;
        // double max;
        // cv::minMaxIdx(depth_test, &min, &max);
        // RCLCPP_INFO(node_->get_logger(), "min is %f, max is %f", min, max);
        auto& stamp = color_header.stamp;
        std::stringstream ss;
        ss<< stamp.sec << "." << std::setw(9) << std::setfill('0') << stamp.nanosec;
        cv::Mat color_c = color.clone();
        for(size_t textId = 0; textId < det_res.classification.size(); ++textId)
        {
            cv::putText(color_c, det_res.classification[textId].c_str(), cv::Point(det_res.x1[textId], det_res.y1[textId]), cv::FONT_HERSHEY_COMPLEX, 1, (128,128,128), 2);
            cv::rectangle(color_c, cv::Point(det_res.x1[textId], det_res.y1[textId]), cv::Point(det_res.x2[textId], det_res.y2[textId]),
                (0,0,255), 2);
        }
        cv::imwrite(dbg_dir_path_ + "/color/" + ss.str() + "_yolo.png", color_c);
        // cv::imwrite(dbg_dir_path_ + "/depth/" + ss.str() + ".png", depth);
        // double min;
        // double max;
        // cv::Mat depth_save = depth_test.clone();
        // cv::minMaxIdx(depth_save, &min, &max);

        // double scale = 255. / (max - min);
        // depth_save.convertTo(depth_save, CV_8UC1, scale, -min * scale);
        // cv::Mat colorsMap;
        // cv::applyColorMap(depth_save, colorsMap, cv::COLORMAP_JET);
        cv::imwrite(dbg_dir_path_ + "/color/" + ss.str() + ".png", color);
        cv::imwrite(dbg_dir_path_ + "/depth/" + ss.str() + ".png", depth);
        // cv::imwrite(dbg_dir_path_ + "depth_save.png", colorsMap);
    }
    cv::Mat pose = cv::Mat::zeros(4,4,CV_32FC1);
    cv::Mat intrinsic = cv::Mat::zeros(3,3,CV_32FC1);
    std::vector<rv_gpe::BBox2D> bboxes2d;
    bboxes2d.reserve(det_res.classification.size());

    for(int bboxid = 0;bboxid < det_res.classification.size(); bboxid++)
    {   
        if(!atEdgeOfImage(det_res.x1[bboxid], det_res.y1[bboxid], det_res.x2[bboxid], det_res.y2[bboxid]))
        {
            rv_gpe::BBox2D bbox2d;
            bbox2d.x1 = det_res.x1[bboxid];
            bbox2d.y1 = det_res.y1[bboxid];
            bbox2d.x2 = det_res.x2[bboxid];
            bbox2d.y2 = det_res.y2[bboxid];
            bbox2d.confidence = det_res.confidence[bboxid];
            bbox2d.classification = det_res.classification[bboxid];
            bboxes2d.push_back(bbox2d);
            RCLCPP_INFO(node_->get_logger(), "bbox2d x1 is %d, y1 is %d, x2 is %d, y2 is %d", bbox2d.x1, bbox2d.y1, bbox2d.x2, bbox2d.y2);
        }
    }

    if(bboxes2d.size() == 0)
        return;

    // bboxes2d.reserve(3);
    // rv_gpe::BBox2D bbox2d;
    // bbox2d.x1 = 70;
    // bbox2d.y1 = 147;
    // bbox2d.x2 = 126;
    // bbox2d.y2 = 246;
    // bbox2d.confidence = 0.8;
    // bbox2d.classification = "box";
    // bboxes2d.push_back(bbox2d);
    // bbox2d.x1 = 282;
    // bbox2d.y1 = 146;
    // bbox2d.x2 = 320;
    // bbox2d.y2 = 242;
    // bbox2d.confidence = 0.8;
    // bbox2d.classification = "box";
    // bboxes2d.push_back(bbox2d);
    // bbox2d.x1 = 485;
    // bbox2d.y1 = 144;
    // bbox2d.x2 = 535;
    // bbox2d.y2 = 240;
    // bbox2d.confidence = 0.8;
    // bbox2d.classification = "box";
    // bboxes2d.push_back(bbox2d);
    std::string from_frame = "arm_base_link";
    std::string world_frame_ = "fixed_arm_camera_link";
    geometry_msgs::msg::TransformStamped tf_transform;
    rclcpp::Time time_to_lookup = depth_header.stamp; // Use the current time or your desired time

    try {
        tf_transform = tf_buffer_.lookupTransform(from_frame, world_frame_, time_to_lookup, rclcpp::Duration(1,0));
    } catch (tf2::TransformException& ex) {
        RCLCPP_INFO(node_->get_logger(), "Cannot lookup transform!!!!!!");
        return;
    }
    rvPose6DQT tfCameraToArm;
    tfCameraToArm.robotPos.x = tf_transform.transform.translation.x;
    tfCameraToArm.robotPos.y = tf_transform.transform.translation.y;
    tfCameraToArm.robotPos.z = tf_transform.transform.translation.z;
    tfCameraToArm.rx = tf_transform.transform.rotation.x;
    tfCameraToArm.ry = tf_transform.transform.rotation.y;
    tfCameraToArm.rz = tf_transform.transform.rotation.z;
    tfCameraToArm.rw = tf_transform.transform.rotation.w;
    // tfCameraToArm.robotPos.x = 0.012148;
    // tfCameraToArm.robotPos.y = -0.099981;
    // tfCameraToArm.robotPos.z = 0.493539;
    // tfCameraToArm.rx = 0.002870;
    // tfCameraToArm.ry = 0.738695;
    // tfCameraToArm.rz = -0.673950;
    // tfCameraToArm.rw = 0.010574;
    // tf2::Transform theta_pose;
    // theta_pose.setOrigin(tf2::Vector3(0.0, 0.0, 0.0));
    // theta_pose.setRotation(tf2::Quaternion(0, -0.0087265, 0, 0.9999619));
    // tf2::Transform origin_pose;
    // origin_pose.setOrigin(tf2::Vector3(0.015443, -0.080342, 0.499298));
    // origin_pose.setRotation(tf2::Quaternion(0.020590, 0.745315, -0.666394, -0.000551));
    // tf2::Transform result_pose;
    // result_pose = origin_pose * theta_pose;
    // tfCameraToArm.robotPos.x = result_pose.getOrigin().getX();
    // tfCameraToArm.robotPos.y = result_pose.getOrigin().getY();
    // tfCameraToArm.robotPos.z = result_pose.getOrigin().getZ();
    // tfCameraToArm.rx = result_pose.getRotation().getX();
    // tfCameraToArm.ry = result_pose.getRotation().getY();
    // tfCameraToArm.rz = result_pose.getRotation().getZ();
    // tfCameraToArm.rw = result_pose.getRotation().getW();
    RCLCPP_INFO(node_->get_logger(), "cameraTransformStamped transform x is %f", tfCameraToArm.robotPos.x);
    RCLCPP_INFO(node_->get_logger(), "cameraTransformStamped transform y is %f", tfCameraToArm.robotPos.y);
    RCLCPP_INFO(node_->get_logger(), "cameraTransformStamped transform z is %f", tfCameraToArm.robotPos.z);
    RCLCPP_INFO(node_->get_logger(), "cameraTransformStamped orientation x is %f", tfCameraToArm.rx);
    RCLCPP_INFO(node_->get_logger(), "cameraTransformStamped orientation y is %f", tfCameraToArm.ry);
    RCLCPP_INFO(node_->get_logger(), "cameraTransformStamped orientation z is %f", tfCameraToArm.rz);
    RCLCPP_INFO(node_->get_logger(), "cameraTransformStamped orientation w is %f", tfCameraToArm.rw);
	RCLCPP_INFO(node_->get_logger(), "approximateOrientation is w: %f, x: %f, y: %f, z: %f",
                approximateOrientation.w, approximateOrientation.x, approximateOrientation.y, approximateOrientation.z);
    std::vector<int> ids;
    std::unordered_set<int> usedIds;
    std::lock_guard<std::mutex> lk(bottles_mtx);

    if(bottles.size() == 0)
    {
        for(size_t i = 0; i< bboxes2d.size(); i++)
        {
            rv_gpe::Shape current_shape = convertTypeToShape(bboxes2d[i].classification);
            std::string labelT = "";
            ids.push_back(bottles.size());
            rvPose6DQT obj_pose;
            bool result = grasp_pose_estimator->estimateGraspPose(color, depth, bboxes2d[i], tfCameraToArm, current_shape, approximateOrientation, obj_pose);
            if (!result)
            {
                RCLCPP_INFO(node_->get_logger(), "grasp pose estimation failed!");
                continue;
            }
            geometry_msgs::msg::Pose object_pose;
            // estimateOnePoint(color_test, depth_test, bboxes2d[i], tfCameraToArm, object_pose);
            // estimateOnePoint(color, depth, bboxes2d[i], tfCameraToArm, object_pose);
            // rv_gpe::Shape box;
            // box.height = 0.2;
            // box.type = rv_gpe::Type::BOX;
            // bool result = grasp_pose_estimator->estimateGraspPose(color_test, depth_test, bboxes2d[i], tfCameraToArm, box, obj_pose);
            object_pose.position.x = obj_pose.robotPos.x;
            object_pose.position.y = obj_pose.robotPos.y;
            object_pose.position.z = obj_pose.robotPos.z;
            object_pose.orientation.x = obj_pose.rx;
            object_pose.orientation.y = obj_pose.ry;
            object_pose.orientation.z = obj_pose.rz;
            object_pose.orientation.w = obj_pose.rw;
            RCLCPP_INFO(node_->get_logger(), "estimated orientation is w: %f, x: %f, y: %f, z: %f",
                obj_pose.rw, obj_pose.rx, obj_pose.ry, obj_pose.rz);
            //currently use approximateOrientation
            object_pose.orientation.x = approximateOrientation.x;
            object_pose.orientation.y = approximateOrientation.y;
            object_pose.orientation.z = approximateOrientation.z;
            object_pose.orientation.w = approximateOrientation.w;

            if(current_shape.type == rv_gpe::Type::BOX)
            {
                object_pose = generateNewPose_xyz(object_pose, current_shape.length/2, 0.0, 0.0);
            }
            // else if(current_shape.type == rv_gpe::Type::BOTTLE)
            // {
            //     object_pose.orientation.x = approximateOrientation.x;
            //     object_pose.orientation.y = approximateOrientation.y;
            //     object_pose.orientation.z = approximateOrientation.z;
            //     object_pose.orientation.w = approximateOrientation.w;
            // }

            // struct Bottle bottle = {object_pose, det_res.x1[i], det_res.y1[i], det_res.x2[i], det_res.y2[i], det_res.confidence[i], det_res.classification[i], current_shape};
            struct Bottle bottle = {object_pose, bboxes2d[i].x1, bboxes2d[i].y1, bboxes2d[i].x2, bboxes2d[i].y2, bboxes2d[i].confidence, bboxes2d[i].classification, current_shape};
            bottles.insert(std::make_pair(bottles.size(), bottle));
            RCLCPP_INFO(node_->get_logger(), "WRITE: current bottle type is %s, pose x is %f, pose y is %f, pose z is %f, id is %d", bottle.classification.c_str(), object_pose.position.x, object_pose.position.y, object_pose.position.z, bottles.size()-1);                
        }
    }
    else
    {
        for(size_t i = 0; i< bboxes2d.size(); i++)
        {
            rv_gpe::Shape current_shape = convertTypeToShape(bboxes2d[i].classification);
            std::string labelT = "";
            rvPose6DQT obj_pose;
            bool result = grasp_pose_estimator->estimateGraspPose(color, depth, bboxes2d[i], tfCameraToArm, current_shape, approximateOrientation, obj_pose);
            if (!result)
            {
                RCLCPP_INFO(node_->get_logger(), "grasp pose estimation failed!");
                continue;
            }
            geometry_msgs::msg::Pose object_pose;
            // estimateOnePoint(color_test, depth_test, bboxes2d[i], tfCameraToArm, object_pose);
            // estimateOnePoint(color, depth, bboxes2d[i], tfCameraToArm, object_pose);
            // rv_gpe::Shape box;
            // box.height = 0.2;
            // box.type = rv_gpe::Type::BOX;
            // bool result = grasp_pose_estimator->estimateGraspPose(color_test, depth_test, bboxes2d[i], tfCameraToArm, box, obj_pose);
            object_pose.position.x = obj_pose.robotPos.x;
            object_pose.position.y = obj_pose.robotPos.y;
            object_pose.position.z = obj_pose.robotPos.z;
            object_pose.orientation.x = obj_pose.rx;
            object_pose.orientation.y = obj_pose.ry;
            object_pose.orientation.z = obj_pose.rz;
            object_pose.orientation.w = obj_pose.rw;
            RCLCPP_INFO(node_->get_logger(), "estimated orientation is w: %f, x: %f, y: %f, z: %f",
                obj_pose.rw, obj_pose.rx, obj_pose.ry, obj_pose.rz);

            //currently use approximateOrientation
            object_pose.orientation.x = approximateOrientation.x;
            object_pose.orientation.y = approximateOrientation.y;
            object_pose.orientation.z = approximateOrientation.z;
            object_pose.orientation.w = approximateOrientation.w;

            if(current_shape.type == rv_gpe::Type::BOX)
            {
                object_pose = generateNewPose_xyz(object_pose, current_shape.length/2, 0.0, 0.0);
            }
            // else if(current_shape.type == rv_gpe::Type::BOTTLE)
            // {
            //     object_pose.orientation.x = approximateOrientation.x;
            //     object_pose.orientation.y = approximateOrientation.y;
            //     object_pose.orientation.z = approximateOrientation.z;
            //     object_pose.orientation.w = approximateOrientation.w;
            // }
            float dismin = 10000;
            int idbest = -1;
            for(auto it = bottles.begin(); it != bottles.end(); ++it)
            {
                float dis = sqrt((it->second.pose.position.x - object_pose.position.x) * (it->second.pose.position.x - object_pose.position.x) + (it->second.pose.position.y - object_pose.position.y) * (it->second.pose.position.y - object_pose.position.y) + 
                    (it->second.pose.position.z - object_pose.position.z) * (it->second.pose.position.z - object_pose.position.z) );
                if( (dis < dismin) && (!usedIds.count(it->first)))
                {
                    dismin = dis;
                    idbest = it->first;
                }
            }
            if(dismin < 0.3)
            {
                // struct Bottle bottle = {object_pose, det_res.x1[i], det_res.y1[i], det_res.x2[i], det_res.y2[i], det_res.confidence[i], det_res.classification[i], current_shape};
                struct Bottle bottle = {object_pose, bboxes2d[i].x1, bboxes2d[i].y1, bboxes2d[i].x2, bboxes2d[i].y2, bboxes2d[i].confidence, bboxes2d[i].classification, current_shape};
                bottles[idbest] = bottle;
                ids.push_back(idbest);
                usedIds.insert(idbest);
                RCLCPP_INFO(node_->get_logger(), "WRITE: current bottle type is %s, pose x is %f, pose y is %f, pose z is %f, id is %d", bottle.classification.c_str(), object_pose.position.x, object_pose.position.y, object_pose.position.z, bottles.size()-1);
            }
            else
            {
                // struct Bottle bottle = {object_pose, det_res.x1[i], det_res.y1[i], det_res.x2[i], det_res.y2[i], det_res.confidence[i], det_res.classification[i], current_shape};
                struct Bottle bottle = {object_pose, bboxes2d[i].x1, bboxes2d[i].y1, bboxes2d[i].x2, bboxes2d[i].y2, bboxes2d[i].confidence, bboxes2d[i].classification, current_shape};
                bottles.insert(std::make_pair(bottles.size(), bottle));
                ids.push_back(bottles.size());
                RCLCPP_INFO(node_->get_logger(), "WRITE: current bottle type is %s, pose x is %f, pose y is %f, pose z is %f, id is %d", bottle.classification.c_str(), object_pose.position.x, object_pose.position.y, object_pose.position.z, bottles.size()-1);
            }
        }
    }
    if(dbg_motion)
    {
        auto& stamp = color_header.stamp;
        std::stringstream ss;
        ss<< stamp.sec << "." << std::setw(9) << std::setfill('0') << stamp.nanosec;
        // cv::Mat color_track = color_test.clone();
        cv::Mat color_track = color.clone();
        for(size_t textId = 0; textId < ids.size(); ++textId)
        {
            std::string id_tt = std::to_string(ids[textId]);
            cv::putText(color_track, id_tt.c_str(), cv::Point(bboxes2d[textId].x1, bboxes2d[textId].y1), cv::FONT_HERSHEY_COMPLEX, 1, (128,128,128), 2);
            cv::rectangle(color_track, cv::Point(bboxes2d[textId].x1, bboxes2d[textId].y1), cv::Point(bboxes2d[textId].x2, bboxes2d[textId].y2),
                (0,0,255), 2);
        }
        cv::imwrite(dbg_dir_path_ + "/color/" + ss.str() + "_track.png", color_track);
    }
}


void PoseEstimator::pose_estimation_proc()
{
    cv::Mat color;
    cv::Mat depth;
    std_msgs::msg::Header colorheader;
    std_msgs::msg::Header depthheader;
    manipulator_interfaces::msg::Detection detres;
	while(1)
	{
		if (stop_proc)
			break;
		{
		    std::unique_lock<std::mutex> lk(mut);
            data_cond.wait(lk, [this] {return image_updated; });
            //copy image here
            color = color_image.clone();
            depth = depth_image.clone();
            colorheader = colorimg_header;
            depthheader = depthimg_header;
            detres = det_res;
		    image_updated = false;
		}

		if (stop_proc)
			break;
		
		//process image and detection result here
        poseEstimation(color, depth, colorheader, depthheader, detres);

	}
}

