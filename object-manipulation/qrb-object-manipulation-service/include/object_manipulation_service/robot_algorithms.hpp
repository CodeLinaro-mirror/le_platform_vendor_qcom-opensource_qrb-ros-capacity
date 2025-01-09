<<<<<<< PATCH SET (a6f112 robotic-service: Fix moveit version problem for object manip)
<<<<<<< HEAD   (2c42ff Merge 7d9cf0c17ff898e9a95366b7162d1070bfea1a1a on remote bra)
=======
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef _ROBOT_ALOGIRHTM_HEARDER_
#define _ROBOT_ALOGIRHTM_HEARDER_

#include <memory>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <action_msgs/msg/goal_status_array.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mutex>
#include <condition_variable>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_eigen/tf2_eigen.h>
#include <std_msgs/msg/bool.hpp>
#include "object_manipulation_service/pose_estimator.hpp"
#include "rm_ros_interfaces/msg/gripperpick.hpp"
#include "rm_ros_interfaces/msg/gripperset.hpp"
#include "rm_ros_interfaces/msg/movel.hpp"
#include "manipulator_interfaces/action/manipulator.hpp"
// #include <pcl_conversions/pcl_conversions.h>
// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>
// #include <pcl/filters/statistical_outlier_removal.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fstream>
#include <std_srvs/srv/empty.hpp>
// #include "rvPointCloudProcessing.h"
#include <yaml-cpp/yaml.h>

#define _USE_MATH_DEFINES
#define LOG(msg) printf("%s:%d %s\n", __FUNCTION__,__LINE__,msg)
namespace rm{
    enum state{
        SCAN = 1,
        GRASP = 2,
        RELEASE = 3,
        ADJUST = 4,
        STANDBY = 5,
        PLACE = 6,
        GRASP_FAIL = -1,
        RELEASE_FAIL = -2
    };

    enum seen{
        NOT_SEEN = 0,
        SEEN = 1,
    };

    enum floor{
        FIRST_FLOOR = 1,
        SECOND_FLOOR = 2,
        THIRD_FLOOR = 3,
        INVALID_FLOOR = 4
    };

    enum trajectory{
        MOVE_SUCCESS = 1,
        EXECUTE_FAIL = 0,
        TIMED_OUT = -1,
        PLAN_FAIL = -2,
        UNEXPECTED_TRAJ = -3
    };

    enum missionState{
        SUCCESS = 1,
        PROCESSING = 2,
        FAIL = 0,
        NO_MISSION = -1
    };

    enum detailInfo{
        IN_STATE_MACHINE = 1,
        MISSION_SUCCESS = 2,
        INITIAL = 0,
        MOVEIT_PLAN_FAIL = -1,
        MOVEIT_TIMED_OUT = -2,
        MOVEIT_EXECUTE_FAIL = -3,
        SCAN_NOT_SEEN = -4,
        OUT_OF_REACH = -5
    };

    enum gripperType{
        SOFTGRIPPER = 1,
        HARDGRIPPER = 2
    };

    inline std::string floorEnumToString(floor flo)
    {
        switch (flo)
        {
            case FIRST_FLOOR:      return "FIRST FLOOR";
            case SECOND_FLOOR:     return "SECOND FLOOR";
            case THIRD_FLOOR:      return "THIRD FLOOR";
            default:               return "INVALID_FLOOR";
        }
    }

    inline std::string missionStateEnumToString(missionState ms)
    {
        switch (ms)
        {
            case SUCCESS:           return "SUCCESS";
            case PROCESSING:        return "PROCESSING";
            case FAIL:              return "FAIL";
            case NO_MISSION:        return "NO_MISSION";
            default:                return "NO_MISSION";
        }
    }

    inline std::string detailInfoEnumToString(detailInfo di)
    {
        switch (di)
        {
            case IN_STATE_MACHINE:              return "IN STATE MACHINE";
            case MISSION_SUCCESS:               return "MISSION SUCCESS";
            case INITIAL:                       return "INITIAL";
            case MOVEIT_PLAN_FAIL:              return "MOVEIT PLAN FAIL";
            case MOVEIT_TIMED_OUT:              return "MOVEIT TIMED OUT";
            case MOVEIT_EXECUTE_FAIL:           return "MOVEIT EXECUTE FAIL";
            case SCAN_NOT_SEEN:                 return "SCAN NOT SEEN";
            case OUT_OF_REACH:                  return "OUT OF REACH";
            default:                            return "INITIAL";
        }
    }

    class GoalObject{
        public:
            std::string classification;
            int objId;
            float confidence;
            int x1;
            int y1;
            int x2;
            int y2;
            floor floor_;
            geometry_msgs::msg::Pose GoalPos;
            rv_gpe::Shape shape;
            GoalObject() {objId = -1;}
    };

    class RetailManipulator
    {
        public:
            using RvAction = manipulator_interfaces::action::Manipulator;
            using GoalHandleAction = rclcpp_action::ServerGoalHandle<RvAction>;

            
            RetailManipulator(const std::shared_ptr<rclcpp::Node>& node);
            ~RetailManipulator();

            void action_execute(const std::shared_ptr<GoalHandleAction> goal_handle);
            
        private:
            void gripper_open();
            void gripper_close();
            void connect_gripper();
            void disconnect_gripper();
            void state_machine_scan_once();
            void state_machine_scan_multi();
            void standby();
            void scan(int count);
            void grasp();
            void release();
            void release(int & fail_times);
            void face_to_object(double theta);
            void repeat_scan(double theta);
            void up_down_scan(double theta);
            void left_right_scan(double theta);
            void waitForCompletionOrStop();
            void update_start();
            void update_stop();
            void sort_object_list();
            void trajResultCallback(const moveit_msgs::action::ExecuteTrajectory_Result::SharedPtr msg);
            void convertObjectPose(geometry_msgs::msg::Pose map_pose);
            void setArmTransformStamped();
            // void pointCloudFilter(const sensor_msgs::msg::Image::SharedPtr msg);
            void pointCloudTransfer(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
            void add_target_object_as_collision(geometry_msgs::msg::Pose obj_pose);
            bool add_robotBase_as_collision();
            void add_cable_as_collision();
            bool add_releasebox_as_collision();
            bool add_groud_as_collision();
            void remove_target_collision_object();
            void remove_attached_object(moveit_msgs::msg::AttachedCollisionObject attached_object);
            void set_object_floor(geometry_msgs::msg::Pose map_pose);
            void getObjectFloor(GoalObject& obj);
            bool readJointsFromYaml(std::string path);
            bool readParamFromYaml(std::string path);
            bool successfully_execute(geometry_msgs::msg::Pose begin, geometry_msgs::msg::Pose end);
            bool cartesianPathPlanRes(geometry_msgs::msg::Pose goal);
            void transformTowardsGoods(geometry_msgs::msg::Pose & goods_arm_pose);
            void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
            void attach_extension_to_gripper();
            void foced_go_back();
            void get_rid_of_obstacle(int release_fail_times);
            geometry_msgs::msg::Pose calnewpose_xyz(geometry_msgs::msg::Pose goal, double x, double y, double z);
            geometry_msgs::msg::Pose transformToEndEffPose(geometry_msgs::msg::Pose & pose_link8);
            moveit_msgs::msg::AttachedCollisionObject attach_object_to_baselink(geometry_msgs::msg::Pose obj_pose);
            moveit_msgs::msg::AttachedCollisionObject attach_object_to_gripper(geometry_msgs::msg::Pose bottle_pos);
            trajectory gotoDestinationAsyncPlanExecute(geometry_msgs::msg::Pose goal, std::string process);
            trajectory gotoDestinationAsyncMove(geometry_msgs::msg::Pose goal, std::string process);
            trajectory gotoDestinationAsyncJointValueMove(std::vector<double> joints);
            trajectory gotoDestinationAsyncCartesianPath(geometry_msgs::msg::Pose goal, geometry_msgs::msg::Pose goal2, std::string process, bool obstacle_avoidance, float max_fraction);
            // trajectory gotoDestinationAsyncCartesianPath2(geometry_msgs::msg::Pose goal, std::string process, bool obstacle_avoidance);
            // tf2::Quaternion calculatePerpendicularOrientation(const tf2::Quaternion& lineOrientation, const tf2::Quaternion& armInMapOrientation, const tf2::Vector3 & point);
            tf2::Quaternion calculatePerpendicularOrientation(const tf2::Quaternion& lineOrientation, const tf2::Vector3& point);
			// pcl::PointCloud<pcl::PointXYZ>::Ptr convertToPCL(const rv::PointCloudType<float>& custom_cloud);
        	// rv::PointCloudType<float> convertFromPCL(const pcl::PointCloud<pcl::PointXYZ>::Ptr& pcl_cloud);
            std::vector<geometry_msgs::msg::Pose> convertTrajectoryToPoses(const moveit_msgs::msg::RobotTrajectory& trajectory, const moveit::core::RobotStatePtr& kinematic_state, const std::string& end_effector_link);
            bool arePosesCollinear(const std::vector<geometry_msgs::msg::Pose>& poses, float max_distance, double tolerance = 0.9, int max_non_collinear_points = 5);
            bool arePosesCollinear(const std::vector<geometry_msgs::msg::Pose>& poses, float max_distance, float tolerance);
            std::vector<GoalObject>::iterator getObjectById(int objId);
            static float euclideanDistance(const geometry_msgs::msg::Pose& pose);
            static float euclideanDistancexyz(const geometry_msgs::msg::Pose& pose);
            static float euclideanDistancexyz(const geometry_msgs::msg::Pose& pose1, const geometry_msgs::msg::Pose& pose2);
            static bool mycompare(GoalObject s1, GoalObject s2);
            int grasp_count(int current_seen_num);

            int gripper_client;
            int grasp_num_;
            int grasped_num_;
            int obj_num_;
            bool cancel;
            bool traj_flag_;
            bool holding_;
			bool camera_info_received_;
            bool obstacle_avoidance_;
            bool enable_transform_;
            bool enable_escape_;
            float x1_;
            float y1_;
            float z1_;
            float x2_;
            float y2_;
            float z2_;
            float x3_;
            float y3_;
            float z3_;
            float x4_;
            float y4_;
            float z4_;
            float robot_base_length_;
            float robot_base_width_;
            float robot_base_height_;
            float release_box_length_;
            float release_box_width_;
            float release_box_height_;
            float first_floor_bottom_height_;
            float second_floor_bottom_height_;
            float third_floor_bottom_height_;
            float forced_grasp_height_;
            float up_down_theta_;
            float left_right_theta_;
            float actual_scan_theta_;
            float first_floor_farthest_threshold_;
            float first_floor_nearest_threshold_;
            float second_floor_farthest_threshold_;
            float second_floor_nearest_threshold_;
            float item_obstacle_height_;
            float item_obstacle_radius_;
            float scan_obstacle_speed_;
            float other_speed_;
            int max_plan_time_;
            int max_release_times_;
            const double camera_cx = 322.8634;
            const double camera_cy = 241.2773;
            const double camera_fx = 460.8307;
            const double camera_fy = 460.8353;
            gripperType gripper_type;
            state robot_state;
            floor object_floor;
            missionState mission_state;
            detailInfo detailed_info;
            std::vector<double> release_joints;
            std::vector<double> standby_joints;
            std::vector<double> scan_first_floor_joints;
            std::vector<double> scan_second_floor_joints;
            std::vector<double> scan_third_floor_joints;
            std::string object_type_;
            std::string transform_topic_name_;
            std::string detail;
            std::string scan_times;
            std::thread update_thread;
            std::mutex traj_mutex_;
            std::mutex objlist_mtx;
            std::condition_variable cv_;
            std::shared_ptr<rclcpp::Node> node_;
            std::shared_ptr<PoseEstimator> pose_estimator_;
            geometry_msgs::msg::Pose object_pose_in_map_;
            geometry_msgs::msg::Pose object_pose_;
            geometry_msgs::msg::TransformStamped mapTransformStamped;
            geometry_msgs::msg::TransformStamped armTransformStamped; // pose arm-baselink_in_map(world)
            moveit_msgs::msg::AttachedCollisionObject attach_object;
            moveit_msgs::msg::AttachedCollisionObject left_gripper_extension;
            moveit_msgs::msg::AttachedCollisionObject right_gripper_extension;
            moveit_msgs::msg::AttachedCollisionObject gripper_cable;
            moveit::core::RobotModelPtr kinematic_model_;
            std::vector<GoalObject> goal_objects_;
            tf2_ros::Buffer tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
            moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
            std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
            std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader_;
            std::shared_ptr<moveit::core::RobotState> kinematic_state_;
            rclcpp::Subscription<moveit_msgs::action::ExecuteTrajectory_Result>::SharedPtr traj_result_sub_;
            rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
            rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
			rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
            rclcpp::Publisher<rm_ros_interfaces::msg::Gripperset>::SharedPtr set_pub_;
            rclcpp::Publisher<rm_ros_interfaces::msg::Gripperpick>::SharedPtr pick_pub_;
            rclcpp::Publisher<rm_ros_interfaces::msg::Movel>::SharedPtr movel_pub_;
            rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr yolo_wake_pub_;
            rclcpp::Client<std_srvs::srv::Empty>::SharedPtr octomap_client_;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_;
			// std::shared_ptr<rv_pcp::PointCloudProcessing> point_cloud_processing;
            std::atomic<seen> object_state{ seen::NOT_SEEN };
            std::atomic<bool> update_running{ false };
			const rmw_qos_profile_t wake_qos =
	        {
	            RMW_QOS_POLICY_HISTORY_KEEP_LAST,
	            3,
	            RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,  // best_effort, reliable
	            RMW_QOS_POLICY_DURABILITY_VOLATILE, // volatile, transient_local, 
	            RMW_QOS_DEADLINE_DEFAULT,
	            RMW_QOS_LIFESPAN_DEFAULT,
	            RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
	            RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
	            false
	        };
    };
}


#endif //_ROBOT_ALOGIRHTM_HEARDER_
>>>>>>> CHANGE (faa6a2 robotic-service: Fix moveit version problem for object manip)
=======
// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef _ROBOT_ALOGIRHTM_HEARDER_
#define _ROBOT_ALOGIRHTM_HEARDER_

#include <memory>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <action_msgs/msg/goal_status_array.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <mutex>
#include <condition_variable>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_eigen/tf2_eigen.h>
#include <std_msgs/msg/bool.hpp>
#include "object_manipulation_service/pose_estimator.hpp"
#include "rm_ros_interfaces/msg/gripperpick.hpp"
#include "rm_ros_interfaces/msg/gripperset.hpp"
#include "rm_ros_interfaces/msg/movel.hpp"
#include "manipulator_interfaces/action/manipulator.hpp"
// #include <pcl_conversions/pcl_conversions.h>
// #include <pcl/point_cloud.h>
// #include <pcl/point_types.h>
// #include <pcl/filters/statistical_outlier_removal.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <fstream>
#include <std_srvs/srv/empty.hpp>
// #include "rvPointCloudProcessing.h"
#include <yaml-cpp/yaml.h>

#define _USE_MATH_DEFINES
#define LOG(msg) printf("%s:%d %s\n", __FUNCTION__,__LINE__,msg)
namespace rm{
    enum state{
        SCAN = 1,
        GRASP = 2,
        RELEASE = 3,
        ADJUST = 4,
        STANDBY = 5,
        PLACE = 6,
        GRASP_FAIL = -1,
        RELEASE_FAIL = -2
    };

    enum seen{
        NOT_SEEN = 0,
        SEEN = 1,
    };

    enum floor{
        FIRST_FLOOR = 1,
        SECOND_FLOOR = 2,
        THIRD_FLOOR = 3,
        INVALID_FLOOR = 4
    };

    enum trajectory{
        MOVE_SUCCESS = 1,
        EXECUTE_FAIL = 0,
        TIMED_OUT = -1,
        PLAN_FAIL = -2,
        UNEXPECTED_TRAJ = -3
    };

    enum missionState{
        SUCCESS = 1,
        PROCESSING = 2,
        FAIL = 0,
        NO_MISSION = -1
    };

    enum detailInfo{
        IN_STATE_MACHINE = 1,
        MISSION_SUCCESS = 2,
        INITIAL = 0,
        MOVEIT_PLAN_FAIL = -1,
        MOVEIT_TIMED_OUT = -2,
        MOVEIT_EXECUTE_FAIL = -3,
        SCAN_NOT_SEEN = -4,
        OUT_OF_REACH = -5
    };

    enum gripperType{
        SOFTGRIPPER = 1,
        HARDGRIPPER = 2
    };

    inline std::string floorEnumToString(floor flo)
    {
        switch (flo)
        {
            case FIRST_FLOOR:      return "FIRST FLOOR";
            case SECOND_FLOOR:     return "SECOND FLOOR";
            case THIRD_FLOOR:      return "THIRD FLOOR";
            default:               return "INVALID_FLOOR";
        }
    }

    inline std::string missionStateEnumToString(missionState ms)
    {
        switch (ms)
        {
            case SUCCESS:           return "SUCCESS";
            case PROCESSING:        return "PROCESSING";
            case FAIL:              return "FAIL";
            case NO_MISSION:        return "NO_MISSION";
            default:                return "NO_MISSION";
        }
    }

    inline std::string detailInfoEnumToString(detailInfo di)
    {
        switch (di)
        {
            case IN_STATE_MACHINE:              return "IN STATE MACHINE";
            case MISSION_SUCCESS:               return "MISSION SUCCESS";
            case INITIAL:                       return "INITIAL";
            case MOVEIT_PLAN_FAIL:              return "MOVEIT PLAN FAIL";
            case MOVEIT_TIMED_OUT:              return "MOVEIT TIMED OUT";
            case MOVEIT_EXECUTE_FAIL:           return "MOVEIT EXECUTE FAIL";
            case SCAN_NOT_SEEN:                 return "SCAN NOT SEEN";
            case OUT_OF_REACH:                  return "OUT OF REACH";
            default:                            return "INITIAL";
        }
    }

    class GoalObject{
        public:
            std::string classification;
            int objId;
            float confidence;
            int x1;
            int y1;
            int x2;
            int y2;
            floor floor_;
            geometry_msgs::msg::Pose GoalPos;
            rv_gpe::Shape shape;
            GoalObject() {objId = -1;}
    };

    class RetailManipulator
    {
        public:
            using RvAction = manipulator_interfaces::action::Manipulator;
            using GoalHandleAction = rclcpp_action::ServerGoalHandle<RvAction>;

            
            RetailManipulator(const std::shared_ptr<rclcpp::Node>& node);
            ~RetailManipulator();

            void action_execute(const std::shared_ptr<GoalHandleAction> goal_handle);
            
        private:
            void gripper_open();
            void gripper_close();
            void connect_gripper();
            void disconnect_gripper();
            void state_machine_scan_once();
            void state_machine_scan_multi();
            void standby();
            void scan(int count);
            void grasp();
            void release();
            void release(int & fail_times);
            void face_to_object(double theta);
            void repeat_scan(double theta);
            void up_down_scan(double theta);
            void left_right_scan(double theta);
            void waitForCompletionOrStop();
            void update_start();
            void update_stop();
            void sort_object_list();
            void trajResultCallback(const moveit_msgs::action::ExecuteTrajectory_Result::SharedPtr msg);
            void convertObjectPose(geometry_msgs::msg::Pose map_pose);
            void setArmTransformStamped();
            // void pointCloudFilter(const sensor_msgs::msg::Image::SharedPtr msg);
            void pointCloudTransfer(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
            void add_target_object_as_collision(geometry_msgs::msg::Pose obj_pose);
            bool add_robotBase_as_collision();
            void add_cable_as_collision();
            bool add_releasebox_as_collision();
            bool add_groud_as_collision();
            void remove_target_collision_object();
            void remove_attached_object(moveit_msgs::msg::AttachedCollisionObject attached_object);
            void set_object_floor(geometry_msgs::msg::Pose map_pose);
            void getObjectFloor(GoalObject& obj);
            bool readJointsFromYaml(std::string path);
            bool readParamFromYaml(std::string path);
            bool successfully_execute(geometry_msgs::msg::Pose begin, geometry_msgs::msg::Pose end);
            bool cartesianPathPlanRes(geometry_msgs::msg::Pose goal);
            void transformTowardsGoods(geometry_msgs::msg::Pose & goods_arm_pose);
            void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
            void attach_extension_to_gripper();
            void foced_go_back();
            void get_rid_of_obstacle(int release_fail_times);
            geometry_msgs::msg::Pose calnewpose_xyz(geometry_msgs::msg::Pose goal, double x, double y, double z);
            geometry_msgs::msg::Pose transformToEndEffPose(geometry_msgs::msg::Pose & pose_link8);
            moveit_msgs::msg::AttachedCollisionObject attach_object_to_baselink(geometry_msgs::msg::Pose obj_pose);
            moveit_msgs::msg::AttachedCollisionObject attach_object_to_gripper(geometry_msgs::msg::Pose bottle_pos);
            trajectory gotoDestinationAsyncPlanExecute(geometry_msgs::msg::Pose goal, std::string process);
            trajectory gotoDestinationAsyncMove(geometry_msgs::msg::Pose goal, std::string process);
            trajectory gotoDestinationAsyncJointValueMove(std::vector<double> joints);
            trajectory gotoDestinationAsyncCartesianPath(geometry_msgs::msg::Pose goal, geometry_msgs::msg::Pose goal2, std::string process, bool obstacle_avoidance, float max_fraction);
            // trajectory gotoDestinationAsyncCartesianPath2(geometry_msgs::msg::Pose goal, std::string process, bool obstacle_avoidance);
            // tf2::Quaternion calculatePerpendicularOrientation(const tf2::Quaternion& lineOrientation, const tf2::Quaternion& armInMapOrientation, const tf2::Vector3 & point);
            tf2::Quaternion calculatePerpendicularOrientation(const tf2::Quaternion& lineOrientation, const tf2::Vector3& point);
			// pcl::PointCloud<pcl::PointXYZ>::Ptr convertToPCL(const rv::PointCloudType<float>& custom_cloud);
        	// rv::PointCloudType<float> convertFromPCL(const pcl::PointCloud<pcl::PointXYZ>::Ptr& pcl_cloud);
            std::vector<geometry_msgs::msg::Pose> convertTrajectoryToPoses(const moveit_msgs::msg::RobotTrajectory& trajectory, const moveit::core::RobotStatePtr& kinematic_state, const std::string& end_effector_link);
            bool arePosesCollinear(const std::vector<geometry_msgs::msg::Pose>& poses, float max_distance, double tolerance = 0.9, int max_non_collinear_points = 5);
            bool arePosesCollinear(const std::vector<geometry_msgs::msg::Pose>& poses, float max_distance, float tolerance);
            std::vector<GoalObject>::iterator getObjectById(int objId);
            static float euclideanDistance(const geometry_msgs::msg::Pose& pose);
            static float euclideanDistancexyz(const geometry_msgs::msg::Pose& pose);
            static float euclideanDistancexyz(const geometry_msgs::msg::Pose& pose1, const geometry_msgs::msg::Pose& pose2);
            static bool mycompare(GoalObject s1, GoalObject s2);
            int grasp_count(int current_seen_num);

            int gripper_client;
            int grasp_num_;
            int grasped_num_;
            int obj_num_;
            bool cancel;
            bool traj_flag_;
            bool holding_;
			bool camera_info_received_;
            bool obstacle_avoidance_;
            bool enable_transform_;
            bool enable_escape_;
            float x1_;
            float y1_;
            float z1_;
            float x2_;
            float y2_;
            float z2_;
            float x3_;
            float y3_;
            float z3_;
            float x4_;
            float y4_;
            float z4_;
            float robot_base_length_;
            float robot_base_width_;
            float robot_base_height_;
            float release_box_length_;
            float release_box_width_;
            float release_box_height_;
            float first_floor_bottom_height_;
            float second_floor_bottom_height_;
            float third_floor_bottom_height_;
            float forced_grasp_height_;
            float up_down_theta_;
            float left_right_theta_;
            float actual_scan_theta_;
            float first_floor_farthest_threshold_;
            float first_floor_nearest_threshold_;
            float second_floor_farthest_threshold_;
            float second_floor_nearest_threshold_;
            float item_obstacle_height_;
            float item_obstacle_radius_;
            float scan_obstacle_speed_;
            float other_speed_;
            int max_plan_time_;
            int max_release_times_;
            const double camera_cx = 322.8634;
            const double camera_cy = 241.2773;
            const double camera_fx = 460.8307;
            const double camera_fy = 460.8353;
            gripperType gripper_type;
            state robot_state;
            floor object_floor;
            missionState mission_state;
            detailInfo detailed_info;
            std::vector<double> release_joints;
            std::vector<double> standby_joints;
            std::vector<double> scan_first_floor_joints;
            std::vector<double> scan_second_floor_joints;
            std::vector<double> scan_third_floor_joints;
            std::string object_type_;
            std::string transform_topic_name_;
            std::string detail;
            std::string scan_times;
            std::thread update_thread;
            std::mutex traj_mutex_;
            std::mutex objlist_mtx;
            std::condition_variable cv_;
            std::shared_ptr<rclcpp::Node> node_;
            std::shared_ptr<PoseEstimator> pose_estimator_;
            geometry_msgs::msg::Pose object_pose_in_map_;
            geometry_msgs::msg::Pose object_pose_;
            geometry_msgs::msg::TransformStamped mapTransformStamped;
            geometry_msgs::msg::TransformStamped armTransformStamped; // pose arm-baselink_in_map(world)
            moveit_msgs::msg::AttachedCollisionObject attach_object;
            moveit_msgs::msg::AttachedCollisionObject left_gripper_extension;
            moveit_msgs::msg::AttachedCollisionObject right_gripper_extension;
            moveit_msgs::msg::AttachedCollisionObject gripper_cable;
            moveit::core::RobotModelPtr kinematic_model_;
            std::vector<GoalObject> goal_objects_;
            tf2_ros::Buffer tf_buffer_;
            std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
            moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
            std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
            std::shared_ptr<robot_model_loader::RobotModelLoader> robot_model_loader_;
            std::shared_ptr<moveit::core::RobotState> kinematic_state_;
            rclcpp::Subscription<moveit_msgs::action::ExecuteTrajectory_Result>::SharedPtr traj_result_sub_;
            rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
            rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_sub_;
			rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
            rclcpp::Publisher<rm_ros_interfaces::msg::Gripperset>::SharedPtr set_pub_;
            rclcpp::Publisher<rm_ros_interfaces::msg::Gripperpick>::SharedPtr pick_pub_;
            rclcpp::Publisher<rm_ros_interfaces::msg::Movel>::SharedPtr movel_pub_;
            rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr yolo_wake_pub_;
            rclcpp::Client<std_srvs::srv::Empty>::SharedPtr octomap_client_;
            rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_;
			// std::shared_ptr<rv_pcp::PointCloudProcessing> point_cloud_processing;
            std::atomic<seen> object_state{ seen::NOT_SEEN };
            std::atomic<bool> update_running{ false };
			const rmw_qos_profile_t wake_qos =
	        {
	            RMW_QOS_POLICY_HISTORY_KEEP_LAST,
	            3,
	            RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT,  // best_effort, reliable
	            RMW_QOS_POLICY_DURABILITY_VOLATILE, // volatile, transient_local, 
	            RMW_QOS_DEADLINE_DEFAULT,
	            RMW_QOS_LIFESPAN_DEFAULT,
	            RMW_QOS_POLICY_LIVELINESS_SYSTEM_DEFAULT,
	            RMW_QOS_LIVELINESS_LEASE_DURATION_DEFAULT,
	            false
	        };
    };
}


#endif //_ROBOT_ALOGIRHTM_HEARDER_
>>>>>>> BASE      (3e2d76 robotic-service: Introduce object manipulation service)
