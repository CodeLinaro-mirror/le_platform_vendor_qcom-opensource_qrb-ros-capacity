/* Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/* Copyright (c) 2022, WheelBoard
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 * list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <signal.h>
#include <string.h>
#include <assert.h>

#include "qti_robot_amr_ctrl.h"
#include "qti_robot_amr_util.h"
#include "rclcpp/rclcpp.hpp"
#include "qti_qrc.h"

sensor_msgs::msg::Imu Mpu6050;//Instantiate an IMU object
static turn_on_robot *Robot;

static void close_sig_handler(int sig)
{
    if (Robot)
    {
        printf("closing qti amr robot \n");
        Robot->~turn_on_robot();
    }

    exit(0);
}

static void addsig(int sig,void (*handler)(int) )
{
    struct sigaction sa;
    memset(&sa,'\0',sizeof(sa));
    sa.sa_handler = handler;
    sigfillset(&sa.sa_mask);
    assert(sigaction(sig,&sa,NULL)!=-1);//execute signal handler
}

/**************************************
Function: The main function, ROS initialization, creates the Robot_control object
through the Robot_Car class and automatically calls the constructor initialization
***************************************/
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv); //ROS initializes and sets the node name

    turn_on_robot Robot_Control; //Instantiate an object
    Robot = &Robot_Control;
    addsig(SIGINT,close_sig_handler); //add signal handler.

    Robot_Control.init();
    Robot_Control.Control(); //Loop through data collection and publish the topic

    return 0;
}

/**************************************
Function: Data conversion function
***************************************/
short turn_on_robot::IMU_Trans(uint8_t Data_High, uint8_t Data_Low)
{
    short transition_16;
    transition_16 = 0;
    transition_16 |=  Data_High<<8;
    transition_16 |=  Data_Low;

    return transition_16;
}

float turn_on_robot::Odom_Trans(uint8_t Data_High, uint8_t Data_Low)
{
    float data_return;
    short transition_16;
    transition_16 = 0;
    transition_16 |=  Data_High<<8;  //Get the high 8 bits of data
    transition_16 |=  Data_Low;      //Get the lowest 8 bits of data
    data_return   =  (transition_16 / 1000) + (transition_16 % 1000)*0.001; // The speed unit is changed from mm/s to m/s

    return data_return;
}

/**************************************
Function: The speed topic subscription Callback function, according to the subscribed
instructions through the qrc port command control of the lower computer
***************************************/
void turn_on_robot::cmd_vel_callback_(const geometry_msgs::msg::Twist::SharedPtr twist_aux)
{
    //The target velocity of the X-axis of the robot
    //The target angular velocity of the robot's Z axis
    //linear and angular is float64 type.
    this->send_speed_to_mcb_(twist_aux->linear.x,twist_aux->angular.z);
}

void turn_on_robot::cmd_pos_callback_(const geometry_msgs::msg::Point::SharedPtr point_aux)
{
    static float last_y;

    //The target velocity of the X-axis of the robot
    //The target angular velocity of the robot's Z axis
    //linear and angular is float64 type.
    if (point_aux->y > 0.01)
    {
        if (point_aux->x > 0.01 || point_aux->x < -0.01)
        {
            this->send_pos_distance_to_mcb_(point_aux->x);
        }

        if (point_aux->z > 0.01 || point_aux->z < -0.01)
        {
            this->send_pos_angle_to_mcb_(point_aux->z);
        }
    }

    if ((point_aux->y - last_y) > 0.01 || (point_aux->y - last_y) < -0.01)
    {
        if (point_aux->y > 0.01)
        {
            this->send_mode_switch_to_mcb_(1);
        }

        else
        {
            this->send_mode_switch_to_mcb_(0);
        }
    }

    last_y = point_aux->y;
}

/**************************************
Function: Publish the IMU data topic
***************************************/
void turn_on_robot::Publish_ImuSensor()
{
    sensor_msgs::msg::Imu Imu_Data_Pub; //Instantiate IMU topic data
    Imu_Data_Pub.header.stamp = rclcpp::Node::now();
    //IMU corresponds to TF coordinates, which is required to use the robot_pose_ekf feature pack
    Imu_Data_Pub.header.frame_id = gyro_frame_id;

    Imu_Data_Pub.orientation.x = Mpu6050.orientation.x; //A quaternion represents a three-axis attitude
    Imu_Data_Pub.orientation.y = Mpu6050.orientation.y;
    Imu_Data_Pub.orientation.z = Mpu6050.orientation.z;
    Imu_Data_Pub.orientation.w = Mpu6050.orientation.w;
    Imu_Data_Pub.orientation_covariance[0] = 1e6; //Three-axis attitude covariance matrix
    Imu_Data_Pub.orientation_covariance[4] = 1e6;
    Imu_Data_Pub.orientation_covariance[8] = 1e-6;
    Imu_Data_Pub.angular_velocity.x = Mpu6050.angular_velocity.x; //Triaxial angular velocity
    Imu_Data_Pub.angular_velocity.y = Mpu6050.angular_velocity.y;
    Imu_Data_Pub.angular_velocity.z = Mpu6050.angular_velocity.z;
    Imu_Data_Pub.angular_velocity_covariance[0] = 1e6; //Triaxial angular velocity covariance matrix
    Imu_Data_Pub.angular_velocity_covariance[4] = 1e6;
    Imu_Data_Pub.angular_velocity_covariance[8] = 1e-6;
    Imu_Data_Pub.linear_acceleration.x = Mpu6050.linear_acceleration.x; //Triaxial acceleration
    Imu_Data_Pub.linear_acceleration.y = Mpu6050.linear_acceleration.y;
    Imu_Data_Pub.linear_acceleration.z = Mpu6050.linear_acceleration.z;

    imu_publisher->publish(Imu_Data_Pub); //Pub IMU topic
}

/**************************************
Function: Publish the odometer topic, Contains position, attitude, triaxial velocity, angular
velocity about triaxial, TF parent-child coordinates, and covariance matrix.
The input is x_axis and z_axis speed.
***************************************/
void turn_on_robot::publish_odom_velocity_mode_(float vx, float vz, double timestamp)
{
    float angle;
    float sampling_time;

    //geometry_msgs::msg::TransformStamped tf_odom_update;
    auto tf_odom_update = std::make_unique<geometry_msgs::msg::TransformStamped>();

    //Convert the Z-axis rotation Angle into a quaternion for expression
    tf2::Quaternion q;
    q.setRPY(0,0,robot_pos_.z_axis);
    //geometry_msgs::msg::Quaternion odom_quat=tf2::toMsg(q);

    nav_msgs::msg::Odometry odom; //Instance the odometer topic data
    odom.header.stamp = rclcpp::Node::now();
    odom.header.frame_id = odom_frame_id; // Odometer TF parent coordinates
    odom.child_frame_id = robot_frame_id; // Odometer TF subcoordinates
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();

    /* calculate pose */
    angle = robot_pos_.z_axis;
    sampling_time = timestamp - robot_pos_.timestamp;
    robot_pos_.x_axis = robot_pos_.x_axis + vx * cos(angle) * sampling_time;
    robot_pos_.y_axis = robot_pos_.y_axis + vx * sin(angle) * sampling_time;
    robot_pos_.z_axis = robot_pos_.z_axis + vz * sampling_time;
    robot_pos_.timestamp = timestamp;

#ifdef ODOM_DATA_TEST
    ofs_odom_f_.precision(14);
    ofs_odom_f_<<timestamp<<'\t'<<robot_pos_.x_axis<<'\t'<<robot_pos_.y_axis<<'\t'<<robot_pos_.z_axis<< endl;
#endif

    /* The xyz of the position is obtained by integrating the velocity */
    /* The sent speed is compared with the current speed, and the last sent speed is compared with the current speed */
    odom.pose.pose.position.x = robot_pos_.x_axis; //Position
    odom.pose.pose.position.y = robot_pos_.y_axis;
    odom.pose.pose.position.z = 0;

    odom.twist.twist.linear.x =  vx; //Speed in the X direction
    odom.twist.twist.linear.y =  0; //Speed in the Y direction
    odom.twist.twist.angular.z = vz; //Angular velocity around the Z axis


    tf_odom_update->header.frame_id = odom_frame_id;
    tf_odom_update->child_frame_id = robot_frame_id;
    tf_odom_update->header.stamp = rclcpp::Node::now();;
    tf_odom_update->transform.translation.x = robot_pos_.x_axis;;
    tf_odom_update->transform.translation.y = robot_pos_.y_axis;
    tf_odom_update->transform.translation.z = 0.0;

    tf_odom_update->transform.rotation.x = q.x();
    tf_odom_update->transform.rotation.y = q.y();
    tf_odom_update->transform.rotation.z = q.z();
    tf_odom_update->transform.rotation.w = q.w();

    //There are two types of this matrix, which are used when the robot is at rest and when it is
    //moving.Extended Kalman Filtering officially provides 2 matrices for the robot_pose_ekf feature pack
    if(vx == 0 && vz == 0)
    {
        //If the velocity is zero, it means that the error of the encoder will be relatively small,
        //and the data of the encoder will be considered more reliable
        memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2)),
        memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
    }

    else
    {
       //If the velocity of the trolley is non-zero, considering the sliding error that may be
       //brought by the encoder in motion, the data of IMU is considered to be more reliable
       memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance)),
       memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));
    }

    RCLCPP_INFO(this->get_logger(), "Publish odom");
    odom_publisher->publish(odom); //Pub odometer topic
    tf_odom_broadcaster_->sendTransform(*tf_odom_update);
}

void turn_on_robot::publish_odom_position_mode_(float px, float pz, double timestamp)
{
    float angle;
    float sampling_time;
    float vx,vy,vz;

    //geometry_msgs::msg::TransformStamped tf_odom_update;
    auto tf_odom_update = std::make_unique<geometry_msgs::msg::TransformStamped>();


    //Convert the Z-axis rotation Angle into a quaternion for expression
    tf2::Quaternion q;
    q.setRPY(0,0,robot_pos_.z_axis);
    //geometry_msgs::msg::Quaternion odom_quat=tf2::toMsg(q);

    nav_msgs::msg::Odometry odom; //Instance the odometer topic data
    odom.header.stamp = rclcpp::Node::now();
    odom.header.frame_id = odom_frame_id; // Odometer TF parent coordinates
    odom.child_frame_id = robot_frame_id; // Odometer TF subcoordinates
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();

    /* calculate pose */
    angle = robot_pos_.z_axis;
    sampling_time = timestamp - robot_pos_.timestamp;
    robot_pos_.x_axis = robot_pos_.x_axis + px * cos(angle) ;
    robot_pos_.y_axis = robot_pos_.y_axis + px * sin(angle) ;
    robot_pos_.z_axis = robot_pos_.z_axis + pz ;
    robot_pos_.timestamp = timestamp;

#ifdef ODOM_DATA_TEST
    ofs_odom_f_.precision(14);
    ofs_odom_f_<<timestamp<<'\t'<<robot_pos_.x_axis<<'\t'<<robot_pos_.y_axis<<'\t'<<robot_pos_.z_axis<< endl;
#endif

    /* The xyz of the position is obtained by integrating the velocity */
    /* The sent speed is compared with the current speed, and the last sent speed is compared with the current speed */
    odom.pose.pose.position.x = robot_pos_.x_axis; //Position
    odom.pose.pose.position.y = robot_pos_.y_axis;
    odom.pose.pose.position.z = 0;

    if (sampling_time > 0)
    {
        vx = px * cos(angle) / sampling_time;
        vy = px * sin(angle) / sampling_time;
        vz = pz / sampling_time;
    }

    odom.twist.twist.linear.x =  vx; //Speed in the X direction
    odom.twist.twist.linear.y =  vy; //Speed in the Y direction
    odom.twist.twist.angular.z = vz; //Angular velocity around the Z axis

    tf_odom_update->header.frame_id = odom_frame_id;
    tf_odom_update->child_frame_id = robot_frame_id;
    tf_odom_update->header.stamp = rclcpp::Node::now();;
    tf_odom_update->transform.translation.x = robot_pos_.x_axis;;
    tf_odom_update->transform.translation.y = robot_pos_.y_axis;
    tf_odom_update->transform.translation.z = 0.0;

    tf_odom_update->transform.rotation.x = q.x();
    tf_odom_update->transform.rotation.y = q.y();
    tf_odom_update->transform.rotation.z = q.z();
    tf_odom_update->transform.rotation.w = q.w();


    //There are two types of this matrix, which are used when the robot is at rest and when it is
    //moving.Extended Kalman Filtering officially provides 2 matrices for the robot_pose_ekf feature pack
    if(vx == 0 && vz == 0)
    {
        //If the velocity is zero, it means that the error of the encoder will be relatively small,
        //and the data of the encoder will be considered more reliable
        memcpy(&odom.pose.covariance, odom_pose_covariance2, sizeof(odom_pose_covariance2)),
        memcpy(&odom.twist.covariance, odom_twist_covariance2, sizeof(odom_twist_covariance2));
    }

    else
    {
       //If the velocity of the trolley is non-zero, considering the sliding error that may be
       //brought by the encoder in motion, the data of IMU is considered to be more reliable
       memcpy(&odom.pose.covariance, odom_pose_covariance, sizeof(odom_pose_covariance)),
       memcpy(&odom.twist.covariance, odom_twist_covariance, sizeof(odom_twist_covariance));
    }

    RCLCPP_INFO(this->get_logger(), "Publish odom");
    odom_publisher->publish(odom); //Pub odometer topic
    tf_odom_broadcaster_->sendTransform(*tf_odom_update);
}


/**************************************
Function: Publish voltage-related information
***************************************/
void turn_on_robot::Publish_Voltage()
{
    std_msgs::msg::Float32 voltage_msgs; //Define the data type of the power supply voltage publishing topic
    static float Count_Voltage_Pub = 0;

    if(Count_Voltage_Pub++ > 10)
    {
        Count_Voltage_Pub = 0;
        voltage_msgs.data = Power_voltage; //The power supply voltage is obtained
        voltage_publisher->publish(voltage_msgs); //Post the power supply voltage topic unit: V, volt
    }
}

/**************************************
Function: Constructor, executed only once, for initialization
***************************************/
turn_on_robot::turn_on_robot()
: rclcpp::Node ("qti_robot_amr")
{
    //Clear the data
    memset(&robot_pos_, 0, sizeof(robot_pos_));

    this->declare_parameter<std::string>("cmd_vel", "cmd_vel");
    this->declare_parameter<std::string>("cmd_pos", "cmd_pos");
    this->declare_parameter<std::string>("odom_frame_id", "odom");
    this->declare_parameter<std::string>("robot_frame_id", "base_link");
    this->declare_parameter<std::string>("gyro_frame_id", "gyro_link");

    this->get_parameter("cmd_vel", cmd_vel);
    this->get_parameter("cmd_pos", cmd_pos);
    this->get_parameter("odom_frame_id", odom_frame_id);
    this->get_parameter("robot_frame_id", robot_frame_id);
    this->get_parameter("gyro_frame_id", gyro_frame_id);

    odom_publisher = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    imu_publisher = create_publisher<sensor_msgs::msg::Imu>("mobile_base/sensors/imu_data", 10);    // CHANGE
    voltage_publisher = create_publisher<std_msgs::msg::Float32>("PowerVoltage", 1);
    tf_bro = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    tf_odom_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    thread_running_ = true;

    //init robot pose timestamp
    robot_pos_.timestamp = rclcpp::Node::now().seconds();

    //Set the velocity control command callback function
    Cmd_Vel_Sub     = create_subscription<geometry_msgs::msg::Twist>(
    cmd_vel, 100, std::bind(&turn_on_robot::cmd_vel_callback_, this, std::placeholders::_1));

    Cmd_Pos_Sub     = create_subscription<geometry_msgs::msg::Point>(
    cmd_pos, 100, std::bind(&turn_on_robot::cmd_pos_callback_, this, std::placeholders::_1));

    srv_ptr_        = create_service<navigator_interfaces::srv::ReducedTwist>("reduce_twist", std::bind(&      turn_on_robot::handle_twist, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));

    RCLCPP_INFO(this->get_logger(), "Node ready"); //Prompt message
}

void turn_on_robot::handle_twist(const std::shared_ptr<rmw_request_id_t> request_header,
                                 const std::shared_ptr<navigator_interfaces::srv::ReducedTwist::Request> request,
                                 std::shared_ptr<navigator_interfaces::srv::ReducedTwist::Response> response)
{
    int type = request->request_type;
    bool success;
    if (type == 0)
    {
        //change mode
        success = this->send_mode_switch_to_mcb_(request->change_mode);
    }
    else if (type == 1)
    {
        success = this->send_pos_angle_to_mcb_(request->rotation_angle);
    }
    else if (type == 2)
    {
        success = this->send_pos_distance_to_mcb_(request->forward_mileage);
    }

    RCLCPP_INFO(this->get_logger(), "Incoming request type: %d", type);
    response->result = success;

    return;
}

/**************************************
Function: Destructor, executed only once and called by the system when an object ends its life cycle
***************************************/
turn_on_robot::~turn_on_robot()
{
    //send speed 0 to MCB.
    send_speed_to_mcb_(0.0, 0.0);

#ifdef ODOM_DATA_TEST
    ofs_odom_f_.close();
#endif

    //thread_mc_ipc_->detach();
    thread_running_ = false;
    if (thread_mc_ipc_)
    {
        thread_mc_ipc_->join();
    }

    //pthread_cancel(thread_mc_ipc_->get_id());
    qrc_.close(); //Close the qrc port

    RCLCPP_INFO(this->get_logger(),"Shutting down  id = %d ",thread_mc_ipc_->get_id()); //Prompt message
}

/**************************************
Function: The qrc port reads and verifies the data sent by the lower computer,
and then the data is converted to international units
***************************************/
bool turn_on_robot::Get_Sensor_Data()
{
   return true;
}

/**************************************
Function: Loop access to the lower computer data and issue topics
***************************************/
void turn_on_robot::Control()
{
    rclcpp::Time current_time, last_time;
    current_time = rclcpp::Node::now();
    last_time = rclcpp::Node::now();

    while(rclcpp::ok())
    {
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        rclcpp::spin_some(this->get_node_base_interface());
        /* add IPC function */
        last_time = current_time; //Record the time and use it to calculate the time interval
    }
}