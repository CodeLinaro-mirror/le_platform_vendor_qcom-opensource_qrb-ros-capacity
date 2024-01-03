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

#ifndef __QTI_ROBOT_AMR_CTRL__
#define __QTI_ROBOT_AMR_CTRL__

#include <memory>
#include <inttypes.h>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <fstream>
#include <string.h>
#include <string>
#include <iostream>
#include <math.h>
#include <stdlib.h>
#include <unistd.h>
#include <rcl/types.h>
#include <sys/stat.h>

#include <fcntl.h>
#include "navigator_interfaces/srv/reduced_twist.hpp"
#include <stdbool.h>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "tf2_geometry_msgs/tf2_geometry_msgs.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/LinearMath/Quaternion.h"
#include <tf2_ros/transform_broadcaster.h>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include "qti_qrc.h"
#include "qti_mc_ipc.h"

using namespace std;

//#define ODOM_DATA_TEST //get odom data in file for calibration

//Macro definition
#define SEND_DATA_CHECK   1          //Send data check flag bits
#define READ_DATA_CHECK   0          //Receive data to check flag bits
#define FRAME_HEADER      0x7b       //Frame head
#define FRAME_TAIL        0x7d       //Frame tail
#define ROS_FRAME_CMD     0xfd       //Frame for command
#define RECEIVE_DATA_SIZE 24         //The length of the data sent by the lower computer
#define SEND_DATA_SIZE    11         //The length of data sent by ROS to the lower machine
#define PI                3.1415926f //PI

//Relative to the range set by the IMU gyroscope, the range is ±500°, corresponding data range is ±32768
//The gyroscope raw data is converted in radian (rad) units, 1/65.5/57.30=0.00026644
#define GYROSCOPE_RATIO   0.00026644f
//Relates to the range set by the IMU accelerometer, range is ±2g, corresponding data range is ±32768
//Accelerometer original data conversion bit m/s^2 units, 32768/2g=32768/19.6=1671.84
#define ACCEl_RATIO 1671.84f

extern sensor_msgs::msg::Imu Mpu6050; //External variables, IMU topic data

//Covariance matrix for speedometer topic data for robt_pose_ekf feature pack
const double odom_pose_covariance[36] = {1e-3, 0, 0, 0, 0, 0,
                                         0, 1e-3, 0, 0, 0, 0,
                                         0, 0, 1e6, 0, 0, 0,
                                         0, 0, 0, 1e6, 0, 0,
                                         0, 0, 0, 0, 1e6, 0,
                                         0, 0, 0, 0, 0, 1e3 };

const double odom_pose_covariance2[36] = {1e-9, 0, 0, 0, 0, 0,
                                          0, 1e-3, 1e-9, 0, 0, 0,
                                          0, 0, 1e6, 0, 0, 0,
                                          0, 0, 0, 1e6, 0, 0,
                                          0, 0, 0, 0, 1e6, 0,
                                          0, 0, 0, 0, 0, 1e-9 };

const double odom_twist_covariance[36] = {1e-3, 0, 0, 0, 0, 0,
                                          0, 1e-3, 0, 0, 0, 0,
                                          0, 0, 1e6, 0, 0, 0,
                                          0, 0, 0, 1e6, 0, 0,
                                          0, 0, 0, 0, 1e6, 0,
                                          0, 0, 0, 0, 0, 1e3 };

const double odom_twist_covariance2[36] = {1e-9, 0, 0, 0, 0, 0,
                                           0, 1e-3, 1e-9, 0, 0, 0,
                                           0, 0, 1e6, 0, 0, 0,
                                           0, 0, 0, 1e6, 0, 0,
                                           0, 0, 0, 0, 1e6, 0,
                                           0, 0, 0, 0, 0, 1e-9 };

//Data structure for speed and position
typedef struct vel_pos_data_s
{
    float x_axis = 0.0;
    float y_axis = 0.0;
    float z_axis = 0.0;  //for speed, z_axis is angle speed; for pose,  z_axis is angle.
    double timestamp = 0.0;
}Vel_Pos_Data;

//IMU data structure
typedef struct __MPU6050_DATA_
{
    short accele_x_data;
    short accele_y_data;
    short accele_z_data;
    short gyros_x_data;
    short gyros_y_data;
    short gyros_z_data;
}MPU6050_DATA;

class turn_on_robot : public rclcpp::Node
{
    public:
        turn_on_robot();  //Constructor
        ~turn_on_robot(); //Destructor
        void Control();   //Loop control code
        bool init(void);
        void time_sync_callback()
        {
            this->time_sync_handler_();
        }

    private:
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr Cmd_Vel_Sub;
        rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr Cmd_Pos_Sub;

        rclcpp::Service<navigator_interfaces::srv::ReducedTwist>::SharedPtr srv_ptr_;
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr voltage_publisher;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher;

        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_odom_broadcaster_;

        std::shared_ptr<tf2_ros::TransformBroadcaster> tf_bro;

        rclcpp::TimerBase::SharedPtr odom_timer;
        rclcpp::TimerBase::SharedPtr imu_timer;
        rclcpp::TimerBase::SharedPtr voltage_timer;

        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

        void declare_parameters();
        void get_parameters();
        void reset_mcb();

        void handle_twist(const std::shared_ptr<rmw_request_id_t> request_header,
                          const std::shared_ptr<navigator_interfaces::srv::ReducedTwist::Request> request,
                          std::shared_ptr<navigator_interfaces::srv::ReducedTwist::Response> response);

        void Publish_ImuSensor(); //Pub the IMU sensor topic
        void Publish_Voltage();   //Pub the power supply voltage topic
        auto createQuaternionMsgFromYaw(double yaw);

        //Read motion chassis speed, IMU, power supply voltage data from serial port (ttyUSB)
        bool Get_Sensor_Data();
        short IMU_Trans(uint8_t Data_High, uint8_t Data_Low);  //IMU data conversion read
        float Odom_Trans(uint8_t Data_High, uint8_t Data_Low); //Odometer data is converted to read

        string robot_frame_id, gyro_frame_id, odom_frame_id, test; //Define the related variables
        std::string cmd_vel;
        std::string cmd_pos;

        MPU6050_DATA Mpu6050_Data; //IMU data
        float Power_voltage;       //Power supply voltage
        size_t count_;

        Vel_Pos_Data robot_pos_;    //The present position of the robot

        void publish_odom_velocity_mode_(float vx, float vz, double timestamp);
        void publish_odom_position_mode_(float px, float pz, double timestamp);
        void cmd_vel_callback_(const geometry_msgs::msg::Twist::SharedPtr twist_aux);
        void cmd_pos_callback_(const geometry_msgs::msg::Point::SharedPtr point_aux);

#ifdef ODOM_DATA_TEST
    ofstream ofs_odom_f_;
#endif
        /********************** for ipc function  ***********************************************/
        Qrc qrc_; //Declare qrc communication port.
        std::shared_ptr<std::thread> thread_mc_ipc_;
        rclcpp::TimerBase::SharedPtr timer_sync_;

        /************** parameter download function *********************/
        ifstream ifs_config_f_;
        void send_parameter_to_mcb_(int subcmd, int16_t data);

        struct car_parameter_data
        {
            char name[CAR_CHAR_LEN];
            int data;
            bool update;
            int cnt;
        };

        struct car_parameter_data car_config[CAR_PARAMETER_NUM] =
        {
            {"car_type",  0, false, 0, },
            {"vx_max",    0, false, 0, },
            {"vz_max",    0, false, 0, },
            {"vx_pos_max",0, false, 0, },
            {"vz_pos_max",0, false, 0, },
            {"rc_enable", 0, false, 0, },
            {"param_done",0, true,  0, },
        };

        void update_param_state_(uint8_t subcmd);
        enum ROS_PARA_DOWNLOAD_STATE parameter_download_stat = STATE_WAIT;
        bool init_stat = true;

        /************** Time sync function *********************/
        uint8_t loop_num_;
        std::vector<double> delta_time_;
        rclcpp::Time time1_, time2_;
        bool have_link_time_ = false;
        bool is_time_syncing_ = false;
        double link_time_;
        bool thread_running_;

        void get_ipc_frame_(void);
        int8_t ipc_read_(uint8_t *buffer, size_t size)
        {
            if (thread_running_)
            {
                return qrc_.read(buffer,size);
            }

            return 0;
        }

        int8_t ipc_write_(const uint8_t *data, size_t size)
        {
            if (thread_running_)
            {
                return qrc_.write(data,size);
            }

            return 0;
        }

        int8_t ipc_ioctl_(int cmd)
        {
            if (thread_running_)
            {
                return qrc_.ioctl(cmd);
            }

            return 0;
        }

        uint8_t ipc_check_sum_(const uint8_t *buff, size_t buff_len);
        void parse_mcb_time_loop_(uint8_t *buff);
        void parse_gettime_frame_(uint8_t *buff);

        void send_ipc_loopback_(void);  /* Send loopback data */
        void time_sync_handler_(void);

        /* request MCB send gettime frame to get MCB timebase */
        void request_mcb_time_(void);

        /* Send RB5 present time + data_link time  to MCB board */
        void send_time_to_mcb_(void);

        void trigger_time_sync_(void);
        /***********************************/

        /*********** Motion control ***************/
        /* Send speed vx,vz to MCB  */
        void send_speed_to_mcb_(float vx, float vz);
        void parse_odom_frame_(uint8_t *buff);//parse odom package
        void parse_pos_odom_frame_(uint8_t *buff);

        /* position mode */
        bool send_mode_switch_to_mcb_(int mode);
        bool send_pos_distance_to_mcb_(float pos_x);
        bool send_pos_angle_to_mcb_(float pos_z);

        /* quick stop */
        bool send_quick_stop_enable_to_mcb_(int enable);
};
#endif
