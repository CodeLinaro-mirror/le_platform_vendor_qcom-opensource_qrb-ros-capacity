/* Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

/** qrc interface **/
#include <time.h>
#include <iostream>
#include <sys/time.h>
#include <cstdlib>
#include <cstdio>
#include <ctime>
#include <cmath>
#include <unistd.h>
#include <numeric>
#include <cmath>

extern "C" {
    #include "qti_qrc_udriver.h"
}
#include "qti_mc_ipc.h"
#include "qti_robot_amr_ctrl.h"
#include "rclcpp/rclcpp.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <thread>

#define QRC_FD         ("/dev/ttyHS1")
#define QRC_GPIOCHIP   ("/dev/gpiochip0")
#define QRC_RESETGPIO  168

using std::invalid_argument;
using std::min;
using std::numeric_limits;
using std::vector;
using std::size_t;
using std::string;
using std::cout;
using std::accumulate;

uint8_t turn_on_robot::ipc_check_sum_(const uint8_t *buff, size_t buff_len)
{
    uint8_t check_sum;
    uint8_t k;

    if (NULL == buff)
    {
        return 0;
    }

    /* Validate the data to be sent */
    check_sum = 0;
    for (k = 0; k < buff_len; k++)
    {
        check_sum = check_sum ^ buff[k];
    }
    return check_sum;
}

/*if received loopback package, then, call this function to parse data. */
void turn_on_robot::parse_mcb_time_loop_(uint8_t *buff)
{
    standard_frame_s *frame = (struct standard_frame_s *)buff;

    //RCLCPP_INFO(this->get_logger(), "debug parse_mcb_time_loop_\n");
    if (is_time_syncing_ == true)
    {
        if (loop_num_ >0)
        {
            //save the present time delta.
            time2_ = rclcpp::Clock().now();
            loop_num_ = loop_num_ -1;
            //RCLCPP_INFO(this->get_logger(), " loop_num_ %d \n",loop_num_);
            delta_time_.push_back((time2_.seconds() - time1_.seconds() )*1000);
            //RCLCPP_INFO(this->get_logger(), " msec= %f \n",delta_time_.end());
        }

        else if (loop_num_ == 0)
        {
            //calculate data link time cost and send  frame with set time.
            link_time_ = std::accumulate(delta_time_.begin(),delta_time_.end(),0)/delta_time_.size();
            link_time_ = link_time_/2;//loopback, so need to divide 2;
            have_link_time_ = true;
            is_time_syncing_ = false;
            //RCLCPP_INFO(this->get_logger(), "Get link time %f \n",link_time_);
            this->send_time_to_mcb_();
            std::this_thread::sleep_for(std::chrono::seconds(1)); // wait time sync
            time_sync_done_ = true;
        }

        else
        {
            //send next time loop frame
            time1_ = rclcpp::Clock().now();  //update time1
            this->send_ipc_loopback_();
        }
    }
}

/* Send RB5 present time add data link time to MCB board */
void turn_on_robot::send_time_to_mcb_(void)
{
    standard_frame_s  set_time_frame(Cmd_SetTime);
    rclcpp::Time time;
    uint32_t sec;
    uint16_t msec;
    uint32_t delta_time;

    if (have_link_time_ != true)
    {
        RCLCPP_ERROR(this->get_logger(), "Link_time error \n");
        return;
    }

    time = rclcpp::Clock().now();
    delta_time = (uint16_t)link_time_;
    sec = (uint32_t)time.seconds();
    msec = (uint16_t)((long)(time.seconds()*1000)-sec*1000);

    sec = (uint32_t)(delta_time/1000) +sec;
    msec = delta_time%1000 + msec;

    set_time_frame.data1 = (sec >> 24) & 0xff;
    set_time_frame.data2 = (sec >> 16)  & 0xff;
    set_time_frame.data3 = (sec >> 8)  & 0xff;
    set_time_frame.data4 = sec & 0xff;
    set_time_frame.data5 = (msec >> 8) & 0xff;
    set_time_frame.data6 = msec & 0xff;
    set_time_frame.check_sum = this->ipc_check_sum_((const uint8_t*) &set_time_frame, STANDARD_FRAME_LEN-2);

    //send frame
    if (this -> ipc_write_(fd, (const uint8_t *)&set_time_frame, STANDARD_FRAME_LEN) > 0)
    {
        //RCLCPP_INFO(this->get_logger(), "Send set_time frame\n");
    }

    else
    {
        RCLCPP_ERROR(this->get_logger(), "Send set_time frame failed\n");
    }
}

/* IPC ping MCB */
void turn_on_robot::send_ipc_loopback_(void)
{
    standard_frame_s time_loop_frame(Cmd_TimeLoop);

    time_loop_frame.check_sum = this->ipc_check_sum_((const uint8_t*) &time_loop_frame, STANDARD_FRAME_LEN-2);

    //send frame
    if (this -> ipc_write_(fd, (const uint8_t *)&time_loop_frame, STANDARD_FRAME_LEN) > 0)
    {
        //RCLCPP_INFO(this->get_logger(), "Send time_loop_frame frame\n");
    }

    else
    {
        RCLCPP_ERROR(this->get_logger(), "Send time_loop_frame frame failed\n");
    }
}

/* parsing get time frame */
void turn_on_robot::parse_gettime_frame_(uint8_t *buff)
{
    struct standard_frame_s *time_frame = (struct standard_frame_s *)buff;
    uint8_t check_sum;
    uint32_t get_sec;
    uint16_t get_msec;
    double mcb_time_msec;
    rclcpp::Time time;

    //check cmd
    if (time_frame->cmd != Cmd_GetTime)
    {
        RCLCPP_ERROR(this->get_logger(), "Parse  gettime_frame cmd failed\n");
    }

    //checksum verify
    check_sum = this->ipc_check_sum_((const uint8_t*) time_frame, STANDARD_FRAME_LEN-2);

    if (check_sum != time_frame->check_sum)
    {
        RCLCPP_ERROR(this->get_logger(), "Parse  gettime_frame check_sum failed\n");

        return;
    }

    //get mcb time
    get_sec = ((time_frame->data1 << 24) | (time_frame->data2 << 16) |
               (time_frame->data3 << 8) |time_frame->data4);
    get_msec = ((time_frame->data5 << 8) | (time_frame->data6));

    time = rclcpp::Clock().now();
    mcb_time_msec = (time.seconds() - get_sec);
    mcb_time_msec = mcb_time_msec *1000 - get_msec;

    //RCLCPP_INFO(this->get_logger(), "@@@Get RB5 & MCB delta time msec='%f'\n",mcb_time_msec);

    if (std::abs(mcb_time_msec - link_time_) > MCB_TIME_OFFSET )
    {
        this->trigger_time_sync_();
    }
}

/* send request time frame to MCB */
void turn_on_robot::request_mcb_time_(void)
{
    standard_frame_s request_time_frame(Cmd_GetTime);

    //RCLCPP_INFO(this->get_logger(), "Debug Time get MCB time \n");
    request_time_frame.check_sum = this->ipc_check_sum_((const uint8_t*) &request_time_frame, STANDARD_FRAME_LEN-2);

    //send frame
    if (this -> ipc_write_(fd, (const uint8_t *)&request_time_frame, STANDARD_FRAME_LEN) > 0)
    {
        //RCLCPP_INFO(this->get_logger(), "Send request_time frame\n");
    }

    else
    {
        RCLCPP_ERROR(this->get_logger(), "Send request_time_frame failed\n");
    }
}

void turn_on_robot::trigger_time_sync_(void)
{
    //RCLCPP_INFO(this->get_logger(), "Enter trigger_time_sync loop");
    if (is_time_syncing_ == true)
    {
        //time is syncing, so, just return.
        time1_ = rclcpp::Clock().now();
        this->send_ipc_loopback_(); //to solve loopback frame lost in MCB side.

        return;
    }

    /* start time sync */
    is_time_syncing_ = true;
    have_link_time_ = false;
    delta_time_.clear();
    loop_num_ = TIME_LOOP_NUM;
    //RCLCPP_INFO(this->get_logger(), "Trigger time sync\n");
    time1_ = rclcpp::Clock().now();
    this->send_ipc_loopback_();
}

/* send speed frame to MCB */
void turn_on_robot::send_speed_to_mcb_(float vx, float vz)
{
    standard_frame_s speed_frame(Cmd_SpeedControl);
    int16_t speed_x = vx*1000;
    int16_t speed_z = vz*1000;

    //send frame
    speed_frame.data1 = (speed_x >> 8) & 0xff;
    speed_frame.data2 = speed_x & 0xff;
    speed_frame.data3 = 0x00;
    speed_frame.data4 = 0x00;
    speed_frame.data5 = (speed_z >> 8) & 0xff;
    speed_frame.data6 = speed_z & 0xff;
    speed_frame.check_sum = this->ipc_check_sum_((const uint8_t*) &speed_frame, STANDARD_FRAME_LEN-2);

    if (this -> ipc_write_(fd, (const uint8_t *)&speed_frame, STANDARD_FRAME_LEN) > 0)
    {
        //RCLCPP_INFO(this->get_logger(), "Send speed frame\n");
    }

    else
    {
        RCLCPP_ERROR(this->get_logger(), "Send speed frame failed\n");
    }
}

bool turn_on_robot::send_mode_switch_to_mcb_(int mode)
{
    standard_frame_s speed_frame(CMD_CONTROL_MODE_SWITCH);

    //send frame
    speed_frame.data1 = mode & 0xff;
    speed_frame.check_sum = this->ipc_check_sum_((const uint8_t*) &speed_frame, STANDARD_FRAME_LEN-2);

    if (this -> ipc_write_(fd, (const uint8_t *)&speed_frame, STANDARD_FRAME_LEN) > 0)
    {
        //RCLCPP_INFO(this->get_logger(), "Send control mode switch %d\n", mode);
    }

    else
    {
        RCLCPP_ERROR(this->get_logger(), "Send control mode failed\n");

        return false;
    }

    return true;
}

bool turn_on_robot::send_pos_distance_to_mcb_(float pos_x)
{
    standard_frame_s speed_frame(CMD_POSITION_SET);
    int16_t p_x = pos_x*1000;

    //send frame
    speed_frame.data1 = (p_x >> 8) & 0xff;
    speed_frame.data2 = p_x & 0xff;
    speed_frame.check_sum = this->ipc_check_sum_((const uint8_t*) &speed_frame, STANDARD_FRAME_LEN-2);

    if (this -> ipc_write_(fd, (const uint8_t *)&speed_frame, STANDARD_FRAME_LEN) > 0)
    {
        //RCLCPP_INFO(this->get_logger(), "Send pos x %.3f\n", pos_x);
    }

    else
    {
        RCLCPP_ERROR(this->get_logger(), "Send pos x failed\n");

        return false;
    }

    return true;
}

bool turn_on_robot::send_pos_angle_to_mcb_(float pos_z)
{
    standard_frame_s speed_frame(CMD_ANGLE_SET);
    int16_t p_z = pos_z*1000;

    //send frame
    speed_frame.data1 = (p_z >> 8) & 0xff;
    speed_frame.data2 = p_z & 0xff;
    speed_frame.check_sum = this->ipc_check_sum_((const uint8_t*) &speed_frame, STANDARD_FRAME_LEN-2);

    if (this -> ipc_write_(fd, (const uint8_t *)&speed_frame, STANDARD_FRAME_LEN) > 0)
    {
        //RCLCPP_INFO(this->get_logger(), "Send pos z %.3f\n", pos_z);
    }

    else
    {
        RCLCPP_ERROR(this->get_logger(), "Send pos z failed\n");

        return false;
    }

    return true;
}

/* parsing odometry frame and get speed_x,speed_z */
void turn_on_robot::parse_odom_frame_(uint8_t *buff)
{
    struct extend_frame_s *odom_frame = (struct extend_frame_s *)buff;
    float robot_vx,robot_vz;
    double frame_timestamp;
    uint8_t check_sum;
    uint32_t get_sec;
    uint16_t get_msec;
    int16_t vx,vz;
    static int i;

    //check cmd
    if (odom_frame->cmd != Cmd_Odom)
    {
        RCLCPP_ERROR(this->get_logger(), "Parse  odom_frame cmd failed\n");
    }

    //checksum verify
    check_sum = this->ipc_check_sum_((const uint8_t*) odom_frame, EXTEND_FRAME_LEN-2);
    if (check_sum != odom_frame->check_sum)
    {
        RCLCPP_ERROR(this->get_logger(), "Parse  gettime_frame check_sum failed\n");
    }

  //get time stamp
    get_sec = ((odom_frame->data1 << 24) | (odom_frame->data2 << 16) |
               (odom_frame->data3 << 8) | odom_frame->data4);
    get_msec = ((odom_frame->data5 << 8) | (odom_frame->data6));

    frame_timestamp = (double)get_sec + (double)(get_msec)/1000;
    //get speed
    vx = (odom_frame->data7 << 8) | odom_frame->data8;
    vz = (odom_frame->data11 << 8) | odom_frame->data12;
    robot_vx = (float)vx/1000;
    robot_vz = (float)vz/1000;

    //RCLCPP_INFO(this->get_logger(), "@@@@@@@@@@@@Debug Get vx ='%d' vz = '%d' data11 %d data12 %d\n",vx,vz,odom_frame->data11,odom_frame->data12);
    //RCLCPP_INFO(this->get_logger(), "@@@@@@@@@@@@Debug Get speedx ='%f' speedz = '%f' ,timestamp =%f\n",robot_vx,robot_vz,frame_timestamp);
    if(i++ % 20 == 0)
    {
        //RCLCPP_INFO(this->get_logger(), "timestamp:%f vx=%f vz=%f\n",frame_timestamp, robot_vx,robot_vz);
    }

    //publish odom
    this->publish_odom_velocity_mode_(robot_vx,robot_vz,frame_timestamp);
}

void turn_on_robot::parse_pos_odom_frame_(uint8_t *buff)
{
    struct extend_frame_s *odom_frame = (struct extend_frame_s *)buff;
    float robot_px,robot_pz;
    double frame_timestamp;
    uint8_t check_sum;
    uint32_t get_sec;
    uint16_t get_msec;
    int px,pz;
    bool target_reached;
    static int i;

    //check cmd
    if (odom_frame->cmd != CMD_POSITION_ODOM)
    {
        RCLCPP_ERROR(this->get_logger(), "Parse pos odom_frame cmd failed\n");
    }

    //checksum verify
    check_sum = this->ipc_check_sum_((const uint8_t*) odom_frame, EXTEND_FRAME_LEN-2);
    if (check_sum != odom_frame->check_sum)
    {
        RCLCPP_ERROR(this->get_logger(), "Parse  pos odom check_sum failed\n");
    }

    //get time stamp
    get_sec = ((odom_frame->data1 << 24) | (odom_frame->data2 << 16) |
               (odom_frame->data3 << 8) | odom_frame->data4);
    get_msec = ((odom_frame->data5 << 8) | (odom_frame->data6));

    frame_timestamp = (double)get_sec + (double)(get_msec)/1000;
    //get speed
    px = (odom_frame->data7 << 24) | (odom_frame->data8 << 16) | (odom_frame->data9 << 8) | odom_frame->data10;
    pz = (odom_frame->data11 << 24) | (odom_frame->data12 << 16) | (odom_frame->data13 << 8) | odom_frame->data14;
    robot_px = (float)px/1000;
    robot_pz = (float)pz/1000;

    target_reached = odom_frame->data15;

    if(i++ % 20 == 0)
    {
        //RCLCPP_INFO(this->get_logger(), "timestamp:%f reach:%d px=%f pz=%f\n",frame_timestamp,target_reached, robot_px,robot_pz);
    }

    //RCLCPP_INFO(this->get_logger(), "@@@@@@@@@@@@Debug Get speedx ='%f' speedz = '%f' ,timestamp =%f\n",robot_px,robot_pz,frame_timestamp);

    //publish odom
    this->publish_odom_position_mode_(robot_px,robot_pz,frame_timestamp);
}

/* parameters download to mcb */

void turn_on_robot::send_parameter_to_mcb_(int subcmd, int16_t data)
{
    standard_frame_s speed_frame(CMD_PARAMETER_DOWNLOAD);

    switch (subcmd)
    {
        case CAR_TYPE:
            speed_frame.reserved = CMD_CAR_TYPE_SET;
            speed_frame.data1 = data & 0xff;
            break;

        case VX_MAX:
            speed_frame.reserved = CMD_MAX_VX_SET;
            speed_frame.data1 = (data >> 8) & 0xff;
            speed_frame.data2 = data & 0xff;
            break;

        case VX_POS_MAX:
            speed_frame.reserved = CMD_POS_MAX_VX_SET;
            speed_frame.data1 = (data >> 8) & 0xff;
            speed_frame.data2 = data & 0xff;
            break;

        case VZ_MAX:
            speed_frame.reserved = CMD_MAX_VZ_SET;
            speed_frame.data1 = (data >> 8) & 0xff;
            speed_frame.data2 = data & 0xff;
            break;

        case VZ_POS_MAX:
            speed_frame.reserved = CMD_POS_MAX_VZ_SET;
            speed_frame.data1 = (data >> 8) & 0xff;
            speed_frame.data2 = data & 0xff;
            break;

        case RC_ENABLE:
            speed_frame.reserved = CMD_ENABLE_RC;
            speed_frame.data1 = data & 0xff;
            break;

        case PARAM_DONE:
            speed_frame.reserved = CMD_PARAMETER_DONE;
            break;
    }

    //send frame
    speed_frame.check_sum = this->ipc_check_sum_((const uint8_t*) &speed_frame, STANDARD_FRAME_LEN-2);

    if (this -> ipc_write_(fd, (const uint8_t *)&speed_frame, STANDARD_FRAME_LEN) > 0)
    {
        //RCLCPP_INFO(this->get_logger(), "Send parameter subcmd %d data %d\n", subcmd, data);
    }

    else
    {
        RCLCPP_ERROR(this->get_logger(), "Send parameter frame failed\n");
    }
}

void turn_on_robot::time_sync_handler_(void)
{
    static int i = 0;
    int idx;
    int stat;

    if(parameter_download_stat == STATE_WAIT && init_stat == true)
    {
        return;
    }

    for (idx = STATE_CAR_TYPE; idx < STATE_TIME_SYNC; idx++)
    {
        if(parameter_download_stat == idx && init_stat == true)
        {
            if (car_config[idx-STATE_CAR_TYPE].update == true)
            {
                send_parameter_to_mcb_(idx-STATE_CAR_TYPE, car_config[idx-STATE_CAR_TYPE].data);
                car_config[idx-STATE_CAR_TYPE].cnt++;

                if(car_config[idx-STATE_CAR_TYPE].cnt > 2) //retry 2 times if not ack
                {
                    stat = parameter_download_stat + 1;
                    parameter_download_stat = ROS_PARA_DOWNLOAD_STATE(stat);
                }
            }

            else
            {
                stat = parameter_download_stat + 1;
                parameter_download_stat = ROS_PARA_DOWNLOAD_STATE(stat);

            }

            return;
        }
    }

    if(parameter_download_stat == STATE_TIME_SYNC)
    {
        if (init_stat == true)
        {
            init_stat = false;
        }

        if (i++ % 5 == 0)
        {
            this->request_mcb_time_();
        }
    }
}

void turn_on_robot::update_param_state_(uint8_t subcmd)
{
    switch (subcmd)
    {
        case CMD_CAR_TYPE_SET:
            parameter_download_stat = STATE_MAX_VX;
            break;

        case CMD_MAX_VX_SET:
            parameter_download_stat = STATE_MAX_VZ;
            break;

        case CMD_MAX_VZ_SET:
            parameter_download_stat = STATE_POS_MAX_VX;
            break;

        case CMD_POS_MAX_VX_SET:
            parameter_download_stat = STATE_POS_MAX_VZ;
            break;

        case CMD_POS_MAX_VZ_SET:
            parameter_download_stat = STATE_ENABLE_RC;
            break;

        case CMD_ENABLE_RC:
            parameter_download_stat = STATE_PARA_DONE;
            break;

        case CMD_PARAMETER_DONE:
            parameter_download_stat = STATE_TIME_SYNC;
            break;
    }
}

/* polling check QRC if have data */
void turn_on_robot::get_ipc_frame_(void)
{
    uint8_t buffer[EXTEND_FRAME_LEN];
    uint8_t frame_header;
    uint8_t frame_len;
    uint8_t command;
    uint8_t rec_data_len;
    //bool ros::Duration::sleep()
    //ros::Duration(0.5).sleep(); // sleep for half a second

    while (thread_running_)
    {
        memset(buffer, 0, sizeof(buffer));
        frame_header = 0;
        //RCLCPP_INFO(this->get_logger(), "Enter get_ipc_frame loop");

        /*  get right frame header   */
        if (this->ipc_read_(fd, &frame_header,1))
        {
            frame_len = 0;

            switch (frame_header)
            {
                case STANDARD_FRAME_HEADER:
                    frame_len = STANDARD_FRAME_LEN;
                    break;

                case EXTEND_FRAME_HEADER:
                    frame_len = EXTEND_FRAME_LEN;
                    break;

                default:
                    continue;
            }

            if (frame_len > 0)
            {
                //read the full frame;
                buffer[0] = frame_header;
                rec_data_len = this->ipc_read_(fd, &buffer[1],frame_len-1);

                if (rec_data_len < (frame_len -1 ))
                {
                    RCLCPP_ERROR(this->get_logger(), "Debug receive command rec_data_len_1=%d",rec_data_len);
                    std::this_thread::sleep_for(std::chrono::microseconds(200));
                    rec_data_len = this->ipc_read_(fd, &buffer[1+rec_data_len],frame_len-1-rec_data_len) + rec_data_len;
                }

                if ((frame_len -1 ) == rec_data_len)
                {
                    //have read the full frame and parse the frame
                    command = buffer[1];

                    switch (command)
                    {
                        case Cmd_TimeLoop:  //deal with time loop.
                            parse_mcb_time_loop_(buffer);
                            break;

                        case Cmd_RequestTimeSync: //need to trigger time sync
                            trigger_time_sync_();
                            break;

                        case Cmd_GetTime: //parse MCB timebase
                            parse_gettime_frame_(buffer);
                            break;

                        case Cmd_ChargStatus:
                            break;

                        case Cmd_Odom:
                            parse_odom_frame_(buffer);
                            break;

                        case CMD_POSITION_ODOM:
                            parse_pos_odom_frame_(buffer);
                            break;

                        case Cmd_ExceptionStatus:
                            break;

                        case Cmd_IMU:
                            break;

                        case CMD_RESET_STATUS:
                            parameter_download_stat = STATE_CAR_TYPE;
                            init_stat = true;
                            //RCLCPP_INFO(this->get_logger(), "receive mcb reset!\n");
                            break;

                        case CMD_PARAMETER_DOWNLOAD:
                            if (init_stat == true)
                            {
                                update_param_state_(buffer[2]);
                            }
                            break;

                        case CMD_CONTROL_MODE_STATUS:
                            //RCLCPP_INFO(this->get_logger(), "control mode %d result %d\n", buffer[3], buffer[2]);
                            break;

                        default:
                            RCLCPP_ERROR(this->get_logger(), "command failed @@0x%x\n",command);
                            continue;
                    }
                }

                else
                {
                    RCLCPP_ERROR(this->get_logger(), "Debug receive frame len error ");
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::microseconds(10));
    }
}

void turn_on_robot::reset_mcb(void)
{
    int ret;

    ret = qrc_mcb_reset(QRC_GPIOCHIP, QRC_RESETGPIO);
    //RCLCPP_INFO(this->get_logger(),"qti_robot_amr reset mcb %d", ret);
    std::this_thread::sleep_for(std::chrono::seconds(18));  // MCU loader wait 15s + delta 3s
}

/* create ipc thread and time sync timer */
bool turn_on_robot::init(void)
{
    char buffer[CAR_CHAR_LEN] = {0};
    char *pch;
    char *config_data;

    //open qrc
    fd = qrc_udriver_open(QRC_FD);

    if(fd > 0)
    {
        //RCLCPP_INFO(this->get_logger(),"qti_robot_amr qrc port opened");
    }

#ifdef ODOM_DATA_TEST
    ofs_odom_f_.open("odom.txt", ios::out);
#endif

    ifs_config_f_.open("/etc/car.conf", ios::in);

    while (ifs_config_f_.is_open()&&!ifs_config_f_.eof())
    {
        ifs_config_f_.getline(buffer, CAR_CHAR_LEN);
        //RCLCPP_INFO(this->get_logger(),"car config is %s", buffer);
        for (int i = 0; i < CAR_PARAMETER_NUM; i++)
        {
            pch = strstr(buffer, car_config[i].name);

            if (pch != NULL)
            {
                config_data = pch + strlen(car_config[i].name)+1;
                car_config[i].data = atoi(config_data);
                car_config[i].update = true;
                RCLCPP_INFO(this->get_logger(),"config name is %s, data is %d, update %d",
                            car_config[i].name, car_config[i].data, car_config[i].update);
            }
        }
    }

    reset_mcb();

    timer_sync_ = this->create_wall_timer(1s, std::bind(&turn_on_robot::time_sync_callback, this));

    // create read thread;
    thread_mc_ipc_ = std::make_shared<std::thread>(std::mem_fn(&turn_on_robot::get_ipc_frame_), this);
    //timer_sync_ = this->create_wall_timer(15s,&turn_on_robot::time_sync);
    // timer_sync_ = this->create_wall_timer(15s, std::bind(&turn_on_robot::time_sync_callback, this));
}
