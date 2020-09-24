/*
* Copyright (c) 2020, The Linux Foundation. All rights reserved.
*
* Redistribution and use in source and binary forms, with or without
* modification, are permitted provided that the following conditions are
* met:
*     * Redistributions of source code must retain the above copyright
*       notice, this list of conditions and the following disclaimer.
*     * Redistributions in binary form must reproduce the above
*       copyright notice, this list of conditions and the following
*       disclaimer in the documentation and/or other materials provided
*       with the distribution.
*     * Neither the name of The Linux Foundation nor the names of its
*       contributors may be used to endorse or promote products derived
*       from this software without specific prior written permission.
*
* THIS SOFTWARE IS PROVIDED "AS IS" AND ANY EXPRESS OR IMPLIED
* WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT
* ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS
* BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
* CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
* SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
* BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
* WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
* OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
* IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*/

#include <signal.h>
#include "gst-ros2node/GstRos2Common.h"
#include "gst-ros2node/GstRos2Config.h"
#include "gst-ros2node/GstRos2Msg.h"

static const char g_usageStr[] =
"------------------------------------------------------------------------------------------------\n"
"Usage: gst-ros2test                                                                             \n"
"                                                                                                \n"
"------------------------------------------------------------------------------------------------\n"
"set:(start or update camera)                                                                    \n"
"[Ex]                                                                                            \n"
"set:pipelineId=0,cameraSource=v4l2src,cameraId=0,width=1920,height=1080,format=YUY2,fps=5       \n"
"set:pipelineId=1,cameraSource=qtiqmmfsrc,cameraId=0,width=1920,height=1080,format=NV12,fps=30   \n"
"set:pipelineId=2,cameraSource=qtiqmmfsrc,cameraId=1,width=1280,height=720,format=NV12,fps=30    \n"
"set:pipelineId=3,cameraSource=qtiqmmfsrc,cameraId=2,width=1928,height=1208,format=NV12,fps=30   \n"
"set:pipelineId=4,cameraSource=qtiqmmfsrc,cameraId=3,width=1928,height=1208,format=NV12,fps=30   \n"
"[params]                                                                                        \n"
"      @pipelineId:   Pipeline Index                                                             \n"
"                     - N (0 ~ MAX:4)                                                            \n"
"      @cameraSource: Type of image source plugin                                                \n"
"                     - v4l2src (/dev/videoX is decided by cameraId)                             \n"
"                     - qtiqmmfsrc                                                               \n"
"      @cameraId:     Camera Index                                                               \n"
"                     - N (0 ~ MAX:4)                                                            \n"
"      @width:        Image width                                                                \n"
"                     - N (pixels)                                                               \n"
"      @height:       Image height                                                               \n"
"                     - N (pixels)                                                               \n"
"      @format:       Image format                                                               \n"
"                     - YUY2                                                                     \n"
"                     - NV12                                                                     \n"
"                     - mono8 (no blanking, suitable for rviz2)                                  \n"
"                     - rgb8  (no blanking, suitable for rviz2)                                  \n"
"                     - RAW[bpp]/[color_filter]                                                  \n"
"                       RAW10/bggr                                                               \n"
"                       RAW10/rggb                                                               \n"
"                       RAW10/gbrg                                                               \n"
"                       RAW10/grbg                                                               \n"
"                       RAW10/mono                                                               \n"
"      @fps:          Frames Per Second                                                          \n"
"                     - N (fps)                                                                  \n"
"      @memSave:      Memory save mode for image publish (optional)                              \n"
"                     - 0 (disable, default)                                                     \n"
"                     - 1 (enable inter-process shared memory)                                   \n"
"      @publishFreq:  Image publish per [publishFreq]  (optional)                                \n"
"                     - 0 (disable publish)                                                      \n"
"                     - N (>=1)                                                                  \n"
"      @latencyType:  Select latency calculation type (optional)                                 \n"
"                     - 0 (shutter latency)                                                      \n"
"                     - 1 (distribute latency)                                                   \n"
"      @logLevel:     GST log level (optional)                                                   \n"
"                     - N (1 ~ 7)                                                                \n"
"------------------------------------------------------------------------------------------------\n"
"stop:(stop streaming)                                                                           \n"
"[Ex]                                                                                            \n"
"stop:pipelineId=0                                                                               \n"
"[params]                                                                                        \n"
"      @pipelineId:   Pipeline Index                                                             \n"
"                     - N (0 ~ MAX:4)                                                            \n"
"------------------------------------------------------------------------------------------------\n"
"dump:(dump images in test application)                                                          \n"
"[Ex]                                                                                            \n"
"dump: pipelineId=0,dumpFreq=1,dumpNum=3                                                         \n"
"[params]                                                                                        \n"
"      @pipelineId:   Pipeline Index                                                             \n"
"                     - N (0 ~ MAX:4)                                                            \n"
"      @dumpFreq:     Image dump per [dumpFreq]                                                  \n"
"                     - N (>=1)                                                                  \n"
"      @dumpNum:      Numbers of frames to dump                                                  \n"
"                     - N (>=1)                                                                  \n"
"------------------------------------------------------------------------------------------------\n"
"exit:(exit application)                                                                         \n"
"[Ex]                                                                                            \n"
"exit                                                                                            \n"
"------------------------------------------------------------------------------------------------\n"
;

static int32_t g_dumpFreq[MAX_GST_ROS2_PIPELINES] = {1};
static int32_t g_dumpNum[MAX_GST_ROS2_PIPELINES]  = {0};
static int32_t g_imgCnt[MAX_GST_ROS2_PIPELINES]   = {0};

static void ProcessImage(GstRos2Frame *frame)
{
    if (frame == NULL ||
        frame->info.pipelineId >= MAX_GST_ROS2_PIPELINES)
    {
        GSTROS2_ERR("invalid params");
        return;
    }

    int32_t id = frame->info.pipelineId;

    showFPS(frame);

    g_imgCnt[id]++;
    if ((g_imgCnt[id] % g_dumpFreq[id] == 0) &&
        (g_dumpNum[id] > 0))
    {
        g_dumpNum[id]--;
        DumpFrameToFile(frame, "Test");
    }
}

static void MsgNotify(GstRos2MsgPkg msg)
{
    if (msg.data == NULL)
    {
        GSTROS2_ERR("invalid params");
        return;
    }

    switch (msg.type)
    {
        case GstRos2MsgStr:
        {
            std::string key;
            std::string msgStr((const char *)msg.data);
            std::string::size_type pos_s = msgStr.find('[');
            std::string::size_type pos_e = msgStr.find(']');
            if (pos_s != msgStr.npos && pos_e != msgStr.npos)
            {
                key    = msgStr.substr(pos_s + 1, pos_e - 1);
                msgStr = msgStr.substr(pos_e + 1, msgStr.size());
            }

            if (key == "")
            {
                GSTROS2_INFO("Recv broadcast: %s", msgStr.c_str());
            }
            else if (atoi(key.c_str()) == (int32_t)getpid())
            {
                GSTROS2_INFO("Recv: %s", msgStr.c_str());
            }

            break;
        }
        case GstRos2MsgImg:
        {
            ProcessImage((GstRos2Frame *)msg.data);

            break;
        }
        default:
        {
            GSTROS2_ERR("MsgNotify: invalid type %d", msg.type);
            break;
        }
    }
}

static bool ProcessInputCmd(GstRos2Msg* ros2Msg, int32_t key, std::string &order)
{
    bool keepRunning = true;
    std::string cmd;
    char message[256];

    if (ros2Msg == NULL)
    {
        keepRunning = false;
        return keepRunning;
    }

    if (order == "")
    {
        return keepRunning;
    }

    std::string::size_type pos = order.find(':');
    cmd = order.substr(0, pos);
    switch (GstRos2Config::ParseCmd((char *) cmd.c_str()))
    {
        case GstRos2CmdDump:
        {
            int32_t id = GstRos2Config::GetPipelineId(order);
            if (id < 0 || id >= MAX_GST_ROS2_PIPELINES)
            {
                for (int32_t i = 0; i < MAX_GST_ROS2_PIPELINES; i++)
                {
                    g_dumpFreq[i] = 1;
                    g_dumpNum[i] += 3;
                }
                break;
            }

            g_dumpFreq[id]  = GstRos2Config::GetDumpFreq(order);
            if (g_dumpFreq[id] <= 0)
            {
                g_dumpFreq[id] = 1;
            }
            g_dumpNum[id]  += GstRos2Config::GetDumpNum(order);

            GSTROS2_DBG("dumpFreq[%d]: %d, dumpNum[%d]: %d",
                id, g_dumpFreq[id],
                id, g_dumpNum[id]);

            break;
        }
        case GstRos2CmdExit:
        {
            keepRunning = false;

            /// unlock rclcpp::spin
            raise(SIGINT);
            break;
        }
        case GstRos2CmdSet:
        {
            /// 1. setup master first
            {
                snprintf(message, sizeof(message),
                                    "[%d]%s", key, order.c_str());
                GstRos2Msg::PublishSentence(message, 0, ros2Msg);
            }

            /// 2. Then setup client
            int32_t id = GstRos2Config::GetPipelineId(order);
            if (id >= 0 && id < MAX_GST_ROS2_PIPELINES)
            {
                GstRos2MsgTopic topicImg =
                {
                    GstRos2MsgDirectionListen,
                    (uint32_t)id,
                    GstRos2MsgImg,
                };

                if (GstRos2Config::GetMemSaveMode(order) == GstRos2MemSaveBySharedMem)
                {
                    topicImg.type = GstRos2MsgSharedImg;
                }

                snprintf((char*)topicImg.topicName, sizeof(topicImg.topicName),
                    GST_ROS2_TOPIC_IMG, topicImg.idx);
                // ros2Msg will skip the same topic
                ros2Msg->RegisterMsgNotify(topicImg, MsgNotify);

                g_imgCnt[id] = 0;
            }

            break;
        }
        case GstRos2CmdStop:
        {
            // un-registerMsgNotify
            int32_t id = GstRos2Config::GetPipelineId(order);
            if (id >= 0 && id < MAX_GST_ROS2_PIPELINES)
            {
                GstRos2MsgTopic topicImg =
                {
                    GstRos2MsgDirectionListen,
                    (uint32_t)id,
                    GstRos2MsgImg,
                };

                ros2Msg->RegisterMsgNotify(topicImg, NULL);
            }

            snprintf(message, sizeof(message),
                                "[%d]%s", key, order.c_str());
            GstRos2Msg::PublishSentence(message, 0, ros2Msg);

            break;
        }
        case GstRos2CmdQuery:
        case GstRos2CmdNop:
        default:
        {
            snprintf(message, sizeof(message),
                                "[%d]%s", key, order.c_str());
            GstRos2Msg::PublishSentence(message, 0, ros2Msg);

            break;
        }

    }
    return keepRunning;
}

static void* PublishThread(void *data)
{
    GSTROS2_DBG("start");

    PthreadInfo *pme = (PthreadInfo*) (data);
    GstRos2Msg* ros2Msg = (GstRos2Msg*) pme->prvData;
    if (NULL == ros2Msg)
    {
        GSTROS2_ERR("Get ros2Msg failed");
        return NULL;
    }

    GstRos2MsgTopic topicConfig =
    {
        GstRos2MsgDirectionPublish,
        0,
        GstRos2MsgStr,
        GST_ROS2_TOPIC_CFG
    };
    ros2Msg->AdvertiseTopic(topicConfig);

    int32_t key = (int32_t)getpid();
    std::string order;

    while (true == pme->isRunning)
    {
        printf("Please enter cmd:  \n");
        if (!std::getline(std::cin, order))
        {
            GSTROS2_ERR("Failed to getline!");
            continue;
        }

        pme->isRunning = ProcessInputCmd(ros2Msg, key, order);
    }

    GSTROS2_DBG("exit");

    return NULL;
}

int32_t main (int32_t argc, char **argv)
{
    if (getopt(argc, argv, "h") == 'h')
    {
        GSTROS2_PRINT("%s", g_usageStr);
        exit(0);
    }

    GSTROS2_INFO("GST Ros2 Test APP is Running...");

    rclcpp::init(argc, argv);
    rclcpp::Node::SharedPtr ros2Node = rclcpp::Node::make_shared("GstRos2Test");

    GstRos2MsgCreateInfo info;
    info.ros2Node              = ros2Node;
    GstRos2Msg* ros2Msg        = GstRos2Msg::CreateInstance(&info);
    if (ros2Msg == NULL)
    {
        GSTROS2_ERR("Create GstRos2Msg failed.");
        return -EINVAL;
    }

    GstRos2MsgTopic topicResult =
    {
        GstRos2MsgDirectionListen,
        0,
        GstRos2MsgStr,
        GST_ROS2_TOPIC_RES
    };
    ros2Msg->RegisterMsgNotify(topicResult, MsgNotify);

    PthreadInfo publishThread;
    publishThread.isRunning = true;
    publishThread.prvData = (void*) ros2Msg;

    int32_t ret = pthread_create(&publishThread.pid,
                             NULL,
                             PublishThread,
                             (void *)&publishThread);
    if (ret)
    {
        GSTROS2_ERR("create thread failed!");
        return ret;
    }

    // spin will block until work comes in, execute work as it becomes available, and keep blocking.
    // It will only be interrupted by Ctrl-C
    rclcpp::spin(ros2Node);
    GSTROS2_INFO("exiting");

    publishThread.isRunning = false;
    // need extra '\n' to unblock std::getline if enable pthread_join
    //pthread_join(publishThread.pid, NULL);

    if (ros2Msg)
    {
        ros2Msg->Destroy();
        ros2Msg = NULL;
    }

    rclcpp::shutdown();

    return 0;
}
