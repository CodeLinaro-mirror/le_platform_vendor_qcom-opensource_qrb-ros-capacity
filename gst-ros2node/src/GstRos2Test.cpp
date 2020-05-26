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

#include <unistd.h>
#include <time.h>
#include "gst-ros2node/GstRos2Common.h"
#include "gst-ros2node/GstRos2Msg.h"

static const char g_usageStr[] =
"Usage: gst-ros2test                                                               \n"
"                                                                                  \n"
"set:(start or update camera)                                                      \n"
"[ex.]set:pipelineId=0,cameraSource=v4l2src,cameraId=0,width=1920,height=1080,\
format=YUY2,fps=5,publishFreq=1,dumpFreq=0,logLevel=3                              \n"
"[ex.]set:pipelineId=1,cameraSource=qtiqmmfsrc,cameraId=0,width=1920,height=1080,\
format=NV12,fps=30,publishFreq=1,dumpFreq=0,logLevel=3                             \n"
"[ex.]set:pipelineId=2,cameraSource=qtiqmmfsrc,cameraId=1,width=1280,height=720,\
format=NV12,fps=30,publishFreq=1,dumpFreq=0,logLevel=3                             \n"
"      @pipelineId:   Pipeline Index                                               \n"
"                     - N (0 ~ MAX)                                                \n"
"      @cameraSource: Type of image source plugin                                  \n"
"                     - v4l2src                                                    \n"
"                     - qtiqmmfsrc                                                 \n"
"      @cameraId:     Camera Index                                                 \n"
"                     - N (0 ~ MAX)                                                \n"
"      @width:        Image width                                                  \n"
"                     - N (pixels)                                                 \n"
"      @height:       Image height                                                 \n"
"                     - N (pixels)                                                 \n"
"      @format:       Image format                                                 \n"
"                     - YUY2                                                       \n"
"                     - NV12                                                       \n"
"                     - RGB (TBD)                                                  \n"
"      @fps:          Frames Per Second                                            \n"
"                     - N (fps)                                                    \n"
"      @publishFreq:  Image publish interval                                       \n"
"                     - 0 (disable publish)                                        \n"
"                     - N (>=1)                                                    \n"
"      @dumpFreq:     Image dump interval in ros2node (optional)                   \n"
"                     - 0 (disable dump)                                           \n"
"                     - N (>=1)                                                    \n"
"      @logLevel:     GST log level (optional)                                     \n"
"                     - N (1 ~ 5)                                                  \n"
"                                                                                  \n"
"get:(get capability) - TBD                                                        \n"
"[ex.]get:pipelineId=0,cameraSource=qtiqmmfsrc,cameraId=0                          \n"
"      @pipelineId:   Pipeline Index                                               \n"
"                     - N (0 ~ MAX)                                                \n"
"      @cameraSource: Type of image source plugin                                  \n"
"                     - v4l2src                                                    \n"
"                     - qtiqmmfsrc                                                 \n"
"      @cameraId:     Camera Identity                                              \n"
"                     - N (0 ~ MAX)                                                \n"
"                                                                                  \n"
"stop:(stop streaming)                                                             \n"
"[ex.]stop:pipelineId=0                                                            \n"
"      @pipelineId:   Pipeline Index                                               \n"
"                     - N (0 ~ MAX)                                                \n"
"                                                                                  \n"
"dump:(dump images in test application)                                            \n"
"[ex.]dump                                                                         \n"
"                                                                                  \n"
"exit:(exit application)                                                           \n"
"[ex.]exit                                                                         \n"
;

#define S2NS(s) (s * 1000000000LL)
static int g_dumpNum     = 0;
static volatile int64_t 	  g_lastFpstime[MAX_GST_ROS2_PIPELINES];
static volatile unsigned int  g_lastFrameCount[MAX_GST_ROS2_PIPELINES];

static void DumpFrameToFile(GstRos2Frame *frame)
{
    unsigned char* bufData = frame->data;
    int bufSize            = frame->info.size;

    char fname[256];

    snprintf(fname, sizeof(fname), "/data/misc/ros2/test_[%dx%d]_[%dx%d]_cam[%d]_id[%d-%d].%s",
        frame->info.width,
        frame->info.height,
        frame->info.stride,
        frame->info.slice,
        frame->info.cameraId,
        frame->info.pipelineId,
        frame->info.frameId,
        GetFileType((GstRos2Fmt)frame->info.format));

    GSTROS2_PRINT("DumpFrameToFile: %s", fname);

    FILE *fd = fopen (fname, "wb");
    fwrite(bufData, bufSize, 1, fd);
    fclose(fd);
    fd = NULL;
}

static void showFPS(GstRos2Frame *frame)
{
    int pipelineId = frame->info.pipelineId;

    struct timespec time;
    time.tv_sec = time.tv_nsec = 0;
    clock_gettime(CLOCK_MONOTONIC, &time);
    int64_t now = S2NS(time.tv_sec) + time.tv_nsec;

    volatile int64_t diff = now - g_lastFpstime[pipelineId];
    if (diff > S2NS(5)) {
        double fps = (((double)(frame->info.frameId - g_lastFrameCount[pipelineId])) *
                     (double)(S2NS(1))) / (double)diff;
        GSTROS2_PRINT("Pipeline %d, Camera %d, [%u] x [%u], PROFILE_PREVIEW_FRAMES_PER_SECOND: %.4f, frameNumber %u",
            frame->info.pipelineId,
            frame->info.cameraId,
            frame->info.width,
            frame->info.height,
            fps,
            frame->info.frameId);
        g_lastFpstime[pipelineId] = now;
        g_lastFrameCount[pipelineId] = frame->info.frameId;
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
            if (atoi(key.c_str()) == (int)getpid())
            {
                GSTROS2_PRINT("GstRos2MsgStr: %s", msgStr.c_str());
            }

            break;
        }
        case GstRos2MsgImg:
        {
            GstRos2Frame *frame = (GstRos2Frame *)msg.data;
            showFPS(frame);
            if (g_dumpNum > 0)
            {
                g_dumpNum--;
                DumpFrameToFile(frame);
            }

            break;
        }
        default:
        {
            GSTROS2_PRINT("MsgNotify: invalid type %d", msg.type);
            break;
        }
    }
}

void* PublishThread(void *data)
{
    GSTROS2_PRINT("start");

    PthreadInfo *pme = (PthreadInfo*) (data);
    GstRos2Msg* ros2Msg = (GstRos2Msg*) pme->prvData;
    if (NULL == ros2Msg) {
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

    char message[256];
    int key = (int)getpid();
    std::string cmd;
    while (true == pme->isRunning)
    {
        printf("Please enter cmd:\n\n");
        if (!std::getline(std::cin, cmd)) {
            GSTROS2_PRINT("Failed to getline!\n");
            continue;
        };

        if (cmd == "dump")
        {
            g_dumpNum = 3;
            continue;
        }
        else if (cmd == "exit")
        {
            exit(0);
        }
        else if (cmd != "")
        {
            int32_t id = GetPipelineId(cmd);
            if (id >= 0 && id < MAX_GST_ROS2_MSG_NUM)
            {
                // TODO: The block is just for set cmd
                GstRos2MsgTopic topicImg =
                {
                    GstRos2MsgDirectionListen,
                    (uint32_t)id,
                    GstRos2MsgImg,
                };
                snprintf((char*)topicImg.topicName, sizeof(topicImg.topicName),
                    GST_ROS2_TOPIC_IMG, topicImg.directionIdx);
                // ros2Msg will skip the same topic
                ros2Msg->RegisterMsgNotify(topicImg, MsgNotify);
                g_lastFpstime[id]    = 0;
                g_lastFrameCount[id] = 0;
            }
            snprintf(message, sizeof(message),
                                "[%d]%s", key, cmd.c_str());
            GstRos2Msg::PublishSentence(message, 0, ros2Msg);
        }
    }

    GSTROS2_PRINT("exit");

    return NULL;
}

int main (int argc, char **argv)
{
    if (getopt(argc, argv, "h") == 'h')
    {
        GSTROS2_PRINT("%s", g_usageStr);
        exit(0);
    }

    GSTROS2_PRINT("GST Ros2 Test APP is Running...");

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
    int ret = pthread_create(&publishThread.pid,
                             NULL,
                             PublishThread,
                             (void *)&publishThread);
    if (ret)
    {
        GSTROS2_ERR("Error: create thread failed!");
        return ret;
    }

    // spin will block until work comes in, execute work as it becomes available, and keep blocking.
    // It will only be interrupted by Ctrl-C
    rclcpp::spin(ros2Node);

    if (ros2Msg)
    {
        ros2Msg->Destroy();
        ros2Msg = NULL;
    }

    publishThread.isRunning = false;
    //pthread_join(publishThread.pid, NULL);

    rclcpp::shutdown();

    return 0;
}
