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
#ifndef __GST_ROS2_MGR_H__
#define __GST_ROS2_MGR_H__

#include "gst-ros2node/GstRos2Common.h"
#include "gst-ros2node/GstRos2Msg.h"
#include "gst-ros2node/GstRos2PipelineMgr.h"

#define GSTROS2_CONFIG_DIRECTORY "/data/misc/ros2/"

using namespace tinyxml2;
typedef struct _GstRos2MgrCreateInfo
{
    rclcpp::Node::SharedPtr ros2Node;
} GstRos2MgrCreateInfo;

class GstRos2Mgr
{
public:
    GstRos2Mgr(GstRos2MgrCreateInfo *info);
    ~GstRos2Mgr();
    static GstRos2Mgr* CreateInstance(GstRos2MgrCreateInfo *info);
    void Destroy();
    void Run();
    //GstRos2State GetState(int id);

private:
    int Init(GstRos2MgrCreateInfo *info);
    void Deinit();
    GstRos2Cmd ParseCmd(char *cmdStr);
    int ParseCfg(char *cfgStr, GstRos2CamConfig *cfg);
    static void MsgNotify(GstRos2MsgPkg msg, void *cb);
    void ReportResult(char *result);
    int PreLoadConfigure(GstRos2CamConfig* camConfig, uint32_t index);
    int Setup(GstRos2CamConfig* cfg);
    GstRos2PipelineMgr       *m_pGstRos2PipelineMgr;
    GstRos2Msg               *m_pGstRos2Msg;
    GstRos2CamConfig          m_camConfig[MAX_GST_ROS2_PIPELINES];
    GstRos2State              m_state[MAX_GST_ROS2_PIPELINES];
    rclcpp::Node::SharedPtr   m_ros2Node;
};

#endif