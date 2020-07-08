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

#include "gst-ros2node/GstRos2Mgr.h"

GstRos2Mgr::GstRos2Mgr(GstRos2MgrCreateInfo *info)
{
    m_ros2Node            = NULL;
    m_pGstRos2PipelineMgr = NULL;
    m_pGstRos2Msg         = NULL;
    memset(m_camConfig, 0, sizeof(m_camConfig));
    memset(m_state, 0 , sizeof(m_state));
    Init(info);
}

GstRos2Mgr::~GstRos2Mgr()
{
    Deinit();
}

GstRos2Mgr* GstRos2Mgr::CreateInstance(GstRos2MgrCreateInfo *info)
{
    static GstRos2Mgr* gstRos2Mgr = NULL;
    if (gstRos2Mgr == NULL)
    {
        gstRos2Mgr = new GstRos2Mgr(info);
    }
    return gstRos2Mgr;
}

void GstRos2Mgr::Destroy()
{
    delete this;
}

int GstRos2Mgr::Init(GstRos2MgrCreateInfo *info)
{
    m_ros2Node = info->ros2Node;

    {
        GstRos2MsgCreateInfo info;
        memset(&info, 0, sizeof(GstRos2MsgCreateInfo));

        info.ros2Node                 = m_ros2Node;
        m_pGstRos2Msg                 = GstRos2Msg::CreateInstance(&info);
    }

    if (m_pGstRos2Msg)
    {
        void* userData = (void*)m_pGstRos2Msg;
        std::function<void(GstRos2Frame frame, uint32_t topicIdx)> PublishImage =
            [&, userData] (GstRos2Frame frame, uint32_t topicIdx) { GstRos2Msg::PublishImage(frame, topicIdx, userData); };

        GstRos2PipelineMgrCreateInfo info;
        info.mPubilshFrameFunction = PublishImage;

        m_pGstRos2PipelineMgr = GstRos2PipelineMgr::CreateInstance(&info);
    }

    return 0;
}

void GstRos2Mgr::Deinit()
{
    if (m_pGstRos2Msg)
    {
        m_pGstRos2Msg->Destroy();
        m_pGstRos2Msg = NULL;
    }

    if (m_pGstRos2PipelineMgr)
    {
        m_pGstRos2PipelineMgr->DestroyAllPipelines();
        m_pGstRos2PipelineMgr->Destroy();
        m_pGstRos2PipelineMgr = NULL;
    }
}

int GstRos2Mgr::PreLoadConfigure(GstRos2CamConfig* camConfig, uint32_t index)
{
    int         rc = 0;
    bool isQmmfSrc = false;
    if (camConfig == NULL)
    {
        GSTROS2_ERR("invalid params");
        return -EINVAL;
    }

    char fileName[256];
    snprintf(fileName, sizeof(fileName),
        "%s/config_%d.xml", GSTROS2_CONFIG_DIRECTORY, index);

    XMLDocument doc;

    rc = doc.LoadFile(fileName);
    if(rc)
    {
        camConfig->pipelineId         = index;
        camConfig->preStart           = false;
        camConfig->cameraSource       = "v4l2src";
        camConfig->cameraId           = index;
        camConfig->width              = 1920;
        camConfig->height             = 1080;
        camConfig->stride             = 1920;
        camConfig->slice              = 1080;
        camConfig->format             = "YUY2";
        camConfig->fps                = 5;
        camConfig->publishFreq        = 20;
        camConfig->dumpFreq           = 0;
        camConfig->logLevel           = 3;
        GSTROS2_INFO("Warn: No config file for camera %d, rc = %d", index, rc);
        return -ENOENT;
    }

    XMLElement *info = doc.RootElement();
    if (info == NULL)
    {
        GSTROS2_ERR("invaild paramters");
    }

    const char* pipelineId = info->FirstChildElement("pipelineId")->GetText();
    if (pipelineId)
    {
        camConfig->pipelineId = atoi(pipelineId);
    }

    const char* preStart = info->FirstChildElement("preStart")->GetText();
    if (preStart)
    {
        camConfig->preStart = atoi(preStart);
    }

    const char* cameraSource = info->FirstChildElement("cameraSource")->GetText();
    if (cameraSource)
    {
        camConfig->cameraSource = cameraSource;
        if (!strcmp(cameraSource, QMMFSRC))
        {
              isQmmfSrc = true;
        }
    }

    const char* cameraId = info->FirstChildElement("cameraId")->GetText();
    if (cameraId)
    {
        camConfig->cameraId = atoi(cameraId);
        if (camConfig->cameraId < 0 ||
            camConfig->cameraId >= MAX_CAMERA_NUM)
        {
            GSTROS2_ERR("invaild cameraId %d", camConfig->cameraId);
            return -EINVAL;
        }
    }

    const char* width = info->FirstChildElement("width")->GetText();
    if (width)
    {
        camConfig->width = atoi(width);
        camConfig->stride =
            (isQmmfSrc? ALIGN(camConfig->width, ALIGN_WIDTH) : camConfig->width);
    }

    const char* height = info->FirstChildElement("height")->GetText();
    if (height)
    {
        camConfig->height = atoi(height);
        camConfig->slice =
            (isQmmfSrc? ALIGN(camConfig->height, ALIGN_HEIGHT) : camConfig->height);
    }

    const char* format = info->FirstChildElement("format")->GetText();
    if (format)
    {
        camConfig->format = format;
    }

    const char* fps = info->FirstChildElement("fps")->GetText();
    if (fps)
    {
        camConfig->fps = atoi(fps);
    }

    const char* publishFreq = info->FirstChildElement("publishFreq")->GetText();
    if (publishFreq)
    {
        camConfig->publishFreq = atoi(publishFreq);
    }

    const char* dumpFreq = info->FirstChildElement("dumpFreq")->GetText();
    if (dumpFreq)
    {
        camConfig->dumpFreq = atoi(dumpFreq);
    }

    GSTROS2_PRINT("pipelineId %d, preStart %d, cameraSource %s, cameraId %d,"
                  "width %d, height %d, stride %d, slice %d, format %s, fps %d, publishFreq %d,"
                  "dumpFreq %d, logLevel %d",
        camConfig->pipelineId,
        camConfig->preStart,
        camConfig->cameraSource,
        camConfig->cameraId,
        camConfig->width,
        camConfig->height,
        camConfig->stride,
        camConfig->slice,
        camConfig->format,
        camConfig->fps,
        camConfig->publishFreq,
        camConfig->dumpFreq,
        camConfig->logLevel);

    const char* logLevel = info->FirstChildElement("logLevel")->GetText();
    if (logLevel)
    {
        camConfig->logLevel = atoi(logLevel);
    }
    else
    {
        camConfig->logLevel = 3;
    }

    return 0;
}

GstRos2Cmd GstRos2Mgr::ParseCmd(char *cmdStr)
{
    if (cmdStr == NULL)
    {
        GSTROS2_ERR("invalid params");
        return GstRos2CmdNop;
    }

    char* value = NULL;
    char *const token[] = {
        [GstRos2CmdQuery]                  = (char *const)"query",
        [GstRos2CmdSet]                    = (char *const)"set",
        [GstRos2CmdStop]                   = (char *const)"stop",
        NULL
    };

    GSTROS2_PRINT("ParseCmd: %s", cmdStr);
    char cmdId = getsubopt(&cmdStr, token, &value);
    switch(cmdId)
    {
        case GstRos2CmdQuery:
        case GstRos2CmdSet:
        case GstRos2CmdStop:
        {
            GSTROS2_PRINT("cmdId: %d", cmdId);
            break;
        }
        default:
        {
            cmdId = GstRos2CmdNop;
            break;
        }
    }
    return (GstRos2Cmd)cmdId;
}

int GstRos2Mgr::ParseCfg(char *cfgStr, GstRos2CamConfig *cfg)
{
    int rc = 0;
    bool isQmmfSrc = false;

    if (cfgStr == NULL || cfg == NULL)
    {
        GSTROS2_ERR("invalid params");
        return -EINVAL;
    }

    enum {
        PIPELINE_ID,
        CAMEREA_SOURCE,
        CAMERA_ID,
        WIDHT,
        HEIGHT,
        FORMAT,
        FPS,
        PUBLISH_FREQ,
        DUMP_FREQ,
        LOG_LEVEL,
    };

    char *const token[] = {
        [PIPELINE_ID]              = (char *const)"pipelineId",
        [CAMEREA_SOURCE]           = (char *const)"cameraSource",
        [CAMERA_ID]                = (char *const)"cameraId",
        [WIDHT]                    = (char *const)"width",
        [HEIGHT]                   = (char *const)"height",
        [FORMAT]                   = (char *const)"format",
        [FPS]                      = (char *const)"fps",
        [PUBLISH_FREQ]             = (char *const)"publishFreq",
        [DUMP_FREQ]                = (char *const)"dumpFreq",
        [LOG_LEVEL]                = (char *const)"logLevel",
        NULL
    };

    // init config
    {
        cfg->pipelineId   =  0;
        cfg->cameraSource  =  "v4l2src";
        cfg->cameraId      =  0;
        cfg->width         =  1920;
        cfg->height        =  1080;
        cfg->fps           =  5;
        cfg->dumpFreq      =  0;
        cfg->publishFreq   =  0;
        cfg->logLevel      =  3;
    }

    GSTROS2_INFO("ParseCfg: %s", cfgStr);
    char* value = NULL;
    while (*cfgStr != '\0') {
        switch (getsubopt(&cfgStr, token, &value))
        {
            case PIPELINE_ID:
            {
                cfg->pipelineId = atoi(value);

                GSTROS2_DBG("pipelineId: %d", cfg->pipelineId);
                break;
            }
            case CAMEREA_SOURCE:
            {
                cfg->cameraSource = (const char *)(value);
                if (!strcmp(cfg->cameraSource, QMMFSRC))
                {
                      isQmmfSrc = true;
                }

                GSTROS2_DBG("cameraSource: %s", cfg->cameraSource);
                break;
            }
            case CAMERA_ID:
            {
                int cameraId = atoi(value);
                if (cameraId >= 0 && cameraId < MAX_CAMERA_NUM)
                {
                    cfg->cameraId = cameraId;
                }

                GSTROS2_DBG("cameraId: %d", cfg->cameraId);
                break;
            }
            case WIDHT:
            {
                cfg->width = atoi(value);
                cfg->stride =
                    (isQmmfSrc? ALIGN(cfg->width, ALIGN_WIDTH) : cfg->width);

                GSTROS2_DBG("width: %d", cfg->width);
                break;
            }
            case HEIGHT:
            {
                cfg->height = atoi(value);
                cfg->slice =
                    (isQmmfSrc? ALIGN(cfg->height, ALIGN_HEIGHT) : cfg->height);

                GSTROS2_DBG("height: %d", cfg->height);
                break;
            }
            case FORMAT:
            {
                cfg->format = (const char *)(value);
                GSTROS2_DBG("format: %s", cfg->format);
                break;
            }
            case FPS:
            {
                cfg->fps = atoi(value);
                GSTROS2_DBG("fps: %d", cfg->fps);
                break;
            }
            case PUBLISH_FREQ:
            {
                cfg->publishFreq = atoi(value);
                GSTROS2_DBG("publishFreq: %d", cfg->publishFreq);
                break;
            }
            case DUMP_FREQ:
            {
                cfg->dumpFreq = atoi(value);
                GSTROS2_DBG("dumpFreq: %d", cfg->dumpFreq);
                break;
            }
            case LOG_LEVEL:
            {
                cfg->logLevel = atoi(value);
                GSTROS2_DBG("logLevel: %d", cfg->logLevel);
                break;
            }
            default:
            {
                return -EINVAL;
            }
        }
    }

    GSTROS2_INFO("pipelineId %d, preStart %d, cameraSource %s, cameraId %d,"
                  "width %d, height %d, stride %d, slice %d, format %s, fps %d, publishFreq %d,"
                  "dumpFreq %d, logLevel %d",
        cfg->pipelineId,
        cfg->preStart,
        cfg->cameraSource,
        cfg->cameraId,
        cfg->width,
        cfg->height,
        cfg->stride,
        cfg->slice,
        cfg->format,
        cfg->fps,
        cfg->publishFreq,
        cfg->dumpFreq,
        cfg->logLevel);

    return rc;
}

void GstRos2Mgr::MsgNotify(GstRos2MsgPkg msg, void *cb)
{
    if (msg.data == NULL || cb == NULL)
    {
        GSTROS2_ERR("invalid params");
        return;
    }

    char result[256];
    GstRos2Mgr *mgr = (GstRos2Mgr *)cb;

    const char *string = (const char *)msg.data;
    std::string order(string);
    std::string key, cmd, param;

    /// Parse Key
    std::string::size_type pos_s = order.find('[');
    std::string::size_type pos_e = order.find(']');
    if (pos_s != order.npos && pos_e != order.npos)
    {
        key   = order.substr(pos_s + 1, pos_e - 1);
        order = order.substr(pos_e + 1, order.size());
    }

    /// Parse Cmds
    std::string::size_type pos = order.find(':');
    cmd = order.substr(0, pos);
    param = order.substr(pos+1, order.size());

    switch (mgr->ParseCmd((char *)cmd.c_str()))
    {
        case GstRos2CmdQuery:
        {
            snprintf(result, sizeof(result),
                "[%s]Camera Info: Not supportted yet.", key.c_str());

            break;
        }
        case GstRos2CmdSet:
        {
            int rc = 0;
            GstRos2CamConfig camConfig;
            memset(&camConfig, 0, sizeof(camConfig));
            if(mgr->ParseCfg((char *)param.c_str(), &camConfig))
            {
                snprintf(result, sizeof(result),
                    "[%s]Invalid cfg params!", key.c_str());
                break;
            }

            int pipelineId = camConfig.pipelineId;

            if (mgr->m_state[pipelineId] == GstRos2StateUninitialize ||
                mgr->m_state[pipelineId] == GstRos2StateConfigured   ||
                mgr->m_state[pipelineId] == GstRos2StateStop)
            {
                rc = mgr->Setup(&camConfig);
                if (!rc)
                {
                    mgr->m_state[pipelineId] = GstRos2StateStart;
                }
            }
            else if (mgr->m_state[pipelineId] == GstRos2StateStart)
            {
                rc = mgr->m_pGstRos2PipelineMgr->UpdateParams(&camConfig);
            }

            // save config
            mgr->m_camConfig[pipelineId] = camConfig;

            if (rc)
            {
                snprintf(result, sizeof(result),
                    "[%s]Set pipelineId %d failed!", key.c_str(), pipelineId);
            }
            else
            {
                snprintf(result, sizeof(result),
                    "[%s]Set pipelineId %d Successfully!", key.c_str(), pipelineId);;
            }
            break;
        }
        case GstRos2CmdStop:
        {
            int32_t pipelineId = GetPipelineId(param);
            if (pipelineId < 0 || pipelineId >= MAX_GST_ROS2_PIPELINES)
            {
                snprintf(result, sizeof(result),
                    "[%s]Invalid pipelineId!", key.c_str());
                break;
            }

            int rc = mgr->m_pGstRos2PipelineMgr->DestroyPipeline(pipelineId);

            if (rc)
            {
                snprintf(result, sizeof(result),
                    "[%s]Stop failed!", key.c_str());
            }
            else
            {
                mgr->m_state[pipelineId] = GstRos2StateStop;
                snprintf(result, sizeof(result),
                    "[%s]pipelineId %d stopped.", key.c_str(), pipelineId);
            }
            break;
        }
        default:
        {
            snprintf(result, sizeof(result),
                "[%s]Unsupported cmd: %s!", key.c_str(), order.c_str());
            break;
        }
    }

    mgr->ReportResult(result);
}

void GstRos2Mgr::ReportResult(char *result)
{
    GSTROS2_PRINT("%s", result);
    if (m_pGstRos2Msg == NULL)
    {
        GSTROS2_ERR("invalid params");
        return;
    }
    GstRos2Msg::PublishSentence(result, 0, m_pGstRos2Msg);
}

int GstRos2Mgr::Setup(GstRos2CamConfig* cfg)
{
    int rc = 0;
    if (cfg == NULL)
    {
        GSTROS2_ERR("invalid params");
        return -EINVAL;;
    }

    GstRos2MsgTopic topicImg =
    {
        GstRos2MsgDirectionPublish,
        cfg->pipelineId,
        GstRos2MsgImg
    };
    snprintf((char*)topicImg.topicName, sizeof(topicImg.topicName),
        GST_ROS2_TOPIC_IMG, topicImg.directionIdx);
    rc = m_pGstRos2Msg->AdvertiseTopic(topicImg);
    if (rc)
    {
        GSTROS2_ERR("AdvertiseTopic failed, rc = %d", rc);
        return rc;
    }

    rc = m_pGstRos2PipelineMgr->Setup(cfg);
    if (rc)
    {
        GSTROS2_ERR("Setup failed, rc = %d", rc);
        return rc;
    }

    return rc;
}

void GstRos2Mgr::Run()
{
    if (m_pGstRos2PipelineMgr == NULL || m_pGstRos2Msg == NULL)
    {
        return;
    }

    int rc = 0;

    for (int i = 0; i < MAX_GST_ROS2_PIPELINES; i++)
    {
        rc = PreLoadConfigure(&m_camConfig[i], i);

        if (m_camConfig[i].preStart)
        {
            m_state[i] = GstRos2StateConfigured;
        }

        if (m_state[m_camConfig[i].pipelineId] == GstRos2StateConfigured)
        {
            rc = Setup(&m_camConfig[i]);
            if (!rc)
            {
                m_state[i] = GstRos2StateStart;
            }
        }
    }

    void* userData = (void*) this;
    std::function<void(GstRos2MsgPkg msg)> notifyCb = [&, userData] (GstRos2MsgPkg msg) { GstRos2Mgr::MsgNotify(msg, userData); };

    GstRos2MsgTopic topicL =
    {
        GstRos2MsgDirectionListen,
        0,
        GstRos2MsgStr,
        GST_ROS2_TOPIC_CFG
    };
    m_pGstRos2Msg->RegisterMsgNotify(topicL, notifyCb);

    GstRos2MsgTopic topicP =
    {
        GstRos2MsgDirectionPublish,
        0,
        GstRos2MsgStr,
        GST_ROS2_TOPIC_RES
    };

    m_pGstRos2Msg->AdvertiseTopic(topicP);

}
