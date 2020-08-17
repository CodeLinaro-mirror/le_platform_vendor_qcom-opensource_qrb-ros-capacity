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

#include "gst-ros2node/GstRos2PipelineMgr.h"

GstRos2Pipeline::GstRos2Pipeline(GstRos2Config *cfg)
{
    m_pPipeline    = NULL;
    m_pSrc         = NULL;
    m_pFilter      = NULL;
    m_pSink        = NULL;
    m_pSinkPad     = NULL;

    m_pConfig      = cfg;
    m_curFrameId   = 0;
    m_baseTime     = 0;
}

GstRos2Pipeline::~GstRos2Pipeline()
{

}

GstRos2Pipeline* GstRos2Pipeline::CreateInstance(GstRos2Config *cfg)
{
    GstRos2Pipeline* gstRos2Pipeline = new GstRos2Pipeline(cfg);

    if (gstRos2Pipeline == NULL)
    {
        return gstRos2Pipeline;
    }

    if (gstRos2Pipeline->Init(cfg))
    {
        gstRos2Pipeline->Destroy();
        gstRos2Pipeline = NULL;
    }

    return gstRos2Pipeline;
}

void GstRos2Pipeline::Destroy()
{
    Deinit();
    delete this;
}

int32_t GstRos2Pipeline::Init(GstRos2Config *cfg)
{
    if (cfg == NULL)
    {
        GSTROS2_ERR("Error: set cfg first!");
        return -EINVAL;;
    }

    g_mutex_init(&m_mutex);
    g_cond_init (&m_cond);

    g_mutex_lock (&m_mutex);
    GstRos2CamConfig *camCfg = cfg->GetCameraConfig();
    bool isQmmfsrc = false;

    /// create pipeline
    char gstName[32];
    snprintf(gstName, sizeof(gstName),
        "pipeline_%u", camCfg->pipelineId);
    m_pPipeline = gst_pipeline_new (gstName);

    snprintf(gstName, sizeof(gstName),
        "%s_%u", camCfg->cameraSource.c_str(), camCfg->pipelineId);
    m_pSrc      = gst_element_factory_make (camCfg->cameraSource.c_str(), gstName);

    snprintf(gstName, sizeof(gstName),
        "capsfilter_%u", camCfg->pipelineId);
    m_pFilter   = gst_element_factory_make ("capsfilter", gstName);

    snprintf(gstName, sizeof(gstName),
        "ros2sink_%u", camCfg->pipelineId);
    m_pSink     = gst_element_factory_make ("ros2sink", gstName);

    if (m_pPipeline == NULL ||
        m_pSrc == NULL ||
        m_pFilter == NULL ||
        m_pSink == NULL)
    {
        GSTROS2_ERR("Invalid params: m_pPipeline %p, m_pSrc %p, m_pFilter %p, m_pSink %p",
            m_pPipeline, m_pSrc, m_pFilter, m_pSink);
        g_mutex_unlock (&m_mutex);
        return -EINVAL;
    }

    /// Set Args for source
    if (camCfg->cameraSource == QMMFSRC)
    {
        isQmmfsrc = true;
        g_object_set (G_OBJECT (m_pSrc),
                      "name", "qmmf",
                      "camera", camCfg->cameraId,
                      NULL
                      );
        GSTROS2_DBG(QMMFSRC);
    }
    else if (camCfg->cameraSource == V4L2SRC)
    {
        char videoNode[16];
        snprintf(videoNode, sizeof(videoNode),
            "/dev/video%d", camCfg->cameraId);

        g_object_set (G_OBJECT (m_pSrc),
                "device", videoNode,
                NULL
                );

        GSTROS2_DBG(V4L2SRC":%s", videoNode);
    }

    /// Set Args for capsfilter
    char capString[256];
    if (isQmmfsrc && camCfg->format.find("RAW") != camCfg->format.npos)
    {
        /// RAW format
        int32_t bpp = 0;
        char format[16];

        sscanf(camCfg->format.c_str(), "RAW%d/%s", &bpp, format);

        if (bpp <= 0)
        {
            GSTROS2_ERR("Invalid format");
            g_mutex_unlock (&m_mutex);
            return -EINVAL;
        }

        if (strcmp(format, "bggr") &&
            strcmp(format, "rggb") &&
            strcmp(format, "gbrg") &&
            strcmp(format, "grbg") &&
            strcmp(format, "mono"))
        {
            GSTROS2_ERR("Invalid format for filter");
            g_mutex_unlock (&m_mutex);
            return -EINVAL;
        }

        snprintf(capString, sizeof(capString),
            "video/x-bayer,"
            "width=%d,"
            "height=%d,"
            "framerate=%d/1,"
            "format=%s,"
            "bpp=(string)%d",
            camCfg->width,
            camCfg->height,
            camCfg->fps,
            format,
            bpp);
    }
    else
    {
        /// Non RAW format
        const char *format;
        if (isQmmfsrc && camCfg->format.find("MONO") != camCfg->format.npos)
        {
            format = "NV12";
        }
        else
        {
            format = camCfg->format.c_str();
        }

        snprintf(capString, sizeof(capString),
            "video/x-raw,"
            "width=%d,"
            "height=%d,"
            "framerate=%d/1,"
            "format=%s",
            camCfg->width,
            camCfg->height,
            camCfg->fps,
            format);
    }

    GSTROS2_DBG("capString: %s", capString);
    gst_util_set_object_arg (G_OBJECT (m_pFilter), "caps", capString);

    /// link
    gst_bin_add_many (GST_BIN (m_pPipeline), m_pSrc, m_pFilter, m_pSink, NULL);
    gst_element_link_many (m_pSrc, m_pFilter, m_pSink, NULL);

    /// debug level
    if (camCfg->logLevel <= GST_LEVEL_TRACE)
    {
        gst_debug_set_default_threshold((GstDebugLevel)camCfg->logLevel); //3 by default
        gst_debug_set_colored (FALSE);
    }

    /// set bus cb
    GstBus *bus = GST_ELEMENT_BUS (m_pPipeline);
    gst_bus_add_watch(bus, BusCb, NULL);
    gst_object_unref (bus);

    /// set data cb
    char padName[16];
    snprintf(padName, sizeof(padName), "video_%d", 0); // hardcode
    m_pSinkPad = gst_element_get_static_pad(m_pSink, padName);
    if (m_pSinkPad == NULL)
    {
        GSTROS2_ERR ("Failed to get pad");
        g_mutex_unlock (&m_mutex);
        return -EPERM;
    }

    GSTROS2_DBG("Got pad: %s", padName);
    gst_pad_add_probe(m_pSinkPad, GST_PAD_PROBE_TYPE_BUFFER, DataCb, this, NULL);

    if (Start())
    {
        GSTROS2_ERR ("Start pipeline failed");
        return -EPERM;
    }

    m_baseTime = gst_element_get_base_time(m_pSink);
    GSTROS2_DBG("Gst base time: %lu", m_baseTime);

    GSTROS2_INFO("Pipiline started: %d", camCfg->pipelineId);

    g_mutex_unlock (&m_mutex);
    return 0;
}

void GstRos2Pipeline::Deinit()
{
    /// stop pipeline
    g_mutex_lock (&m_mutex);

    Stop();

    g_mutex_unlock (&m_mutex);

    g_mutex_clear (&m_mutex);
    g_cond_clear (&m_cond);

    if (m_pPipeline && ((GObject *)m_pPipeline)->ref_count > 0)
    {
        gst_object_unref (m_pPipeline);
        m_pPipeline = NULL;
    }

    if (m_pSrc && ((GObject *)m_pSrc)->ref_count > 0)
    {
        gst_object_unref (m_pSrc);
        m_pSrc = NULL;
    }

    if (m_pFilter && ((GObject *)m_pFilter)->ref_count > 0)
    {
        gst_object_unref (m_pFilter);
        m_pFilter = NULL;
    }

    if (m_pSink && ((GObject *)m_pSink)->ref_count > 0)
    {
        gst_object_unref (m_pSink);
        m_pSink = NULL;
    }

    if (m_pSinkPad && ((GObject *)m_pSinkPad)->ref_count > 0)
    {
        gst_object_unref (m_pSinkPad);
        m_pSinkPad = NULL;
    }

    GSTROS2_INFO("Pipiline: %d stopped", m_pConfig->GetPipelineId());
}

int32_t GstRos2Pipeline::Start()
{
    /// start pipeline
    gst_element_set_state(m_pPipeline, GST_STATE_PLAYING);
    /* wait until it's up and running or failed */
    if (gst_element_get_state(m_pPipeline, NULL, NULL, -1) == GST_STATE_CHANGE_FAILURE) {
        GSTROS2_ERR ("Failed to Go into PLAYING state");
        g_mutex_unlock (&m_mutex);
        return -EPERM;
    }

    return 0;
}

void GstRos2Pipeline::Stop()
{
    uint32_t pipelineId = m_pConfig->GetPipelineId();
    GSTROS2_INFO("Pipiline: %d stopping", pipelineId);

    gst_element_send_event (m_pPipeline, gst_event_new_eos ());

    gst_element_set_state (m_pPipeline, GST_STATE_PAUSED);
    if (gst_element_get_state (m_pPipeline, NULL, NULL, -1) == GST_STATE_CHANGE_FAILURE)
    {
        GSTROS2_ERR("Pipiline: %d set GST_STATE_PAUSED failed", pipelineId);
    }
    else
    {
        GSTROS2_DBG("Pipiline: %d set GST_STATE_PAUSED", pipelineId);
    }

    /* iterate mainloop to process pending stuff */
    while (g_main_context_iteration (NULL, FALSE));

    gst_element_set_state (m_pPipeline, GST_STATE_READY);
    if (gst_element_get_state (m_pPipeline, NULL, NULL, -1) == GST_STATE_CHANGE_FAILURE)
    {
        GSTROS2_ERR("Pipiline: %d set GST_STATE_READY failed", pipelineId);
    }
    else
    {
        GSTROS2_DBG("Pipiline: %d set GST_STATE_READY", pipelineId);
    }

    gst_element_set_state (m_pPipeline, GST_STATE_NULL);
    if (gst_element_get_state (m_pPipeline, NULL, NULL, -1) == GST_STATE_CHANGE_FAILURE)
    {
        GSTROS2_ERR("Pipiline: %d set GST_STATE_NULL failed", pipelineId);
    }
    else
    {
        GSTROS2_DBG("Pipiline: %d set GST_STATE_NULL", pipelineId);
    }
}

int32_t GstRos2Pipeline::UpdateParams(GstRos2Config* cfg)
{
    int32_t rc = 0;
    bool needRestart = false;

    if (cfg == NULL || m_pConfig == NULL)
    {
        GSTROS2_ERR("Error: set cfg first!");
        return -EINVAL;;
    }

    g_mutex_lock (&m_mutex);
    GstRos2CamConfig *camCfgNew = cfg->GetCameraConfig();
    GstRos2CamConfig *camCfgOld = m_pConfig->GetCameraConfig();

    if (camCfgNew->cameraSource != camCfgOld->cameraSource)
    {
        GSTROS2_INFO("cameraSource changed %s for pipeline %u",
            camCfgNew->cameraSource.c_str(), camCfgNew->pipelineId);
        needRestart = true;
    }
    else if (camCfgNew->format != camCfgOld->format)
    {
        GSTROS2_INFO("format changed %s for pipeline %u",
            camCfgNew->format.c_str(), camCfgNew->pipelineId);
        needRestart = true;
    }
    else if (camCfgNew->cameraId != camCfgOld->cameraId)
    {
        GSTROS2_INFO("cameraId changed %d for pipeline %u", camCfgNew->cameraId, camCfgNew->pipelineId);
        needRestart = true;
    }
    else if (camCfgNew->width != camCfgOld->width       ||
             camCfgNew->height != camCfgOld->height     ||
             camCfgNew->stride != camCfgOld->stride     ||
             camCfgNew->slice != camCfgOld->slice)
    {
        GSTROS2_INFO("size changed for pipeline %u", camCfgNew->pipelineId);
        needRestart = true;
    }
    else if (camCfgNew->fps != camCfgOld->fps)
    {
        /// now fps is not supported for dynamic change in gst plugin.
        GSTROS2_INFO("fps changed %d for pipeline %u", camCfgNew->fps, camCfgNew->pipelineId);
        needRestart = true;
    }
    else if (camCfgNew->logLevel != camCfgOld->logLevel)
    {
        /// debug level
        if (camCfgNew->logLevel <= GST_LEVEL_TRACE)
        {
            gst_debug_set_default_threshold((GstDebugLevel)camCfgNew->logLevel);
            gst_debug_set_colored (FALSE);
        }
    }

    m_pConfig = cfg;

    if (needRestart)
    {
        /// Will restart pipeline if return -EPERM.
        rc = -EPERM;
    }

    GSTROS2_INFO("needRestart %d for pipeline %u", needRestart, camCfgNew->pipelineId);
    g_mutex_unlock (&m_mutex);

    return rc ;
}

void GstRos2Pipeline::RegisterPublish(GstRos2MsgPublishFrameFunc publish)
{
    m_pPublish = publish;
}

GstPadProbeReturn GstRos2Pipeline::DataCb(GstPad *pad, GstPadProbeInfo *probeInfo, gpointer userData)
{
    GstRos2Pipeline *pipeline = (GstRos2Pipeline *) userData;
    if (pipeline == NULL)
    {
        return GST_PAD_PROBE_DROP;
    }

    g_mutex_lock (&pipeline->m_mutex);
    //TODO: check pipeline status here

    GstRos2Frame      frame;
    memset(&frame, 0, sizeof(GstRos2Frame));

    GstRos2FrameInfo* frameInfo = &frame.info;
    GstRos2CamConfig *camCfg = pipeline->m_pConfig->GetCameraConfig();

    GstBuffer *buffer = (GstBuffer*) probeInfo->data;
    GstMemory *memory = gst_buffer_get_memory(buffer, 0);
    GstMapInfo mapInfo;
    gst_memory_map(memory, &mapInfo, GST_MAP_READ);
    frame.data               = mapInfo.data;
    frameInfo->size             = mapInfo.size;
    if (GetFormatType(frameInfo->format) == GstRos2Fmt_MONO)
    {
        // Just save the Y plane for mono images.
        frameInfo->size    = frameInfo->stride * frameInfo->slice;
    }

    frameInfo->cameraSource  = camCfg->cameraSource;
    frameInfo->pipelineId    = camCfg->pipelineId;
    frameInfo->cameraId      = camCfg->cameraId;
    frameInfo->frameId       = pipeline->m_curFrameId;
    frameInfo->width         = camCfg->width;
    frameInfo->height        = camCfg->height;
    frameInfo->stride        = camCfg->stride;
    frameInfo->slice         = camCfg->slice;
    frameInfo->format        = camCfg->format;
    frameInfo->timestamp     = (int64_t)(GST_BUFFER_PTS(buffer) + pipeline->m_baseTime);
    frameInfo->latency       = 0;

    frameInfo->memSave       = camCfg->memSave;
    frameInfo->fd = -1;
    if (gst_is_fd_memory(memory))
    {
        frameInfo->fd = gst_fd_memory_get_fd(memory);
    }

    #if 0
    GSTROS2_DBG("pipelineId %d, frameId %d, fd %d, w x h[%d x %d], size %lu, ts %ld(ns)",
        frameInfo->pipelineId,
        frameInfo->frameId,
        frameInfo->fd,
        frameInfo->width,
        frameInfo->height,
        frameInfo->size,
        frameInfo->timestamp);
    #endif

    if (camCfg->dumpFreq > 0 &&
        pipeline->m_curFrameId % camCfg->dumpFreq == 0)
    {
        DumpFrameToFile(&frame, "Node");
    }

    if (pipeline->m_pPublish &&
        camCfg->publishFreq > 0 &&
        pipeline->m_curFrameId % camCfg->publishFreq == 0)
    {
        pipeline->m_pPublish(&frame, frameInfo->pipelineId);
    }

    if (memory && ((GObject *)memory)->ref_count > 0)
    {
        gst_memory_unmap(memory, &mapInfo);
        gst_memory_unref(memory);
    }

    pipeline->m_curFrameId++;

    g_mutex_unlock (&pipeline->m_mutex);
    return GST_PAD_PROBE_OK;
}

gboolean GstRos2Pipeline::BusCb (GstBus *bus, GstMessage *msg, gpointer userData)
{
    //GMainLoop *loop = (GMainLoop *)userData;

    switch (GST_MESSAGE_TYPE (msg)) {
        case GST_MESSAGE_ERROR:{
            GError *err = NULL;
            gchar *dbg;

            gst_message_parse_error (msg, &err, &dbg);
            gst_object_default_error (msg->src, err, dbg);
            g_clear_error (&err);
            g_free (dbg);
            //g_main_loop_quit (loop);
            break;
        }
        default:
            break;
    }
    return TRUE;
}
