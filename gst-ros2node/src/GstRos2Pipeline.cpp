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

GstRos2Pipeline::GstRos2Pipeline(GstRos2CamConfig *cfg)
{
    m_pPipeline    = NULL;
    m_pSrc         = NULL;
    m_pFilter      = NULL;
    m_pSink        = NULL;
    m_pSinkPad     = NULL;

    m_config       = *cfg;
    m_curFrameId   = 0;
    m_baseTime     = 0;
}

GstRos2Pipeline::~GstRos2Pipeline()
{

}

GstRos2Pipeline* GstRos2Pipeline::CreateInstance(GstRos2CamConfig *cfg)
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

int GstRos2Pipeline::Init(GstRos2CamConfig *cfg)
{
    if (cfg == NULL)
    {
        GSTROS2_ERR("Error: set cfg first!");
        return -EINVAL;;
    }

    bool isQmmfsrc = false;

    /// create pipeline
    char gstName[32];
    snprintf(gstName, sizeof(gstName),
        "pipeline_%u", cfg->pipelineId);
    m_pPipeline = gst_pipeline_new (gstName);

    snprintf(gstName, sizeof(gstName),
        "%s_%u", cfg->cameraSource, cfg->pipelineId);
    m_pSrc      = gst_element_factory_make (cfg->cameraSource, gstName);

    snprintf(gstName, sizeof(gstName),
        "capsfilter_%u", cfg->pipelineId);
    m_pFilter   = gst_element_factory_make ("capsfilter", gstName);

    snprintf(gstName, sizeof(gstName),
        "ros2sink_%u", cfg->pipelineId);
    m_pSink     = gst_element_factory_make ("ros2sink", gstName);

    if (m_pPipeline == NULL ||
        m_pSrc == NULL ||
        m_pFilter == NULL ||
        m_pSink == NULL)
    {
        GSTROS2_ERR("Invalid params: m_pPipeline %p, m_pSrc %p, m_pFilter %p, m_pSink %p",
            m_pPipeline, m_pSrc, m_pFilter, m_pSink);
        return -EINVAL;
    }

    /// Set Args for source
    if (!strcmp(cfg->cameraSource, QMMFSRC))
    {
        isQmmfsrc = true;
        GSTROS2_PRINT(QMMFSRC);
        g_object_set (G_OBJECT (m_pSrc),
                      "name", "qmmf",
                      "camera", cfg->cameraId,
                      NULL
                      );
    }
    else if (!strcmp(cfg->cameraSource, V4L2SRC))
    {
        GSTROS2_PRINT(V4L2SRC);
        /// To set device
        //g_object_set (G_OBJECT (m_pSrc),
        //          "device", "/dev/video0",
        //          NULL
        //          );
    }

    /// Set Args for capsfilter
    char capString[256];
    if (isQmmfsrc && strstr(cfg->format, "RAW"))
    {
        /// RAW format
        int bpp = 0;
        char format[16];

        sscanf(cfg->format, "RAW%d/%s", &bpp, format);

        if (bpp <= 0)
        {
            GSTROS2_ERR("Invalid format");
            return -EINVAL;
        }

        if (strcmp(format, "bggr") &&
            strcmp(format, "rggb") &&
            strcmp(format, "gbrg") &&
            strcmp(format, "grbg") &&
            strcmp(format, "mono"))
        {
            GSTROS2_ERR("Invalid format for filter");
            return -EINVAL;
        }

        snprintf(capString, sizeof(capString),
            "video/x-bayer,"
            "width=%d,"
            "height=%d,"
            "framerate=%d/1,"
            "format=%s,"
            "bpp=(string)%d",
            cfg->width,
            cfg->height,
            cfg->fps,
            format,
            bpp);
    }
    else
    {
        /// Non RAW format
        const char *format;
        if (isQmmfsrc && !strcmp(cfg->format, "MONO"))
        {
            format = "NV12";
        }
        else
        {
            format = cfg->format;
        }

        snprintf(capString, sizeof(capString),
            "video/x-raw,"
            "width=%d,"
            "height=%d,"
            "framerate=%d/1,"
            "format=%s",
            cfg->width,
            cfg->height,
            cfg->fps,
            format);
    }

    GSTROS2_PRINT("capString: %s", capString);
    gst_util_set_object_arg (G_OBJECT (m_pFilter), "caps", capString);

    /// link
    gst_bin_add_many (GST_BIN (m_pPipeline), m_pSrc, m_pFilter, m_pSink, NULL);
    gst_element_link_many (m_pSrc, m_pFilter, m_pSink, NULL);

    /// debug level
    if (cfg->logLevel <= GST_LEVEL_TRACE)
    {
        gst_debug_set_default_threshold((GstDebugLevel)cfg->logLevel); //3 by default
    }

    /// set bus cb
    gst_bus_add_watch(GST_ELEMENT_BUS (m_pPipeline), BusCb, NULL);

    /// set data cb
    char padName[16];
    snprintf(padName, sizeof(padName), "video_%d", 0); // hardcode
    m_pSinkPad = gst_element_get_static_pad(m_pSink, padName);
    if (m_pSinkPad == NULL)
    {
        GSTROS2_ERR ("Failed to get pad");
        return -EPERM;
    }

    GSTROS2_PRINT("Got pad: %s", padName);
    gst_pad_add_probe(m_pSinkPad, GST_PAD_PROBE_TYPE_BUFFER, DataCb, this, NULL);

    /// start pipeline
    gst_element_set_state(m_pPipeline, GST_STATE_PLAYING);
    /* wait until it's up and running or failed */
    if (gst_element_get_state(m_pPipeline, NULL, NULL, -1) == GST_STATE_CHANGE_FAILURE) {
        GSTROS2_ERR ("Failed to Go into PLAYING state");
        return -EPERM;
    }

    m_baseTime = gst_element_get_base_time(m_pSink);
    GSTROS2_DBG("Gst base time: %lu", m_baseTime);

    return 0;
}

void GstRos2Pipeline::Deinit()
{
    /// stop pipeline
    gst_element_set_state (m_pPipeline, GST_STATE_NULL);
    /// unref
    //gst_object_unref (m_pPipeline);
    //gst_object_unref (m_pSrc);
    //gst_object_unref (m_pFilter);
    //gst_object_unref (m_pSink);
    gst_object_unref (m_pSinkPad);

    GSTROS2_PRINT("Pipiline stopped: %d", m_config.pipelineId);
}

int GstRos2Pipeline::UpdateParams(GstRos2CamConfig* cfg)
{
    int rc = 0;
    //TBD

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

    GstRos2CamConfig cfg = pipeline->m_config;

    GstBuffer *buffer = (GstBuffer*) probeInfo->data;
    GstMemory *memory = gst_buffer_get_memory(buffer, 0);
    GstMapInfo mapInfo;
    gst_memory_map(memory, &mapInfo, GST_MAP_READ);
    guint8*  bufData  = mapInfo.data;
    gsize    bufSize  = mapInfo.size;

    GstRos2FrameInfo frameInfo;
    frameInfo.cameraSource  = cfg.cameraSource;
    frameInfo.pipelineId    = cfg.pipelineId;
    frameInfo.cameraId      = cfg.cameraId;
    frameInfo.frameId       = pipeline->m_curFrameId;
    frameInfo.size          = bufSize;
    frameInfo.width         = cfg.width;
    frameInfo.height        = cfg.height;
    frameInfo.stride        = cfg.stride;
    frameInfo.slice         = cfg.slice;
    frameInfo.format        = cfg.format;

    frameInfo.timestamp     = (int64_t)(GST_BUFFER_PTS(buffer) + pipeline->m_baseTime);

    if (GetFormatType(frameInfo.format) == GstRos2Fmt_MONO)
    {
        // Just save the Y plane for mono images.
        frameInfo.size    = frameInfo.stride * frameInfo.slice;
    }

    GstRos2Frame     frame;
    frame.info        = frameInfo;
    frame.data        = bufData;

    //GSTROS2_DBG("frameId %d, size %u, ts %ld(ns)",
    //    frameInfo.frameId, frameInfo.size, frameInfo.timestamp);

    if (cfg.dumpFreq > 0 &&
        pipeline->m_curFrameId % cfg.dumpFreq == 0)
    {
        DumpFrameToFile(&frame, "Node");
    }

    if (pipeline->m_pPublish &&
        cfg.publishFreq > 0 &&
        pipeline->m_curFrameId % cfg.publishFreq == 0)
    {
        pipeline->m_pPublish(&frame, frameInfo.pipelineId);
    }

    showFPS(&frame);

    gst_memory_unmap(memory, &mapInfo);
    gst_memory_unref(memory);

    pipeline->m_curFrameId++;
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
