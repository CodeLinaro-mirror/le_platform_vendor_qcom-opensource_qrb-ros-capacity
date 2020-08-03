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
#ifndef __GST_ROS2_COMMON_H__
#define __GST_ROS2_COMMON_H__

#include <functional>

#include <unistd.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <tinyxml2.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <linux/un.h>

//ROS2 headers
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <image_transport/image_transport.h>

#ifdef  LOG_TAG
#undef  LOG_TAG
#endif
#define LOG_TAG "GstRos2"

#define GSTROS2_ERR(fmt, args...) do { \
    printf("[ERROR] %s %d: " fmt "\n", __func__, __LINE__, ##args); \
} while (0)

#define GSTROS2_INFO(fmt, args...) do { \
    printf("[INFO] %s %d: " fmt "\n", __func__, __LINE__, ##args); \
} while (0)

#define GSTROS2_DBG(fmt, args...) do { \
    printf("[DEBUG] %s %d:" fmt "\n", __func__, __LINE__, ##args); \
} while (0)

#define GSTROS2_PRINT(fmt, args...) do { \
    printf("%s: " fmt "\n", __func__, ##args); \
} while (0)

#define MAX_CAMERA_NUM         (5)
#define MAX_GST_ROS2_PIPELINES MAX_CAMERA_NUM
#define QMMFSRC                "qtiqmmfsrc"
#define V4L2SRC                "v4l2src"
#define GSTROS2_WORKDIR        "/data/misc/ros2"

#define GstRos2Max(a,b)       ((a) >= (b)? (a):(b))

typedef enum _GstRos2State
{
    GstRos2StateUninitialize = 0,
    GstRos2StateConfigured   = 1,
    GstRos2StateStart        = 2,
    GstRos2StateStop         = 3,
    GstRos2StateMax          = 4,
} GstRos2State;

typedef enum _GstRos2Cmd
{
    GstRos2CmdQuery          = 0,
    GstRos2CmdSet            = 1,
    GstRos2CmdStop           = 2,
    GstRos2CmdDump           = 3,
    GstRos2CmdExit           = 4,
    GstRos2CmdNop,
} GstRos2Cmd;

typedef enum _GstRos2Fmt
{
    GstRos2Fmt_INVALID  = 0,
    GstRos2Fmt_YUV      = 1,
    GstRos2Fmt_JPEG     = 2,
    GstRos2Fmt_RGB      = 3,
    GstRos2Fmt_RAW      = 4,
    GstRos2Fmt_MONO     = 5,
} GstRos2Fmt;

typedef enum _GstRos2MemSaveMode
{
    GstRos2MemSaveDisable      = 0,
    GstRos2MemSaveBySharedMem  = 1,
} GstRos2MemSaveMode;

typedef struct _GstRos2FrameInfo
{
    std::string  cameraSource;
    uint32_t     pipelineId;
    int32_t      cameraId;
    uint32_t     frameId;
    uint64_t     size;
    uint32_t     width;
    uint32_t     height;
    uint32_t     stride;
    uint32_t     slice;
    std::string  format;
    int64_t      timestamp; //ns
    uint8_t      memSave;
    int32_t      fd;
} GstRos2FrameInfo;

typedef struct _GstRos2Frame
{
    GstRos2FrameInfo   info;
    uint8_t           *data;
} GstRos2Frame;

typedef struct _pthreadInfo{
    pthread_t                pid;
    pthread_attr_t           attr;
    //pthread_mutex_t          mutex;
    //pthread_cond_t           cond;
    volatile bool            isRunning;
    void                    *prvData;
} PthreadInfo;

static GstRos2Cmd ParseCmd(char *cmdStr)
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
        [GstRos2CmdDump]                   = (char *const)"dump",
        [GstRos2CmdExit]                   = (char *const)"exit",
        [GstRos2CmdNop]                    = (char *const)"",
        NULL
    };

    GSTROS2_DBG("ParseCmd: %s", cmdStr);
    char cmdId = getsubopt(&cmdStr, token, &value);
    switch(cmdId)
    {
        case GstRos2CmdQuery:
        case GstRos2CmdSet:
        case GstRos2CmdStop:
        case GstRos2CmdDump:
        case GstRos2CmdExit:
        {
            GSTROS2_DBG("cmdId: %d", cmdId);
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

static inline int32_t GetPipelineId(std::string cmd)
{
    int32_t pipelineId = -1;
    const char pIdStr[] = "pipelineId=";
    std::string::size_type pos = cmd.find(pIdStr);
    if (pos != cmd.npos)
    {
        std::string id = cmd.substr(pos + strlen(pIdStr), 1);
        pipelineId = atoi(id.c_str());
        GSTROS2_DBG("pipelineId=%d", pipelineId);
    }
    return pipelineId;
}

static inline int32_t GetMemSaveMode(std::string cmd)
{
    int32_t memSave = 0;
    const char pStr[] = "memSave=";
    std::string::size_type pos = cmd.find(pStr);
    if (pos != cmd.npos)
    {
        std::string mode = cmd.substr(pos + strlen(pStr), 1);
        memSave = atoi(mode.c_str());
        GSTROS2_DBG("memSave=%d", memSave);
    }
    return memSave;
}

static inline GstRos2Fmt GetFormatType(std::string format)
{
    if (format == "NV12" || format == "YUY2")
    {
        return GstRos2Fmt_YUV;
    }
    else if(format == "JPEG")
    {
        return GstRos2Fmt_JPEG;
    }
    else if (format == "RGB")
    {
        return GstRos2Fmt_RGB;
    }
    else if (format == "MONO")
    {
        return GstRos2Fmt_MONO;
    }
    else if (format.npos != format.find("RAW"))
    {
        return GstRos2Fmt_RAW;
    }

    return GstRos2Fmt_INVALID;
}

static inline const char* GetFileType(GstRos2Fmt format)
{
    if (format == GstRos2Fmt_YUV)
    {
        return "yuv";
    }
    else if (format == GstRos2Fmt_RAW)
    {
        return "raw";
    }
    else if (format == GstRos2Fmt_JPEG)
    {
        return "jpeg";
    }
    else if (format == GstRos2Fmt_RGB)
    {
        return "rgb";
    }
    else if (format == GstRos2Fmt_MONO)
    {
        return "mono";
    }

    return "unknown";
}

static inline uint32_t ALIGN(uint32_t operand, uint32_t alignment)
{
    uint32_t remainder = (operand % alignment);

    return (0 == remainder) ? operand : operand - remainder + alignment;
}

static void GetAlignment(
    bool isQmmfsrc,   GstRos2Fmt fmt,
    uint32_t  width,  uint32_t height,
    uint32_t *stride, uint32_t *slice)
{
    if (stride == NULL || slice == NULL)
    {
        return;
    }

    if (fmt == GstRos2Fmt_YUV)
    {
        /// 512 Alignment hardcode for kona venius buffer
        *stride = isQmmfsrc? ALIGN(width,  512) : width;
        *slice  = isQmmfsrc? ALIGN(height, 512) : height;
    }
    else if (fmt == GstRos2Fmt_MONO)
    {
        *stride = isQmmfsrc? ALIGN(width,  512) : width;
        *slice  = height;
    }
    else if (fmt == GstRos2Fmt_RGB)
    {
        *stride = width;
        *slice  = height;
    }
    else
    {
        *stride = width;
        *slice  = height;
    }
}

#define S2NS(s) (s * 1000000000LL)
static void showFPS(GstRos2Frame *frame)
{
    static volatile int64_t   g_lastFpstime[MAX_GST_ROS2_PIPELINES];
    static volatile uint32_t  g_frameCount[MAX_GST_ROS2_PIPELINES];

    uint32_t pipelineId = frame->info.pipelineId;
    if (pipelineId >= MAX_GST_ROS2_PIPELINES)
    {
        return;
    }

    if (frame->info.frameId == 0)
    {
        /// reset
        g_lastFpstime[pipelineId]    = 0;
        g_frameCount[pipelineId] = 0;
    }

    g_frameCount[pipelineId]++;

    struct timespec time;
    time.tv_sec = time.tv_nsec = 0;
    clock_gettime(CLOCK_MONOTONIC, &time);
    int64_t now = S2NS(time.tv_sec) + time.tv_nsec;

    volatile int64_t diff = now - g_lastFpstime[pipelineId];
    if (diff > S2NS(5))
    {
        double fps = (((double)(g_frameCount[pipelineId])) *
                     (double)(S2NS(1))) / (double)diff;
        GSTROS2_PRINT("Pipeline %u, Camera %u, fmt %s, width x height[%u x %u], stride x slice[%u x %u], "
            "FPS: %.4f, frameCnt %u, frameId %u, ts %ld",
            frame->info.pipelineId,
            frame->info.cameraId,
            frame->info.format.c_str(),
            frame->info.width,
            frame->info.height,
            frame->info.stride,
            frame->info.slice,
            fps,
            g_frameCount[pipelineId],
            frame->info.frameId,
            frame->info.timestamp);

        g_lastFpstime[pipelineId] = now;
        g_frameCount[pipelineId] = 0;
    }
}

static void DumpFrameToFile(GstRos2Frame *frame, const char* name)
{
    uint8_t * bufData = frame->data;
    int32_t   bufSize = frame->info.size;

    char fname[256];
    snprintf(fname, sizeof(fname), "%s/%s_[%dx%d]_[%dx%d]_cam[%d-%d]_id[%d].%s",
        GSTROS2_WORKDIR,
        name,
        frame->info.width,
        frame->info.height,
        frame->info.stride,
        frame->info.slice,
        frame->info.pipelineId,
        frame->info.cameraId,
        frame->info.frameId,
        GetFileType(GetFormatType(frame->info.format)));

    GSTROS2_PRINT("%s", fname);

    FILE *fd = fopen (fname, "wb");
    fwrite(bufData, bufSize, 1, fd);
    fclose(fd);
    fd = NULL;
}

#endif
