/* Copyright (c) 2019 The Linux Foundation. All rights reserved.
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
 *
 */

/*************************************************************************
*
*Application Notes:  Refer readme.md
*
****************************************************************************/
#ifndef CAMERA1_TEST_H
#define CAMERA1_TEST_H

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <inttypes.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/time.h>
#include <errno.h>
#include <sys/stat.h>
#include <algorithm>

#include <syslog.h>
#include <cutils/properties.h>

// Note: need undefine LOG_PRI from syslog.h here,
//       as Log.h will have new definition for it.
#undef LOG_PRI
#include <utils/Log.h>

#include "Camera1Interface.h"

using namespace std;
using namespace android;
using namespace camera1_if;

#define QCAMERA_DUMP_LOCATION       "/data/misc/camera/"
// Prop to set frequency of YUV data dumping
#define PROPERTY_VALUE_MAX          200
#define PROP_DUMP_FRAME_FREQ        "persist.camera1.test.dumpfreq"
#define DEFAULT_DUMP_FRAME_FREQ     "30"

#define DEFAULT_EXPOSURE_VALUE      250
#define MIN_EXPOSURE_VALUE          1
#define MAX_EXPOSURE_VALUE          65535
#define DEFAULT_GAIN_VALUE          300
#define MIN_GAIN_VALUE              256
#define MAX_GAIN_VALUE              2048
#define DEFAULT_EXPOSURE_TIME_VALUE 0
#define DEFAULT_ISO_VALUE           0
#define MIN_ISO_VALUE               0
#define MAX_ISO_VALUE               3200

#define DEFAULT_CAMERA_FPS          30
#define MS_PER_SEC                  1000
#define NS_PER_MS                   1000000
#define NS_PER_US                   1000
#define MAX_BUF_SIZE                128

#define TAKEPICTURE_TIMEOUT_MS      5000

Size TwentyOneMegaSize(5488,4112);
Size UHDSize(3840,2160);
Size FIVEMegaSize(2592,1944);
Size TWOMegaSize(1600,1200);
Size FHDSize(1920,1080);
Size HDSize(1280,720);
Size VGASize(640,480);
Size QVGASize(320,240);
Size stereoVGASize(1280, 480);
Size stereoQVGASize(640,240);

const char usageStr[] =
    "Camera1 API test application                                                      \n"
    "                                                                                  \n"
    "usage: camera1-test [options]                                                     \n"
    "                                                                                  \n"
    "  -t <duration>   capture duration in seconds [10]                                \n"
    "  -d              dump frames                                                     \n"
    "  -i              info mode (enable by default)                                   \n"
    "                    - print camera capabilities to find ranges of some parameters \n"
    "                    - streaming will not be started                               \n"
    "  -f <type>       camera type                                                     \n"
    "                    - hires                                                       \n"
    "                    - tracking                                                    \n"
    "                    - stereo                                                      \n"
    "                    - left                                                        \n"
    "                    - right                                                       \n"
    "  -p <size>       Set resolution for preview frame                                \n"
    "                    - 4k             ( 3840x2160 )                                \n"
    "                    - 5M             ( 2592x1944)                                 \n"
    "                    - 1080p          ( 1920x1080 )                                \n"
    "                    - 720p           ( 1280x720 )                                 \n"
    "                    - VGA            ( 640x480 )                                  \n"
    "                    - QVGA           ( 320x240 )                                  \n"
    "                    - stereoVGA      ( 1280x480 : Stereo only - Max resolution )  \n"
    "                    - stereoQVGA     ( 640x240  : Stereo only )                   \n"
    "  -P <value>      Preview format                                                  \n"
    "                    - yuv : YUV format (default)                                  \n"
    "                    - raw : RAW format                                            \n"
    "                    - y16 : Depth format                                          \n"
    "  -v <size>       Set resolution for video frame                                  \n"
    "                    - 4k             ( 3840x2160 )                                \n"
    "                    - 1080p          ( 1920x1080 )                                \n"
    "                    - 720p           ( 1280x720 )                                 \n"
    "                    - VGA            ( 640x480 )                                  \n"
    "                    - QVGA           ( 320x240 )                                  \n"
    "                    - stereoVGA      ( 1280x480 : Stereo only - Max resolution )  \n"
    "                    - stereoQVGA     ( 640x240  : Stereo only )                   \n"
    "                    - disable        ( do not start video stream )                \n"
    "  -V <value>      Video Format                                                    \n"
    "                    - yuv  : yuv  format (default)                                \n"
    "                    - h264 : h264 format                                          \n"
    "                    - h265 : h265 format                                          \n"
    "  -s <size>       take pickture at set resolution ( disabled by default)          \n"
    "                    - MAX            ( max picture resolution supported by sensor)\n"
    "                    - 4k             ( 3840x2160 )                                \n"
    "                    - 5M             ( 2592x1944)                                 \n"
    "                    - 1080p          ( 1920x1080 )                                \n"
    "                    - 720p           ( 1280x720 )                                 \n"
    "                    - VGA            ( 640x480 )                                  \n"
    "                    - QVGA           ( 320x240 )                                  \n"
    "                    - stereoVGA      ( 1280x480 : Stereo only - Max resolution )  \n"
    "                    - stereoQVGA     ( 640x240  : Stereo only )                   \n"
    "  -S <value>      Snapshot Format                                                 \n"
    "                    - jpeg : JPEG format (default)                                \n"
    "                    - raw  : Full-size MIPI RAW format                            \n"
    "  -b <num>        Snapshot burst mode                                             \n"
    "                     num : is the number of burst snapshot (default = 1)          \n"
    "  -e <value>      set exposure control (only for raw sensor)                      \n"
    "                     min - 0                                                      \n"
    "                     max - 65535                                                  \n"
    "  -g <value>      set gain value       (only for raw sensor)                      \n"
    "                     min - 0                                                      \n"
    "                     max - 255                                                    \n"
    "  -G <value>      set iso value(x100)    manual control                           \n"
    "                     min - 0                                                      \n"
    "                     max - 3200                                                   \n"
    "  -E <value>      set exposure time (ms) manual control                           \n"
    "                     min - 0                                                      \n"
    "                     max - 0xFFFFFFFF                                             \n"
    "  -r <value>      set fps value (Enter supported fps for requested resolution)    \n"
    "                    -  30 (default)                                               \n"
    "                    -  60                                                         \n"
    "                    -  90                                                         \n"
    "  -l <level>      syslog level [0]                                                \n"
    "                    0: silent                                                     \n"
    "                    1: error                                                      \n"
    "                    2: info                                                       \n"
    "                    3: debug                                                      \n"
    "  -L <MASK>       Enable stats log                                                \n"
    "                    0x00:  STATS_NO_LOG  ( Default )                              \n"
    "                    0x01:  STATS_AEC_LOG_MASK  (1 << 0)                           \n"
    "                    0x02:  STATS_AWB_LOG_MASK  (1 << 1)                           \n"
    "                    0x04:  STATS_AF_LOG_MASK   (1 << 2)                           \n"
    "                    0x08:  STATS_ASD_LOG_MASK  (1 << 3)                           \n"
    "                    0x10:  STATS_AFD_LOG_MASK  (1 << 4)                           \n"
    "                    0x1F:  STATS_ALL_LOG                                          \n"
    "  -u <value>      focus mode                                                      \n"
    "                     auto                                                         \n"
    "                     infinity                                                     \n"
    "                     macro                                                        \n"
    "                     fixed (default)                                              \n"
    "                     continuous-video                                             \n"
    "                     continuous-picture                                           \n"
    "                     manual                                                       \n"
    "                     off                                                          \n"
    "                     (use -i to get supported values)                             \n"
    "  -A <value>      set anti-banding                                                \n"
    "                    auto                                                          \n"
    "                    50hz                                                          \n"
    "                    60hz                                                          \n"
    "                    off (default)                                                 \n"
    "  -W  <value>     set White Balance                                               \n"
    "                    auto                                                          \n"
    "                    incandescent                                                  \n"
    "                    fluorescent                                                   \n"
    "                    warm-fluorescent                                              \n"
    "                    daylight                                                      \n"
    "                    cloudy-daylight                                               \n"
    "                    twilight                                                      \n"
    "                    shade                                                         \n"
    "                    off                                                           \n"
    "                    (use -i to get supported values)                              \n"
    "  -I <value>      set ISO mode                                                    \n"
    "                    auto                                                          \n"
    "                    hjr                                                           \n"
    "                    100                                                           \n"
    "                    200                                                           \n"
    "                    400                                                           \n"
    "                    800                                                           \n"
    "                    1600                                                          \n"
    "                    3200                                                          \n"
    "                    (use -i to get supported values)                              \n"
    "  -N <value>      set sharpness                                                   \n"
    "                    (use -i to get supported values)                              \n"
    "  -Z              enable ZSL                                                      \n"
    "  -m              TOF range mode                                                  \n"
    "                    0: short range mode                                           \n"
    "                    1: long range mode                                            \n"
    "  -h              print this message                                              \n"
;

struct CameraCaps
{
    Vector<Size> pSizes, vSizes, picSizes,rawPicSizes;
    Vector<string> focusModes, wbModes, isoModes;
    //vector<string> sharpnessEdgeModes, tonemap_modes;
    Range brightness, sharpness, contrast, gainRange;
    Range64 exposureRange;
    Vector<string> previewFormats;
    Vector<Range>  previewFpsRanges;
    Vector<int>    videoFpsMode;
    string rawSize;
};

struct CameraFpsInfo
{
    bool isFixed;
    int  fps;
};

enum CamFunction {
    CAM_FUNC_HIRES        = 0,   //hi-res
    CAM_FUNC_TRACKING     = 1,   //tracking ov
    CAM_FUNC_STEREO       = 2,   // _todo, stereo
    CAM_FUNC_LEFT_SENSOR  = 3,   //left ov
    CAM_FUNC_RIGHT_SENSOR = 4,   //right ov
    CAM_FUNC_DEPTH        = 5,   //depth camera module
    CAM_FUNC_TOF          = 6,   //TOF camera module
    CAM_FUNC_MAX,
};

enum TOFCamMode {
    TOF_SHORT_RANGE_MODE    = 0,
    TOF_LONG_RANGE_MODE     = 1,
    TOF_MODE_MAX,
};

enum AppLoglevel {
    CAM_LOG_SILENT = 0,
    CAM_LOG_ERROR  = 1,
    CAM_LOG_INFO   = 2,
    CAM_LOG_DEBUG  = 3,
    CAM_LOG_MAX,
};

/**
*  Helper class to store all parameter settings
*/
typedef struct TestConfig
{
    CamFunction    func;
    bool           dumpFrames;
    bool           infoMode;
    PreviewConfig  pConfig;
    SnapshotConfig sConfig;
    VideoConfig    vConfig;
    int            runTime;
    int            dumpFrameFreq;
    int            exposureValue;
    int            gainValue;
    int            expTimeValue;
    int            iso;
    int            statsLogMask;
    int            sharpnessValue;
    CameraFpsInfo  fpsInfo;
    AppLoglevel    logLevel;
    string         focusModeStr;
    string         antibanding;
    string         isoMode;
    string         wbMode;
    int tofMode;
}TestConfig;

/**
 * CLASS  Camera1Test
 *
 * - inherits Camera1Callbacks which provides core functionality
 * - User must define onPreviewFrame (virtual) function. It is
 *    the callback function for every preview frame.
 * - If user is using VideoStream then the user must define
 *    onVideoFrame (virtual) function. It is the callback
 *    function for every video frame.
 * - If any error occurs,  onError() callback function is
 *    called. User must define onError if error handling is
 *    required.
 */
class Camera1Test : Camera1Callbacks
{
public:

    Camera1Test();
    Camera1Test(TestConfig config);
    ~Camera1Test();
    void run();

    int initialize();
    int getCameraId() { return mCamId; }
    TestConfig getTestConfig() { return mConfig; }

    /* callback methods */
    virtual void onError();
    virtual void onPreviewFrame(CameraFrame frame);
    virtual void onVideoFrame(CameraFrame frame);
    virtual void onPictureFrame(CameraFrame frame);
    virtual void onMetadataFrame(CameraFrame frame);
    virtual void onRawFrame(CameraFrame frame);

private:

    int dumpToFile(char* name, void* data, uint32_t size);
    int dumpPanelsToFile(char* name, void* data, uint32_t numPanels,
                                 int width,  int height, uint32_t stride, uint32_t slice);
    void queryCapabilities();
    void printCapabilities();
    void setSnapshotParameters();
    void setPreviewVideoParameters();
    void setAdvanceParameters();
    void setHiresCameraParameters();
    void setTrackingCameraParameters();
    void setDepthCameraParameters();
    void setTOFCameraParameters();
    int setParameters();
    int setPostParameters();
    int takePicture();
    int setFPSindex(TestConfig& cfg, int &pFpsIdx, int &vFpsIdx);

    struct timespec getNextTime(int ms)
    {
        struct timespec time;
        struct timeval now;
        gettimeofday(&now, NULL);
        time.tv_sec = now.tv_sec + TAKEPICTURE_TIMEOUT_MS / MS_PER_SEC;
        time.tv_nsec = now.tv_usec * NS_PER_US + (TAKEPICTURE_TIMEOUT_MS % MS_PER_SEC) * NS_PER_MS;
        return time;
    }
    
    string getStringFromEnum(CamFunction e)
    {
        switch(e)
        {
            case CAM_FUNC_HIRES:        return "hires";
            case CAM_FUNC_TRACKING:     return "tracking";
            case CAM_FUNC_STEREO:       return "stereo";
            case CAM_FUNC_LEFT_SENSOR:  return "left";
            case CAM_FUNC_RIGHT_SENSOR: return "right";
            case CAM_FUNC_DEPTH:        return "depth";
            case CAM_FUNC_TOF:        return "tof";
            default: 
            printf("error: unknown camera type \n");
            break;
        }
        return "unknown";
    }

    uint32_t align_size(uint32_t size, uint32_t align)
    {
        return ((size + align - 1) & ~(align-1));
    }

private:
    Camera1Interface*     mCameraIF;
    TestConfig            mConfig;
    int                   mCamId;
    CameraCaps            mCaps;
    pthread_cond_t        cvPicDone;
    pthread_mutex_t       mLock;
    //uint64_t              mFrameCount;
    //uint64_t              mTimeStampPrev;
    //uint64_t              mTimeStampCurr;
    float                 mPreviewFpsAvg, mVideoFpsAvg,mRawFpsAvg;
    bool                  mIsPicTaking;
};

#endif
