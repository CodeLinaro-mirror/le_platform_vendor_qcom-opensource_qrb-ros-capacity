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
#include "camera1_concurrency_test.h"

static inline void printUsageExit(int code)
{
	CAM_PRINT("%s", usageStr);
	exit(code);
}

void Camera1Test::onError()
{
    CAM_PRINT("camera error! but Do Nothing now\n");
    //exit(EXIT_FAILURE);
}

int Camera1Test::dumpToFile(void* data, uint32_t size, char* name, uint64_t timestamp)
{
    FILE* fp;
    fp = fopen(name, "wb");
    if (!fp) {
        CAM_PRINT("fopen failed for %s\n", name);
        return -EPERM;
    }
    fwrite(data, size, 1, fp);
    CAM_PRINT("saved filename %s\n", name);
    fclose(fp);
    return NO_ERROR;
}

/**
 *
 * FUNCTION: onPreviewFrame
 *
 *  - This is called every preview frame.
 *  - In the test app, we save files only after every 30 frames.
 *  - In parameter frame (Camera1Frame) also has the timestamps
 *    field which is public.
 *
 * @param frame
 *
 */
void Camera1Test::onPreviewFrame(Camera1Frame frame)
{
    uint64_t diff;
    int ret;

    ret = pthread_mutex_trylock(&mLock);
    if (EBUSY == ret) {
        CAM_PRINT("taking picture, return\n");
        return;
    } else if(true == mIsPicTaking) {
        CAM_PRINT("is taking picture, return\n");
        pthread_mutex_unlock(&mLock);
        return;
    }

    mTimeStampCurr = systemTime();
    //diff = frame.timeStamp - mTimeStampPrev;
    diff = mTimeStampCurr - mTimeStampPrev;
    mPreviewFpsAvg = ((mPreviewFpsAvg * mFrameCount) + (1e9 / diff)) / (mFrameCount + 1);
    mFrameCount++;
    //mTimeStampPrev  = frame.timeStamp;
    mTimeStampPrev  = mTimeStampCurr;
	
	CAM_PRINT("CamId[%d]: onPreviewFrame: mFrameCount %" PRIu64 ", mTimeStampPrev %" PRIu64 ",diff %" PRIu64 ", FpsAvg %.2f, dump %d\n",
              this->getCameraId(),this->mFrameCount,mTimeStampPrev,diff,mPreviewFpsAvg, this->mConfig.dumpFrames);

    if (mFrameCount % 30 == 0) {
        char name[MAX_BUF_SIZE];
        if (mConfig.outputFormat == RAW_FORMAT) {
            if (mConfig.storagePath == 1) {
                snprintf(name, MAX_BUF_SIZE, QCAMERA_DUMP_LOCATION "P_%dx%d_%" PRIu64 "_%" PRIu64 "_%s.raw",
                    mConfig.pSize.width,
                    mConfig.pSize.height,
                    mFrameCount,
                    frame.timeStamp,
                    getStringFromEnum(mConfig.func).c_str());
            } else {
                snprintf(name, MAX_BUF_SIZE, "P_%dx%d_%" PRIu64 "_%" PRIu64 "_%s.raw",
                    mConfig.pSize.width,
                    mConfig.pSize.height,
                    mFrameCount,
                    frame.timeStamp,
                    getStringFromEnum(mConfig.func).c_str());
            }
        } else {
            if (mConfig.storagePath == 1) {
                snprintf(name, MAX_BUF_SIZE, QCAMERA_DUMP_LOCATION "P_%dx%d_%" PRIu64 "_%" PRIu64 "_%s.yuv",
                    mConfig.pSize.width,
                    mConfig.pSize.height,
                    mFrameCount,
                    frame.timeStamp,
                    getStringFromEnum(mConfig.func).c_str());
            } else {
                snprintf(name, MAX_BUF_SIZE, "P_%dx%d_%" PRIu64 "_%" PRIu64 "_%s.yuv",
                    mConfig.pSize.width,
                    mConfig.pSize.height,
                    mFrameCount,
                    frame.timeStamp,
                    getStringFromEnum(mConfig.func).c_str());
            }

            frame.size = (mConfig.pSize.width * mConfig.pSize.height * 3) / 2;
        }

        dumpToFile(frame.data, frame.size, name, frame.timeStamp);
    }
    pthread_mutex_unlock(&mLock);
}

/**
 *
 * FUNCTION: onVideoFrame
 *
 *  - This is called every video frame.
 *  - In the test app, we save files only after every 30 frames.
 *  - In parameter frame (Camera1Frame) also has the timestamps
 *    field which is public.
 *
 * @param frame
 *
 */
void Camera1Test::onVideoFrame(Camera1Frame frame)
{
    static uint64_t vFrameCount     = 0;
    static uint64_t vTimeStampPrev  = 0;

    uint64_t diff = frame.timeStamp - vTimeStampPrev;
    mVideoFpsAvg = ((mVideoFpsAvg * vFrameCount) + (1e9 / diff)) / (vFrameCount + 1);
    vFrameCount++;
    vTimeStampPrev  = frame.timeStamp;

    if (mConfig.dumpFrames == true && vFrameCount % 30 == 0) {
        char name[MAX_BUF_SIZE];
        if(mConfig.storagePath == 1){
            snprintf(name, MAX_BUF_SIZE, QCAMERA_DUMP_LOCATION "V_%dx%d_%04d_%llu_%s.yuv",
                      mConfig.vSize.width,
                      mConfig.vSize.height,
                      (int)vFrameCount,
                      frame.timeStamp,
                      getStringFromEnum(mConfig.func).c_str());
        } else {
            snprintf(name, MAX_BUF_SIZE, "V_%dx%d_%04d_%llu_%s.yuv",
                      mConfig.vSize.width,
                      mConfig.vSize.height,
                      (int)vFrameCount,
                      frame.timeStamp,
                      getStringFromEnum(mConfig.func).c_str());
        }

        dumpToFile(frame.data, frame.size, name, frame.timeStamp);
    }
}

/**
 *
 * FUNCTION: onPictureFrame
 *
 *  - This is called for every snapshot jpeg frame.
 *  - In the test app, we save all jpeg files.
 *  - In parameter frame (Camera1Frame) also has the timestamps
 *    field which is public.
 *
 * @param frame
 *
 */
void Camera1Test::onPictureFrame(Camera1Frame frame)
{
    char imageName[MAX_BUF_SIZE];

    if (mConfig.snapshotFormat == RAW_FORMAT) {
        if (mConfig.storagePath == 1){
            snprintf(imageName, MAX_BUF_SIZE, QCAMERA_DUMP_LOCATION "snapshot_mipi_raw10_%dx%d_%lld_%s.raw",
                mConfig.picSize.width, 
                mConfig.picSize.height,
                frame.timeStamp,
                getStringFromEnum(mConfig.func).c_str());
        } else {
            snprintf(imageName, MAX_BUF_SIZE, "snapshot_mipi_raw10_%dx%d_%lld_%s.raw",
                mConfig.picSize.width,
                mConfig.picSize.height,
                frame.timeStamp,
                getStringFromEnum(mConfig.func).c_str());
        }
        
    } else {
        if(mConfig.storagePath == 1){
            snprintf(imageName, MAX_BUF_SIZE, QCAMERA_DUMP_LOCATION "snapshot_%dx%d_%lld_%s.jpg",
                mConfig.picSize.width,
                mConfig.picSize.height,
                frame.timeStamp,
                getStringFromEnum(mConfig.func).c_str());
        } else {
            snprintf(imageName, MAX_BUF_SIZE, "snapshot_%dx%d_%lld_%s.jpg",
                mConfig.picSize.width,
                mConfig.picSize.height,
                frame.timeStamp,
                getStringFromEnum(mConfig.func).c_str());
        }
    }

    dumpToFile(frame.data, frame.size, imageName, frame.timeStamp);
    /* notify the waiting thread about picture done */
    pthread_mutex_lock(&mLock);
    pthread_cond_signal(&cvPicDone);
    pthread_mutex_unlock(&mLock);
    CAM_PRINT("%s:%d\n", __func__, __LINE__);
}

/**
 *
 * FUNCTION: onMetadataFrame
 *
 *  - This is called every metadata frame.
 *  - In parameter frame (Camera1Frame) also has the timestamps
 *    field which is public.
 *
 * @param frame
 *
 */
void Camera1Test::onMetadataFrame(Camera1Frame frame)
{

}

Camera1Test::Camera1Test() :
    mCameraIF(NULL),
    mCamId(-1),
    mFrameCount(0),
    mTimeStampPrev(0),
    mTimeStampCurr(0),
    mVideoFpsAvg(0.0f),
    mPreviewFpsAvg(0.0f),
    mIsPicTaking(false)
{
    pthread_cond_init(&cvPicDone, NULL);
    pthread_mutex_init(&mLock, NULL);
}

Camera1Test::Camera1Test(TestConfig config) :
    mCameraIF(NULL),
    mCamId(-1),
    mFrameCount(0),
    mTimeStampPrev(0),
    mTimeStampCurr(0),
    mVideoFpsAvg(0.0f),
    mPreviewFpsAvg(0.0f),
    mIsPicTaking(false)
{
    mConfig = config;
    pthread_cond_init(&cvPicDone, NULL);
    pthread_mutex_init(&mLock, NULL);
}

Camera1Test::~Camera1Test()
{
    pthread_cond_destroy(&cvPicDone);
    pthread_mutex_destroy(&mLock);
}

int Camera1Test::initialize()
{
    int rc = NO_ERROR;
    
    // 1. returns the number of camera-modules connected on the board
    int numCamera = Camera1Interface::getNumberOfCameras(Camera1Interface::MODE_FWI);

    if (numCamera < 0) {
        CAM_PRINT("getNumberOfCameras() failed, rc = %d\n", numCamera);
        return EXIT_FAILURE;
    }

    CAM_PRINT("num_cameras = %d\n", numCamera);

    if (numCamera < 1) {
        CAM_PRINT("No cameras found.\n");
        return EXIT_FAILURE;
    }

    // 2. get camera information
    if ( mConfig.func < CAM_FUNC_MAX ) {
        /* find camera based on function */
        for ( int i = 0; i < numCamera; i++ ) {
            CameraInfo camInfo;
            Camera1Interface::getCameraInfo(Camera1Interface::MODE_FWI, i, camInfo);
            CAM_PRINT(" i = %d , info.func = %d \n",i, camInfo.facing);
            if ( mConfig.func == CAM_FUNC_DEPTH) {
               if ( camInfo.facing == 0 ) {
                  mCamId = i;
                  CAM_PRINT("mCamId = %d , camera func = %d \n",mCamId, mConfig.func);
                  break;
               }
            } else {
               if ( camInfo.facing == mConfig.func ) {
                  mCamId = i;
                  CAM_PRINT("mCamId = %d , camera func = %d \n",mCamId, mConfig.func);
                  break;
               }
            }
        }
    } else {
        mCamId = -1;
        CAM_PRINT("Camera not found, ID be forced to -1\n");
        return EXIT_FAILURE;
    }

    // 3. create camera instance
    rc = Camera1Interface::createInstance(Camera1Interface::MODE_FWI, mCamId, &mCameraIF);
    if (rc != NO_ERROR) {
        CAM_PRINT("could not open camera %d, rc %d\n", mCamId, rc);
        return rc;
    }

    CAM_PRINT("Testing camera id=%d\n", mCamId);

    // 4. set callback functions
    mCameraIF->setCallbacks(this);

    return NO_ERROR;
}

int Camera1Test::takePicture()
{
    int rc = NO_ERROR;
    pthread_mutex_lock(&mLock);
    mIsPicTaking = true;
    CAM_PRINT("take picture\n");
    rc = mCameraIF->takePicture();
    if (rc != NO_ERROR) {
        CAM_PRINT("takePicture failed\n");
        pthread_mutex_unlock(&mLock);
        return rc;
    }

    struct timespec waitTime = getNextTime(TAKEPICTURE_TIMEOUT_MS);

    /* wait for picture done */
    while (mIsPicTaking == true) {
        rc = pthread_cond_timedwait(&cvPicDone, &mLock, &waitTime);
        if (rc == ETIMEDOUT) {
            CAM_PRINT("error: takePicture timed out\n");
            break;
        } else {
            mIsPicTaking = false;
        }
    }
    pthread_mutex_unlock(&mLock);
    return rc;
}

void Camera1Test::queryCapabilities()
{
    /* query capabilities */
    mCameraIF->mParams.getSupportedPreviewSizes(mCaps.pSizes);
    mCameraIF->mParams.getSupportedVideoSizes(mCaps.vSizes);
    mCameraIF->mParams.getSupportedPictureSizes(mCaps.picSizes);
    mCameraIF->mParams.getSupportedPictureSizes(mCaps.rawPicSizes);

    mCaps.previewFpsRanges   = mCameraIF->mParams.getSupportedPreviewFpsRanges();
    mCaps.previewFormats     = mCameraIF->mParams.getStringV(CameraParameters::KEY_SUPPORTED_PREVIEW_FORMATS);
    mCaps.focusModes         = mCameraIF->mParams.getStringV(CameraParameters::KEY_SUPPORTED_FOCUS_MODES);
    mCaps.wbModes            = mCameraIF->mParams.getStringV(CameraParameters::KEY_SUPPORTED_WHITE_BALANCE);
    mCaps.isoModes           = mCameraIF->mParams.getStringV(KEY_QC_SUPPORTED_ISO_MODES);
    mCaps.videoFpsMode       = mCameraIF->mParams.getIntV(KEY_QC_SUPPORTED_VIDEO_HIGH_FRAME_RATE_MODES);

    mCaps.brightness.min     = mCameraIF->mParams.getInt(KEY_QC_MIN_BRIGHTNESS);
    mCaps.brightness.max     = mCameraIF->mParams.getInt(KEY_QC_MAX_BRIGHTNESS);
    mCaps.brightness.step    = mCameraIF->mParams.getInt(KEY_QC_BRIGHTNESS_STEP);

    mCaps.sharpness.min      = mCameraIF->mParams.getInt(KEY_QC_MIN_SHARPNESS);
    mCaps.sharpness.max      = mCameraIF->mParams.getInt(KEY_QC_MAX_SHARPNESS);
    mCaps.sharpness.step     = mCameraIF->mParams.getInt(KEY_QC_SHARPNESS_STEP);

    mCaps.contrast.min       = mCameraIF->mParams.getInt(KEY_QC_MIN_CONTRAST);
    mCaps.contrast.max       = mCameraIF->mParams.getInt(KEY_QC_MAX_CONTRAST);
    mCaps.contrast.step      = mCameraIF->mParams.getInt(KEY_QC_CONTRAST_STEP);

    mCaps.rawSize            = mCameraIF->mParams.getString(KEY_QC_RAW_PICUTRE_SIZE);

    //mCaps.exposureRange      = mCameraIF->mParams.getManualExposureRange(mConfig.pSize, mConfig.fpsInfo.fps);
    //mCaps.gainRange          = mCameraIF->mParams.getManualGainRange(mConfig.pSize, mConfig.fpsInfo.fps);
}

void Camera1Test::printCapabilities()
{
    CAM_PRINT("Camera capabilities\n");

    CAM_PRINT("available preview sizes:\n");
    for (size_t i = 0; i < mCaps.pSizes.size(); i++) {
        CAM_PRINT("%d: %d x %d\n", i, mCaps.pSizes[i].width, mCaps.pSizes[i].height);
    }
    CAM_PRINT("available video sizes:\n");
    for (size_t i = 0; i < mCaps.vSizes.size(); i++) {
        CAM_PRINT("%d: %d x %d\n", i, mCaps.vSizes[i].width, mCaps.vSizes[i].height);
    }
    CAM_PRINT("available jpeg picture sizes:\n");
    for (size_t i = 0; i < mCaps.picSizes.size(); i++) {
        CAM_PRINT("%d: %d x %d\n", i, mCaps.picSizes[i].width, mCaps.picSizes[i].height);
    }
    CAM_PRINT("available raw picture sizes:\n");
    for (size_t i = 0; i < mCaps.rawPicSizes.size(); i++) {
        CAM_PRINT("%d: %d x %d\n", i, mCaps.rawPicSizes[i].width, mCaps.rawPicSizes[i].height);
    }
    CAM_PRINT("available preview formats:\n");
    for (size_t i = 0; i < mCaps.previewFormats.size(); i++) {
        CAM_PRINT("%d: %s\n", i, mCaps.previewFormats[i].c_str());
    }
    CAM_PRINT("available focus modes:\n");
    for (size_t i = 0; i < mCaps.focusModes.size(); i++) {
        CAM_PRINT("%d: %s\n", i, mCaps.focusModes[i].c_str());
    }
    CAM_PRINT("available whitebalance modes:\n");
    for (size_t i = 0; i < mCaps.wbModes.size(); i++) {
        CAM_PRINT("%d: %s\n", i, mCaps.wbModes[i].c_str());
    }
    CAM_PRINT("available ISO modes:\n");
    for (size_t i = 0; i < mCaps.isoModes.size(); i++) {
        CAM_PRINT("%d: %s\n", i, mCaps.isoModes[i].c_str());
    }
    CAM_PRINT("available brightness values:\n");
    CAM_PRINT("min=%d, max=%d, step=%d\n", mCaps.brightness.min,
           mCaps.brightness.max, mCaps.brightness.step);

    CAM_PRINT("available sharpness values:\n");
    CAM_PRINT("min=%d, max=%d, step=%d\n", mCaps.sharpness.min,
           mCaps.sharpness.max, mCaps.sharpness.step);

    CAM_PRINT("available contrast values:\n");
    CAM_PRINT("min=%d, max=%d, step=%d\n", mCaps.contrast.min,
           mCaps.contrast.max, mCaps.contrast.step);

    CAM_PRINT("available preview fps ranges:\n");
    for (size_t i = 0; i < mCaps.previewFpsRanges.size(); i++) {
        CAM_PRINT("%d: [%d, %d]\n", i, mCaps.previewFpsRanges[i].min,
               mCaps.previewFpsRanges[i].max);
    }
    CAM_PRINT("available video fps values:\n");
    for (size_t i = 0; i < mCaps.videoFpsMode.size(); i++) {
        CAM_PRINT("%d: %d\n", i, mCaps.videoFpsMode[i]);
    }

    CAM_PRINT("available manual exposure range: min = %lld , max = %lld \n", mCaps.exposureRange.min, mCaps.exposureRange.max);
    CAM_PRINT("available manual gain range: min = %d , max = %d \n", mCaps.gainRange.min, mCaps.gainRange.max);

    return;
}

/**
 * FUNCTION: setFPSindex
 *
 * scans through the supported fps values and returns index of
 * requested fps in the array of supported fps
 *
 * @param fps      : Required FPS  (Input)
 * @param pFpsIdx  : preview fps index (output)
 * @param vFpsIdx  : video fps index   (output)
 *
 *  */
int Camera1Test::setFPSindex(TestConfig & cfg, int &pFpsIdx, int &vFpsIdx)
{
    size_t i     =  0;
    int rc       =  NO_ERROR;
    int fps      =  cfg.fpsInfo.fps;

    if (cfg.testVideo == true) {
        fps = DEFAULT_CAMERA_FPS;
    }
    for (i = 0; i < mCaps.previewFpsRanges.size(); i++) {
        CAM_INFO("previewFpsRanges[%d] %d - %d, previewFps %d, fpsInfo.isFixed %d\n",
            i,
            mCaps.previewFpsRanges[i].min/1000,
            mCaps.previewFpsRanges[i].max/1000,
            fps,
            cfg.fpsInfo.isFixed);
        if ((mCaps.previewFpsRanges[i].max/1000 == fps) &&
            (mCaps.previewFpsRanges[i].max == mCaps.previewFpsRanges[i].min) &&
            (cfg.fpsInfo.isFixed == true)) {
            break;
        }
        if ((mCaps.previewFpsRanges[i].max/1000 == fps) &&
            (mCaps.previewFpsRanges[i].max != mCaps.previewFpsRanges[i].min)) {
            break;
        }
    }

    if (i >= mCaps.previewFpsRanges.size()) {
        pFpsIdx = -1;
        rc = -EINVAL;
    } else {
        pFpsIdx = i;
    }
    CAM_INFO("preview FPS: i %d, pFpsIdx %d", i, pFpsIdx);

    for (i = 0; i < mCaps.videoFpsMode.size(); i++) {
        CAM_INFO("videoFpsMode[%d] %d, video fps %d \n",
            i,
            mCaps.videoFpsMode[i],
            fps);

        if (fps == 30 * mCaps.videoFpsMode[i]) {
            break;
        }
        if (DEFAULT_CAMERA_FPS == 30 * mCaps.videoFpsMode[i]) {
            break;
        }
    }

    if (i >= mCaps.videoFpsMode.size()) {
        vFpsIdx = -1;
        // Currently do not support KEY_QC_VIDEO_HIGH_FRAME_RATE in C1H3.
        // So ingore the err of video HFR mdoe selecting.
        //rc = -EINVAL;
    } else {
        vFpsIdx = i;
    }
    CAM_INFO("video FPS: i %d, vFpsIdx %d", i, vFpsIdx);

    return rc;
}


void Camera1Test::setSnapshotParameters()
{
    size_t index;
    Vector<Size> supportedSnapshotSizes;

    if (mConfig.snapshotFormat == RAW_FORMAT) {
        CAM_PRINT("CamID[%d]: Setting snapshot format : raw \n",getCameraId());
        mCameraIF->mParams.setPictureFormat(QC_PIXEL_FORMAT_BAYER_MIPI_RAW_10BGGR);

        CAM_PRINT("CamID[%d]: raw picture size: %s\n",getCameraId(), mCaps.rawSize.c_str());
        supportedSnapshotSizes = mCaps.rawPicSizes;
        mCameraIF->mParams.set(KEY_QC_RAW_PICUTRE_SIZE, "640x480");
    } else {
        CAM_PRINT("CamID[%d]: Setting snapshot format : jpeg \n", getCameraId());
        supportedSnapshotSizes = mCaps.picSizes;
    }

    // Check requested snapshot resolution is supported for requested format
    if (mConfig.picSize.width == 99999 && mConfig.picSize.height == 99999 ) {
        if (supportedSnapshotSizes.size() == 0) {
            CAM_PRINT("CamID[%d]: Error: No snapshot resolution found for requested format \n",getCameraId());
            exit(1);
        }
        mConfig.picSize = supportedSnapshotSizes[0];
    } else {
        for (index = 0 ; index < supportedSnapshotSizes.size() ; index++) {
            if ( mConfig.picSize.width == supportedSnapshotSizes[index].width
                && mConfig.picSize.height == supportedSnapshotSizes[index].height)
            {
                mConfig.picSize = supportedSnapshotSizes[index];
                break;
            }
        }
        if (index >= supportedSnapshotSizes.size()) {
            CAM_PRINT("CamID[%d]: Error: Snapshot resolution %d x %d not supported for requested format \n",
                getCameraId(),mConfig.picSize.width,mConfig.picSize.height);
            exit(1);
        }
    }

    mCameraIF->mParams.setPictureSize(mConfig.picSize.width, mConfig.picSize.height);
    CAM_PRINT("CamID[%d]: Setting snapshot size : %d x %d \n", getCameraId(),
        mConfig.picSize.width, mConfig.picSize.height);

    if (mConfig.snapshotFormat == JPEG_FORMAT) {
        //mCameraIF->mParams.setPictureThumbNailSize(mConfig.picSize);
    }
}

int Camera1Test::setHiresCameraParameters()
{
    int focusModeIdx = 0;
    int pFpsIdx = 3;
    int vFpsIdx = 3;

    // focus mode
    for (size_t i = 0; i < mCaps.focusModes.size(); i++) {
        if (strcmp(mCaps.focusModes[i].c_str(),mConfig.focusModeStr.c_str()) == 0) {
           /*ignore focuse mode since no reqiurement*/
           //focusModeIdx=i;
        }
    }
    CAM_PRINT("CamID[%d]: setting focus mode: idx = %d , str = %s\n",
              getCameraId(),focusModeIdx,mCaps.focusModes[focusModeIdx].c_str());
    if (std::find(mCaps.focusModes.begin(), mCaps.focusModes.end(), mConfig.focusModeStr.c_str()) != mCaps.focusModes.end()){
         mCameraIF->mParams.setString(CameraParameters::KEY_FOCUS_MODE, mConfig.focusModeStr);
         CAM_PRINT("CamID[%d]: setting focusMode = %s \n", getCameraId(),mConfig.focusModeStr.c_str());
    } else {
       CAM_PRINT("CamID[%d]: Requested focusMode = %s not available \n", getCameraId(),mConfig.focusModeStr.c_str());
    }

    // ISO
    if (std::find(mCaps.isoModes.begin(), mCaps.isoModes.end(), mConfig.isoMode.c_str()) != mCaps.isoModes.end()){
       mCameraIF->mParams.setString(KEY_QC_ISO_MODE, mConfig.isoMode);
       CAM_PRINT("CamID[%d]: setting isoMode = %s \n", getCameraId(),mConfig.isoMode.c_str());
    } else {
       CAM_PRINT("CamID[%d]: Requested isoMode = %s not available \n",getCameraId(),mConfig.isoMode.c_str());
    }

    // WhiteBalance mode
    if (std::find(mCaps.wbModes.begin(), mCaps.wbModes.end(), mConfig.wbMode.c_str()) != mCaps.wbModes.end()){
        mCameraIF->mParams.setString(CameraParameters::KEY_WHITE_BALANCE, mConfig.wbMode);
        CAM_PRINT("CamID[%d]: setting wbMode = %s \n", getCameraId(), mConfig.wbMode.c_str());
    } else {
        CAM_PRINT("CamID[%d]: Requested wbMode = %s not available \n", getCameraId(),mConfig.wbMode.c_str());
    }

    // Sharpness
    if (mConfig.sharpnessValue != -1) {
        if (mConfig.sharpnessValue >= mCaps.sharpness.min && mConfig.sharpnessValue <= mCaps.sharpness.max){
            mCameraIF->mParams.set(KEY_QC_SHARPNESS, mConfig.sharpnessValue);
            CAM_PRINT("CamID[%d]: setting sharpness = %d \n", getCameraId(),mConfig.sharpnessValue);
        } else {
            CAM_PRINT("CamID[%d]: Requested sharpness value = %d not in range \n", getCameraId(),mConfig.sharpnessValue);
        }
    }

    if (mConfig.outputFormat == RAW_FORMAT) {
        /* Do not turn on videostream for tracking camera in RAW format */
        mConfig.testVideo = false;
        CAM_PRINT("CamID[%d]: Setting output = RAW_FORMAT for camera	\n", getCameraId());
        mCameraIF->mParams.set(CameraParameters::KEY_PREVIEW_FORMAT, CameraParameters::PIXEL_FORMAT_BAYER_RGGB);
    }

    CAM_PRINT("CamID[%d]: setting preview size: %dx%d\n", getCameraId(), mConfig.pSize.width, mConfig.pSize.height);
    mCameraIF->mParams.setPreviewSize(mConfig.pSize.width, mConfig.pSize.height);

    setSnapshotParameters();

    CAM_PRINT("CamID[%d]: setting video size: %dx%d\n", getCameraId(), mConfig.vSize.width, mConfig.vSize.height);
    mCameraIF->mParams.setVideoSize(mConfig.vSize.width, mConfig.vSize.height);

    /* Find index and set FPS  */
    int rc = setFPSindex(mConfig, pFpsIdx, vFpsIdx);
    if (NO_ERROR != rc) {
        return rc;
    }

    CAM_PRINT("CamID[%d]: setting preview fps range: %d, %d ( idx = %d ) \n",
        getCameraId(), mCaps.previewFpsRanges[pFpsIdx].min,
        mCaps.previewFpsRanges[pFpsIdx].max, pFpsIdx);
    mCameraIF->mParams.setPreviewFpsRange(mCaps.previewFpsRanges[pFpsIdx].min,
                               mCaps.previewFpsRanges[pFpsIdx].max);

    if (vFpsIdx >= 0) {
        CAM_PRINT("CamID[%d]: setting video fps: %d ( idx = %d )\n", getCameraId(), mCaps.videoFpsMode[vFpsIdx], vFpsIdx );
        mCameraIF->mParams.set(KEY_QC_VIDEO_HIGH_FRAME_RATE, mCaps.videoFpsMode[vFpsIdx]);
    }

    CAM_PRINT("CamID[%d]: setting antibanding: %s \n", getCameraId(),mConfig.antibanding.c_str());
    mCameraIF->mParams.setString(CameraParameters::KEY_ANTIBANDING, mConfig.antibanding);

    mCameraIF->mParams.set(KEY_QC_STATS_LOGGING_MASK, mConfig.statsLogMask);

    return mCameraIF->setParameters(mCameraIF->mParams);
}

int Camera1Test::setTrackingCameraParameters()
{
    int focusModeIdx = 0;
    int pFpsIdx = 3;
    int vFpsIdx = 3;

    // focus mode
    for (size_t i = 0; i < mCaps.focusModes.size(); i++) {
        if (strcmp(mCaps.focusModes[i].c_str(),mConfig.focusModeStr.c_str()) == 0) {
           /*ignore focuse mode since no reqiurement*/
           //focusModeIdx=i;
        }
    }
    CAM_PRINT("CamID[%d]: setting focus mode: idx = %d , str = %s\n",
              getCameraId(),focusModeIdx,mCaps.focusModes[focusModeIdx].c_str());
    if (std::find(mCaps.focusModes.begin(), mCaps.focusModes.end(), mConfig.focusModeStr.c_str()) != mCaps.focusModes.end()){
         mCameraIF->mParams.setString(CameraParameters::KEY_FOCUS_MODE, mConfig.focusModeStr);
         CAM_PRINT("CamID[%d]: setting focusMode = %s \n", getCameraId(),mConfig.focusModeStr.c_str());
    } else {
       CAM_PRINT("CamID[%d]: Requested focusMode = %s not available \n", getCameraId(),mConfig.focusModeStr.c_str());
    }

    // ISO
    if (std::find(mCaps.isoModes.begin(), mCaps.isoModes.end(), mConfig.isoMode.c_str()) != mCaps.isoModes.end()){
       mCameraIF->mParams.setString(KEY_QC_ISO_MODE, mConfig.isoMode);
       CAM_PRINT("CamID[%d]: setting isoMode = %s \n", getCameraId(),mConfig.isoMode.c_str());
    } else {
       CAM_PRINT("CamID[%d]: Requested isoMode = %s not available \n",getCameraId(),mConfig.isoMode.c_str());
    }

    // WhiteBalance mode
    if (std::find(mCaps.wbModes.begin(), mCaps.wbModes.end(), mConfig.wbMode.c_str()) != mCaps.wbModes.end()){
        mCameraIF->mParams.setString(CameraParameters::KEY_WHITE_BALANCE, mConfig.wbMode);
        CAM_PRINT("CamID[%d]: setting wbMode = %s \n", getCameraId(), mConfig.wbMode.c_str());
    } else {
        CAM_PRINT("CamID[%d]: Requested wbMode = %s not available \n", getCameraId(),mConfig.wbMode.c_str());
    }

    // Sharpness
    if (mConfig.sharpnessValue != -1) {
        if (mConfig.sharpnessValue >= mCaps.sharpness.min && mConfig.sharpnessValue <= mCaps.sharpness.max){
            mCameraIF->mParams.set(KEY_QC_SHARPNESS, mConfig.sharpnessValue);
            CAM_PRINT("CamID[%d]: setting sharpness = %d \n", getCameraId(),mConfig.sharpnessValue);
        } else {
            CAM_PRINT("CamID[%d]: Requested sharpness value = %d not in range \n", getCameraId(),mConfig.sharpnessValue);
        }
    }

    if (mConfig.outputFormat == RAW_FORMAT) {
        /* Do not turn on videostream for tracking camera in RAW format */
        mConfig.testVideo = false;
        CAM_PRINT("CamID[%d]: Setting output = RAW_FORMAT for camera	\n", getCameraId());
        mCameraIF->mParams.set(CameraParameters::KEY_PREVIEW_FORMAT, CameraParameters::PIXEL_FORMAT_BAYER_RGGB);
    }

    CAM_PRINT("CamID[%d]: setting preview size: %dx%d\n", getCameraId(), mConfig.pSize.width, mConfig.pSize.height);
    mCameraIF->mParams.setPreviewSize(mConfig.pSize.width, mConfig.pSize.height);

    setSnapshotParameters();

    CAM_PRINT("CamID[%d]: setting video size: %dx%d\n", getCameraId(), mConfig.vSize.width, mConfig.vSize.height);
    mCameraIF->mParams.setVideoSize(mConfig.vSize.width, mConfig.vSize.height);

    /* Find index and set FPS  */
    int rc = setFPSindex(mConfig, pFpsIdx, vFpsIdx);
    if (NO_ERROR != rc) {
        return rc;
    }

    CAM_PRINT("CamID[%d]: setting preview fps range: %d, %d ( idx = %d ) \n",
        getCameraId(), mCaps.previewFpsRanges[pFpsIdx].min,
        mCaps.previewFpsRanges[pFpsIdx].max, pFpsIdx);
    mCameraIF->mParams.setPreviewFpsRange(mCaps.previewFpsRanges[pFpsIdx].min,
                               mCaps.previewFpsRanges[pFpsIdx].max);

    if (vFpsIdx >= 0) {
        CAM_PRINT("CamID[%d]: setting video fps: %d ( idx = %d )\n", getCameraId(), mCaps.videoFpsMode[vFpsIdx], vFpsIdx );
        mCameraIF->mParams.set(KEY_QC_VIDEO_HIGH_FRAME_RATE, mCaps.videoFpsMode[vFpsIdx]);
    }

    CAM_PRINT("CamID[%d]: setting antibanding: %s \n", getCameraId(),mConfig.antibanding.c_str());
    mCameraIF->mParams.setString(CameraParameters::KEY_ANTIBANDING, mConfig.antibanding);

    mCameraIF->mParams.set(KEY_QC_STATS_LOGGING_MASK, mConfig.statsLogMask);

    return mCameraIF->setParameters(mCameraIF->mParams);
}

int Camera1Test::setDepthCameraParameters()
{
    int focusModeIdx = 0;
    int pFpsIdx = 3;
    int vFpsIdx = 3;

    // focus mode
    for (size_t i = 0; i < mCaps.focusModes.size(); i++) {
        if (strcmp(mCaps.focusModes[i].c_str(),mConfig.focusModeStr.c_str()) == 0) {
           /*ignore focuse mode since no reqiurement*/
           //focusModeIdx=i;
        }
    }
    CAM_PRINT("CamID[%d]: setting focus mode: idx = %d , str = %s\n",
              getCameraId(),focusModeIdx,mCaps.focusModes[focusModeIdx].c_str());
    if (std::find(mCaps.focusModes.begin(), mCaps.focusModes.end(), mConfig.focusModeStr.c_str()) != mCaps.focusModes.end()){
         mCameraIF->mParams.setString(CameraParameters::KEY_FOCUS_MODE, mConfig.focusModeStr);
         CAM_PRINT("CamID[%d][Depth]: setting focusMode = %s \n", getCameraId(),mConfig.focusModeStr.c_str());
    } else {
       CAM_PRINT("CamID[%d][Depth]: Requested focusMode = %s not available \n", getCameraId(),mConfig.focusModeStr.c_str());
    }

    // ISO
    if (std::find(mCaps.isoModes.begin(), mCaps.isoModes.end(), mConfig.isoMode.c_str()) != mCaps.isoModes.end()){
       mCameraIF->mParams.setString(KEY_QC_ISO_MODE, mConfig.isoMode);
       CAM_PRINT("CamID[%d][Depth]: setting isoMode = %s \n", getCameraId(),mConfig.isoMode.c_str());
    } else {
       CAM_PRINT("CamID[%d][Depth]: Requested isoMode = %s not available \n",getCameraId(),mConfig.isoMode.c_str());
    }

    // WhiteBalance mode
    if (std::find(mCaps.wbModes.begin(), mCaps.wbModes.end(), mConfig.wbMode.c_str()) != mCaps.wbModes.end()){
        mCameraIF->mParams.setString(CameraParameters::KEY_WHITE_BALANCE, mConfig.wbMode);
        CAM_PRINT("CamID[%d][Depth]: setting wbMode = %s \n", getCameraId(), mConfig.wbMode.c_str());
    } else {
        CAM_PRINT("CamID[%d][Depth]: Requested wbMode = %s not available \n", getCameraId(),mConfig.wbMode.c_str());
    }

    // Sharpness
    if (mConfig.sharpnessValue != -1) {
        if (mConfig.sharpnessValue >= mCaps.sharpness.min && mConfig.sharpnessValue <= mCaps.sharpness.max){
            mCameraIF->mParams.set(KEY_QC_SHARPNESS, mConfig.sharpnessValue);
            CAM_PRINT("CamID[%d][Depth]: setting sharpness = %d \n", getCameraId(),mConfig.sharpnessValue);
        } else {
            CAM_PRINT("CamID[%d][Depth]: Requested sharpness value = %d not in range \n", getCameraId(),mConfig.sharpnessValue);
        }
    }

    if (mConfig.outputFormat == DEPTH_Y16_FORMAT) {
        /* Do not turn on videostream for tracking camera in RAW format */
        mConfig.testVideo = false;
        mConfig.testSnapshot= false;
        CAM_PRINT("CamID[%d][Depth]: Setting output = DEPTH_Y16_FORMAT for camera	\n", getCameraId());
        mCameraIF->mParams.set(CameraParameters::KEY_PREVIEW_FORMAT, CameraParameters::PIXEL_FORMAT_DEPTH_Y16);
    }

    CAM_PRINT("CamID[%d][Depth]: setting preview size: %dx%d\n", getCameraId(), mConfig.pSize.width, mConfig.pSize.height);
    mCameraIF->mParams.setPreviewSize(mConfig.pSize.width, mConfig.pSize.height);

    setSnapshotParameters();

    CAM_PRINT("CamID[%d][Depth]: setting video size: %dx%d\n", getCameraId(), mConfig.vSize.width, mConfig.vSize.height);
    mCameraIF->mParams.setVideoSize(mConfig.vSize.width, mConfig.vSize.height);

    /* Find index and set FPS  */
    int rc = setFPSindex(mConfig, pFpsIdx, vFpsIdx);
    if (NO_ERROR != rc) {
        return rc;
    }

    CAM_PRINT("CamID[%d][Depth]: setting preview fps range: %d, %d ( idx = %d ) \n",
        getCameraId(), mCaps.previewFpsRanges[pFpsIdx].min,
        mCaps.previewFpsRanges[pFpsIdx].max, pFpsIdx);
    mCameraIF->mParams.setPreviewFpsRange(mCaps.previewFpsRanges[pFpsIdx].min,
                               mCaps.previewFpsRanges[pFpsIdx].max);

    if (vFpsIdx >= 0) {
        CAM_PRINT("CamID[%d][Depth]: setting video fps: %d ( idx = %d )\n", getCameraId(), mCaps.videoFpsMode[vFpsIdx], vFpsIdx );
        mCameraIF->mParams.set(KEY_QC_VIDEO_HIGH_FRAME_RATE, mCaps.videoFpsMode[vFpsIdx]);
    }

    CAM_PRINT("CamID[%d][Depth]: setting antibanding: %s \n", getCameraId(),mConfig.antibanding.c_str());
    mCameraIF->mParams.setString(CameraParameters::KEY_ANTIBANDING, mConfig.antibanding);

    mCameraIF->mParams.set(KEY_QC_STATS_LOGGING_MASK, mConfig.statsLogMask);

    return mCameraIF->setParameters(mCameraIF->mParams);
}
/**
 *  FUNCTION : setParameters
 *
 *  - When camera is opened, it is initialized with default set
 *    of parameters.
 *  - This function sets required parameters based on camera and
 *    usecase
 *  - params_setXXX and params_set  only updates parameter
 *    values in a local object.
 *  - mCameraIF->mParams.commit() function will update the hardware
 *    settings with the current state of the parameter object
 *  - Some functionality will not be application for all for
 *    sensor modules. for eg. tracking camera sensor does not support
 *    autofocus/focus mode.
 *  - Reference setting for different sensors and format are
 *    provided in this function.
 *
 *  */
int Camera1Test::setParameters()
{
    int focusModeIdx = 0;
    int pFpsIdx = 3;
    int vFpsIdx = 3;
    int ret = 0;

    switch ( mConfig.func ) {
        case CAM_FUNC_HIRES:
            ret = this->setHiresCameraParameters();
            break;
        case CAM_FUNC_TRACKING:
            ret = this->setTrackingCameraParameters();
            break;
        case CAM_FUNC_STEREO:
        case CAM_FUNC_LEFT_SENSOR:
        case CAM_FUNC_RIGHT_SENSOR:
            break;
        case CAM_FUNC_DEPTH:
            ret = this->setDepthCameraParameters();
            break;
        default:
            CAM_PRINT("invalid sensor function \n");
            ret = EXIT_FAILURE;
    }

    return ret;
}

/**
 *  FUNCTION : setPostParameters
 *
 *  - This function sets required parameters based on camera and
 *    usecase after starting preview
 *
 *  */
int Camera1Test::setPostParameters()
{
    switch(mConfig.func)
    {
        case CAM_FUNC_HIRES:
            {
                mCameraIF->mParams.set(KEY_QC_EXPOSURE_TIME, mConfig.expTimeValue);
                mCameraIF->mParams.setString(KEY_QC_ISO_MODE, mConfig.isoMode);
                CAM_PRINT("Setting exposure time value = %d , iso value = %s\n",
                    mConfig.expTimeValue, mConfig.isoMode.c_str());
            }
            break;
        case CAM_FUNC_TRACKING:
            {
                 mCameraIF->mParams.set(KEY_QC_EXPOSURE_MANUAL, mConfig.exposureValue);
                 mCameraIF->mParams.set(KEY_QC_GAIN_MANUAL, mConfig.gainValue);
                 CAM_PRINT("Setting exposure value =  %d , gain value = %d \n", mConfig.exposureValue, mConfig.gainValue );
            }
            break;
        case CAM_FUNC_STEREO:
        case CAM_FUNC_LEFT_SENSOR:
        case CAM_FUNC_RIGHT_SENSOR:
            {
                 mCameraIF->mParams.set(KEY_QC_EXPOSURE_MANUAL, mConfig.exposureValue);
                 mCameraIF->mParams.set(KEY_QC_GAIN_MANUAL, mConfig.gainValue);
                 mCameraIF->mParams.set(KEY_QC_VERTICAL_FLIP, (int)true);
                 mCameraIF->mParams.set(KEY_QC_HORIZONTAL_MIRROR, (int)true);
                 CAM_PRINT("Setting exposure value =  %d , gain value = %d \n",
                     mConfig.exposureValue, mConfig.gainValue);
            }
            break;
        case CAM_FUNC_DEPTH:
            break;
        default:
            {
                CAM_PRINT("Invalid camera cofig type \n");
                return -EINVAL;
            }
            break;

    }
    
    return mCameraIF->setParameters(mCameraIF->mParams);;
}

void Camera1Test::run()
{
    int rc = EXIT_SUCCESS;

    // 1. Camera initial 
    rc = initialize();
    if (NO_ERROR != rc) {
        goto del_camera;
		//return rc;
    }
    CAM_PRINT("CamId[%d], initialize done \n",getCameraId());

    // 2. get initial parameters
    mCameraIF->mParams = mCameraIF->getParameters();
    mCameraIF->mParams.dump();
    CAM_PRINT("CamId[%d], getParameters done \n",getCameraId());

    // 3. Query and print Capabilities
    queryCapabilities();
    CAM_PRINT("CamId[%d], queryCapabilities done \n",getCameraId());

    if (mConfig.infoMode) {
        printCapabilities();
        goto del_camera;
    }

    // 4. Set camera parameters
    rc = setParameters();
    if (NO_ERROR != rc) {
        CAM_PRINT("CamId[%d], setParameters failed \n",getCameraId());
        printUsageExit(0);
        goto del_camera;
    }
    CAM_PRINT("CamId[%d], setParameters done \n",getCameraId());

    // 5. starts the preview stream. At every preview frame onPreviewFrame( ) callback is invoked
    CAM_PRINT("CamId[%d], starting preview \n",getCameraId());
    rc = mCameraIF->startPreview();
    if (NO_ERROR != rc) {
        CAM_PRINT("CamId[%d], startPreview failed \n",getCameraId());
        goto del_camera;
    }
    CAM_PRINT("CamId[%d], start preview done \n",getCameraId());

#if 0
    // 6. set camera parameters after preview is ready
    rc = setPostParameters();
    if (NO_ERROR != rc) {
        CAM_PRINT("setPostParameters failed \n");
        printUsageExit(0);
        goto del_camera;
    }
#endif
    // 7. starts video stream. At every video frame onVideoFrame( )  callback is invoked
    if (mConfig.testVideo  == true) {
        CAM_PRINT("CamId[%d], start recording \n",getCameraId());
        mCameraIF->startRecording();
    }

    // 8. snapshot
    if (mConfig.testSnapshot == true) {
        CAM_PRINT("CamId[%d], waiting for 2 seconds for exposure to settle... \n",getCameraId());
        /* sleep required to settle the exposure before taking snapshot.
           This app does not provide interactive feedback to user
           about the exposure */
        sleep(2);

        CAM_PRINT("CamId[%d], taking picture \n",getCameraId());
        rc = takePicture();
        if (NO_ERROR != rc) {
            CAM_PRINT("CamId[%d], takePicture failed \n",getCameraId());
            goto del_camera;;
        }
    }

    /* Put the main/run thread to sleep and process the frames in the callbacks */
    CAM_PRINT("CamId[%d], waiting for %d seconds ... \n",getCameraId(), mConfig.runTime);
    sleep(mConfig.runTime);

    // 9. After the sleep interval stop preview stream, stop video stream and end application
    if (mConfig.testVideo  == true) {
        CAM_PRINT("CamId[%d], stop recording \n",getCameraId());
        mCameraIF->stopRecording();
    }

    // 10. stop preview
    CAM_PRINT("CamId[%d], stopping preview \n",getCameraId());
    mCameraIF->stopPreview();
    CAM_PRINT("CamId[%d], stop preview done \n",getCameraId());

    CAM_PRINT("CamId[%d], Average preview FPS = %.2f \n",getCameraId(), mPreviewFpsAvg);
    if (mConfig.testVideo  == true)
        CAM_PRINT("CamId[%d], Average video FPS = %.2f \n",getCameraId(), mVideoFpsAvg);

del_camera:
    // 11. release camera device
    Camera1Interface::deleteInstance(&mCameraIF);
    //return rc;
}

/**
 *  FUNCTION: setDefaultConfig
 *
 *  set default config based on camera module
 *
 * */
static int setDefaultConfig(TestConfig *cfg) {

    cfg->outputFormat        = YUV_FORMAT;
    cfg->dumpFrames          = false;
    cfg->runTime             = 10;
    cfg->infoMode            = false;
    cfg->testVideo           = false;
    cfg->testSnapshot        = false;
    cfg->exposureValue       = DEFAULT_EXPOSURE_VALUE;  /* Default exposure value */
    cfg->gainValue           = DEFAULT_GAIN_VALUE;      /* Default gain value */
    cfg->expTimeValue        = DEFAULT_EXPOSURE_TIME_VALUE;
    cfg->fpsInfo.fps         = DEFAULT_CAMERA_FPS;
    cfg->fpsInfo.isFixed     = false;
    cfg->logLevel            = CAM_LOG_DEBUG;
    cfg->snapshotFormat      = JPEG_FORMAT;
    cfg->statsLogMask        = STATS_NO_LOG;
    cfg->storagePath         = 0;
    cfg->numSnapshot         = 1;
    cfg->sharpnessValue      = -1;
    cfg->testContrastToneMap = false;
    cfg->focusModeStr        = string(VALUE_OFF);
    cfg->antibanding         = string(VALUE_OFF);
    cfg->isoMode             = string(ISO_AUTO);
    cfg->wbMode              = string(CameraParameters::WHITE_BALANCE_AUTO);

    switch (cfg->func) {
    case CAM_FUNC_HIRES:
        cfg->pSize        = HDSize;
        cfg->vSize        = HDSize;
        cfg->picSize      = HDSize;
        break;
    case CAM_FUNC_TRACKING:
        cfg->pSize        = VGASize;
        cfg->vSize        = VGASize;
        cfg->picSize      = VGASize;
        cfg->outputFormat = RAW_FORMAT;
        break;
    case CAM_FUNC_STEREO:
        cfg->pSize       = stereoVGASize;
        cfg->vSize       = stereoVGASize;
        cfg->picSize     = stereoVGASize;
        break;
    case CAM_FUNC_RIGHT_SENSOR:
        cfg->pSize       = VGASize;
        cfg->vSize       = VGASize;
        cfg->picSize     = VGASize;
        break;
    case CAM_FUNC_LEFT_SENSOR:
        cfg->pSize       = VGASize;
        cfg->vSize       = VGASize;
        cfg->picSize     = VGASize;
        break;
    case CAM_FUNC_DEPTH:
        cfg->pSize       = HDSize;
        cfg->vSize       = HDSize;
        cfg->picSize     = HDSize;
        cfg->outputFormat= DEPTH_Y16_FORMAT;
        break;
    default:
        CAM_PRINT("invalid sensor function \n");
        break;
    }
    return 0;
}

/**
 *  FUNCTION: parseCommandline
 *
 *  parses commandline options and populates the config
 *  data structure
 *
 *  */
static TestConfig parseCommandline(int argc, char* argv[])
{
    TestConfig cfg;
    int c;

    cfg.func = CAM_FUNC_HIRES;
    while ((c = getopt(argc, argv, "hdt:io:e:g:p:v:s:f:r:V:j:S:u:P:b:A:W:E:I:N:C")) != -1) {
        switch (c) {
        case 'f':
            {
                string str(optarg);
                if (str == "hires") {
                    cfg.func = CAM_FUNC_HIRES;
                } else if (str == "tracking") {
                    cfg.func = CAM_FUNC_TRACKING;
                } else if (str == "stereo") {
                    cfg.func = CAM_FUNC_STEREO;
                } else if (str == "left") {
                    cfg.func = CAM_FUNC_LEFT_SENSOR;
                } else if (str == "right") {
                    cfg.func = CAM_FUNC_RIGHT_SENSOR;
                } else if (str == "depth") {
                    cfg.func = CAM_FUNC_DEPTH;
                }
                break;
            }
        case '?':
            break;
        default:
            break;
        }
    }
    setDefaultConfig(&cfg);

    optind = 1;
    while ((c = getopt(argc, argv, "hdt:io:e:g:p:v:s:f:r:V:j:S:u:P:b:A:W:E:I:N:C")) != -1) {
        switch (c) {
        case 't':
            cfg.runTime = atoi(optarg);
            break;
         case 'p':
            {
                string str(optarg);
                if (str == "4k") {
                    cfg.pSize = UHDSize;
                } else if (str == "1080p") {
                    cfg.pSize = FHDSize;
                } else if (str == "720p") {
                    cfg.pSize = HDSize;
                } else if (str == "VGA") {
                    cfg.pSize = VGASize;
                } else if (str == "QVGA") {
                    cfg.pSize = QVGASize;
                } else if (str == "stereoVGA") {
                    cfg.pSize = stereoVGASize;
                } else if (str == "stereoQVGA") {
                    cfg.pSize = stereoQVGASize;
                }
                break;
            }
        case 'v':
            {
                string str(optarg);
                if (str == "4k") {
                    cfg.vSize = UHDSize;
                    cfg.testVideo = true;
                } else if (str == "1080p") {
                    cfg.vSize = FHDSize;
                    cfg.testVideo = true;
                } else if (str == "720p") {
                    cfg.vSize = HDSize;
                    cfg.testVideo = true;
                } else if (str == "VGA") {
                    cfg.vSize = VGASize;
                    cfg.testVideo = true;
                } else if (str == "QVGA") {
                    cfg.vSize = QVGASize;
                    cfg.testVideo = true;
                } else if (str == "stereoVGA") {
                    cfg.vSize = stereoVGASize;
                    cfg.testVideo = true;
                } else if (str == "stereoQVGA"){
                    cfg.vSize = stereoQVGASize;
                    cfg.testVideo = true;
                } else if (str == "disable"){
                    cfg.testVideo = false;
                }
                break;
            }
        case 'b':
            cfg.numSnapshot = atoi(optarg);
            CAM_PRINT("Not support setting numbers of snapshot now \n");
            break;
       case 's':
            {
                string str(optarg);
                if (str == "MAX") {
                    cfg.picSize.height = 99999;
                    cfg.picSize.width  = 99999;
                } else if (str == "4k") {
                    cfg.picSize = UHDSize;
                } else if (str == "5M") {
                    cfg.picSize = FIVEMegaSize;
                } else if (str == "1080p") {
                    cfg.picSize = FHDSize;
                } else if (str == "720p") {
                    cfg.picSize = HDSize;
                } else if (str == "VGA") {
                    cfg.picSize = VGASize;
                } else if (str == "QVGA") {
                    cfg.picSize = QVGASize;
                } else if (str == "stereoVGA") {
                    cfg.picSize = stereoVGASize;
                } else if (str == "stereoQVGA") {
                    cfg.picSize = stereoQVGASize;
                }
                cfg.testSnapshot = true;
                break;
            }
        case 'd':
            cfg.dumpFrames = true;
            break;
        case 'i':
            cfg.infoMode = true;
            break;
        case 'e':
            cfg.exposureValue =  atoi(optarg);
            if (cfg.exposureValue < MIN_EXPOSURE_VALUE || cfg.exposureValue > MAX_EXPOSURE_VALUE) {
                CAM_PRINT("Invalid exposure value. Using default\n");
                cfg.exposureValue = DEFAULT_EXPOSURE_VALUE;
            }
            break;
        case 'g':
            cfg.gainValue =  atoi(optarg);
            if (cfg.gainValue < MIN_GAIN_VALUE || cfg.gainValue > MAX_GAIN_VALUE) {
                CAM_PRINT("Invalid exposure value. Using default\n");
                cfg.gainValue = DEFAULT_GAIN_VALUE;
            }
            break;
        case 'E':
            cfg.expTimeValue = atoi(optarg);
            if (cfg.expTimeValue <= 0 || cfg.expTimeValue > 1000) {
                CAM_PRINT("Invalid exposure time value. Using default\n");
                cfg.expTimeValue = DEFAULT_EXPOSURE_TIME_VALUE;
            }
            break;
        case 'r':
            cfg.fpsInfo.fps = atoi(optarg);
            cfg.fpsInfo.isFixed = true;
            if (!(cfg.fpsInfo.fps    == 15
                  || cfg.fpsInfo.fps == 30
                  || cfg.fpsInfo.fps == 60
                  || cfg.fpsInfo.fps == 90
                  || cfg.fpsInfo.fps == 120)) {
                cfg.fpsInfo.fps = DEFAULT_CAMERA_FPS;
                CAM_PRINT("Invalid fps values. Using default = %d ", cfg.fpsInfo.fps);
            }
            break;
        case 'o':
            {
                int outputFormat = atoi(optarg);
                switch (outputFormat) {
                case YUV_FORMAT: // 0
                    cfg.outputFormat = YUV_FORMAT;
                    break;
                case RAW_FORMAT: // 1
                    if (cfg.func == CAM_FUNC_TRACKING
                        || cfg.func == CAM_FUNC_LEFT_SENSOR
                        || cfg.func == CAM_FUNC_RIGHT_SENSOR) {
                        cfg.outputFormat = RAW_FORMAT;
                        cfg.testVideo = false;
                    } else {
                        CAM_PRINT("Invalid format for sensor \n");
                        printUsageExit(0);
                    }
                    break;
                case DEPTH_Y16_FORMAT: //2//2, only for depth camera module
                    cfg.outputFormat = DEPTH_Y16_FORMAT;
                    break;
                default:
                    CAM_PRINT("Invalid format. Setting to default YUV_FORMAT");
                    cfg.outputFormat = YUV_FORMAT;
                    break;
                }
            }
            break;
        case 'j':
            {
                string str(optarg);
                if (str == "jpeg") {
                    cfg.snapshotFormat = JPEG_FORMAT;
                } else if (str == "raw") {
                    cfg.snapshotFormat = RAW_FORMAT;
                }else {
                    CAM_PRINT("invalid snapshot format \"%s\", using default\n", optarg);
                }
                break;
            }
        case 'V':
            cfg.logLevel = (AppLoglevel)atoi(optarg);
            break;
        case 'S':
            cfg.statsLogMask = (int)strtol(optarg, NULL, 0);
            break;
        case 'f':
            break;
        case 'u':
            cfg.focusModeStr = optarg;
            break;
        case 'P':
            cfg.storagePath = (int)atoi(optarg);
            switch (cfg.storagePath) {
                 case 0: /* Default Path */
                     CAM_PRINT("Default Path\n");
                     break;
                 case 1:
                     if(access(QCAMERA_DUMP_LOCATION, 0)==0)
                         CAM_PRINT("%s already created!\n",QCAMERA_DUMP_LOCATION);
                     else{
                         int status = mkdir(QCAMERA_DUMP_LOCATION, 0666);
                         if(status==0)
                             CAM_PRINT("create %s!\n",QCAMERA_DUMP_LOCATION);
                         else{
                             CAM_PRINT("create storage path failed, Setting to default path\n");
                             cfg.storagePath = 0;
                         }
                     }
                     break;
                 default:
                     CAM_PRINT("Invalid storage path. Setting to default path\n");
                     cfg.storagePath = 0;
                     break;
            }
            break;
        case 'A':
            {
                cfg.antibanding = optarg;
            }
            break;
        case 'I':
            {
                string str(optarg);
                if (str == "auto") {
                    cfg.isoMode = string(ISO_AUTO);
                }else if (str == "hjr") {
                    cfg.isoMode = string(ISO_HJR);
                }else if (str == "100") {
                    cfg.isoMode = string(ISO_100);
                }else if (str == "100") {
                    cfg.isoMode = string(ISO_200);
                }else if (str == "200") {
                    cfg.isoMode = string(ISO_200);
                }else if (str == "400") {
                    cfg.isoMode = string(ISO_400);
                }else if (str == "800") {
                    cfg.isoMode = string(ISO_800);
                }else if (str == "1600") {
                    cfg.isoMode = string(ISO_1600);
                }else if (str == "3200") {
                    cfg.isoMode = string(ISO_3200);
                }else{
                    CAM_PRINT("Error: Invalid iso mode requested \n");
                }
            }
            break;
        case 'W':
            cfg.wbMode = optarg;
            break;
        case 'N':
            cfg.sharpnessValue = atoi(optarg);
            break;
        case 'C':
            cfg.testContrastToneMap = true;
            CAM_PRINT("Not support test contrast tone map now \n");
            break;
        case 'h':
        case '?':
            printUsageExit(0);
        default:
            abort();
        }
    }
    return cfg;
}

static void setLogMask(TestConfig config)
{
    /* setup syslog level */
    if (config.logLevel == CAM_LOG_SILENT) {
        setlogmask(LOG_UPTO(LOG_EMERG));
    } else if (config.logLevel == CAM_LOG_DEBUG) {
        setlogmask(LOG_UPTO(LOG_DEBUG));
    } else if (config.logLevel == CAM_LOG_INFO) {
        setlogmask(LOG_UPTO(LOG_INFO));
    } else if (config.logLevel == CAM_LOG_ERROR) {
        setlogmask(LOG_UPTO(LOG_ERR));
    }
    openlog(NULL, LOG_NDELAY, LOG_DAEMON);
}
void PrintCameraConfig(TestConfig *config)
{
	CAM_PRINT("\n=============================start======================================\n");
	CAM_PRINT("config.func %d\n", config->func);
	CAM_PRINT("config.testvideo %d\n", config->testVideo);
	CAM_PRINT("config.testSnapshot %d\n", config->testSnapshot);
	CAM_PRINT("config.previewSize %dx%d\n", config->pSize.width, config->pSize.height);
	CAM_PRINT("config.previewOutput %d\n", config->outputFormat);
	CAM_PRINT("config.videoSize %dx%d\n", config->vSize.width, config->vSize.height);
	CAM_PRINT("config.snapshotSize %dx%d\n", config->picSize.width, config->picSize.height);
	CAM_PRINT("config.runTime %ds\n", config->runTime);
	CAM_PRINT("config.dumpframes %d\n", config->dumpFrames);
	CAM_PRINT("=============================-end-======================================\n");
}
int32_t ParseConfig(char *fileName, TestConfig *camconfig) {

  FILE *fp;

  bool isStreamReadCompleted = false;
  const int MAX_LINE = 128;
  char line[MAX_LINE];
  char *ptr = line;
  char value[MAX_LINE];
  char key[25];
  uint32_t id = 0;
  int32_t camera_index = -1;

  if (!(fp = fopen(fileName, "r"))) {
    ALOGE("failed to open config file: %s", fileName);
    return -1;
  }

  while (fgets(line, MAX_LINE - 1, fp)) {
    if ((line[0] == '\n') || (line[0] == '/') || line[0] == ' ')
      continue;
    strtok_r(line, "\n", &ptr);
    memset(value, 0x0, sizeof(value));
    memset(key, 0x0, sizeof(key));
#if 0
    if (isStreamReadCompleted) {
      track_info = {};
      isStreamReadCompleted = false;
    }
#endif
    int len = strlen(line);
    int i, j = 0;
#if 0
    // This assumes new stream params always start with #
    if (!strcspn(line, "#")) {
      id++;
      continue;
    }

    if (current_camera_info) {
      if ((id > 0) && (id > current_camera_info->numStream)) {
        break;
      }
    }
#endif
    int pos = strcspn(line, ":");
    for (i = 0; i < pos; i++) {
      if (line[i] != ' ') {
        key[j] = line[i];
        j++;
      }
    }

    key[j] = '\0';
    j = 0;
    for (i = pos + 1; i < len; i++) {
      if (line[i] != ' ') {
        value[j] = line[i];
        j++;
      }
    }
    value[j] = '\0';

    CAM_PRINT("%s: get the key[%d] %s value[%d] %s success\n",__FUNCTION__,i,key,i,value);

    if (!strncmp("CameraName", key, strlen("CameraName"))) {
        if (!strncmp("hires", value, strlen("hires"))) {
            camconfig->func = CAM_FUNC_HIRES;
        } else if (!strncmp("tracking", value, strlen("tracking"))) {
            camconfig->func = CAM_FUNC_TRACKING;
        } else if (!strncmp("stereo", value, strlen("stereo"))) {
            camconfig->func = CAM_FUNC_STEREO;
        } else if (!strncmp("left", value, strlen("left"))) {
            camconfig->func = CAM_FUNC_LEFT_SENSOR;
        } else if (!strncmp("right", value, strlen("right"))) {
            camconfig->func = CAM_FUNC_RIGHT_SENSOR;
        } else if (!strncmp("depth", value, strlen("depth"))) {
            camconfig->func = CAM_FUNC_DEPTH;
        } else {
            ALOGE("Unknown CameraName %s found in %s", key, fileName);
            goto READ_FAILED;
        }
        setDefaultConfig(camconfig);
    } else if (!strncmp("PreviewSize", key, strlen("PreviewSize"))) {
       if (!strncmp("4K", value, strlen("4K"))) {
           camconfig->pSize = UHDSize;
       } else if (!strncmp("1080p", value, strlen("1080p"))) {
           camconfig->pSize = FHDSize;
       } else if (!strncmp("720p", value, strlen("720p"))) {
           camconfig->pSize = HDSize;
       } else if (!strncmp("VGA", value, strlen("VGA"))) {
           camconfig->pSize = VGASize;
       } else if (!strncmp("QVGA", value, strlen("QVGA"))) {
           camconfig->pSize = QVGASize;
       } else if (!strncmp("stereoVGA", value, strlen("stereoVGA"))) {
           camconfig->pSize = stereoVGASize;
       } else if (!strncmp("stereoQVGA", value, strlen("stereoQVGA"))) {
           camconfig->pSize = stereoQVGASize;
       } else {
           ALOGE("Unknown preview size %s found in %s", key, fileName);
           goto READ_FAILED;
	   }
    } else if (!strncmp("PreviewOutput", key, strlen("PreviewOutput"))) {
        if (!strncmp("YUV", value, strlen("YUV"))) {
			camconfig->outputFormat = YUV_FORMAT;
		} else if (!strncmp("RAW", value, strlen("RAW"))) {
            if (camconfig->func == CAM_FUNC_TRACKING
                || camconfig->func == CAM_FUNC_LEFT_SENSOR
                || camconfig->func == CAM_FUNC_RIGHT_SENSOR) {
                   camconfig->outputFormat = RAW_FORMAT;
                   camconfig->testVideo = false;
                } else {
                   camconfig->outputFormat = YUV_FORMAT;
                   CAM_PRINT("Invalid format for sensor,Setting to default YUV_FORMAT\n");
                   printUsageExit(0);
                }
		}
    } else if (!strncmp("VideoSize", key, strlen("VideoSize"))) {
		if (!strncmp("4K", value, strlen("4K"))) {
			camconfig->vSize = UHDSize;
		} else if (!strncmp("1080p", value, strlen("1080p"))) {
			camconfig->vSize = FHDSize;
		} else if (!strncmp("720p", value, strlen("720p"))) {
			camconfig->vSize = HDSize;
		} else if (!strncmp("VGA", value, strlen("VGA"))) {
			camconfig->vSize = VGASize;
		} else if (!strncmp("QVGA", value, strlen("QVGA"))) {
			camconfig->vSize = QVGASize;
		} else if (!strncmp("stereoVGA", value, strlen("stereoVGA"))) {
			camconfig->vSize = stereoVGASize;
		} else if (!strncmp("stereoQVGA", value, strlen("stereoQVGA"))) {
			camconfig->vSize = stereoQVGASize;
		} else if (!strncmp("disable", value, strlen("disable"))){
		    camconfig->testVideo = false;
        } else {
		    ALOGE("Unknown video size %s found in %s", key, fileName);
		    goto READ_FAILED;
		}
	} else if (!strncmp("FPS", key, strlen("FPS"))) {
		camconfig->fpsInfo.fps = atoi(value);
		camconfig->fpsInfo.isFixed = true;
		if (!(camconfig->fpsInfo.fps	 == 15
			  || camconfig->fpsInfo.fps == 30
			  || camconfig->fpsInfo.fps == 60
			  || camconfig->fpsInfo.fps == 90
			  || camconfig->fpsInfo.fps == 120)) {
			camconfig->fpsInfo.fps = DEFAULT_CAMERA_FPS;
			CAM_PRINT("Invalid fps values. Using default = %d ", camconfig->fpsInfo.fps);
		}
	} else if (!strncmp("RunnigTime", key, strlen("RunnigTime"))) {
        camconfig->runTime = atoi(value);
        break;
	} else if (!strncmp("DumpFrames", key, strlen("DumpFrames"))) {
        if (!strncmp("true", value, strlen("true"))) {
			camconfig->dumpFrames = true;
		} else {
            camconfig->dumpFrames = false;
        }
    } else {
        ALOGE("Unknown Key %s found in %s", key, fileName);
        goto READ_FAILED;
    }
  }

  fclose(fp);
  return 0;
READ_FAILED:
  fclose(fp);
  return -1;
}

int32_t getCamera0Config(int argc, char *argv[],TestConfig *cam0config)
{
   ALOGD("%s: Enter ",__func__);
  
   int32_t ret;

   if(strcmp(argv[1], "-cam0")) {
     ALOGD("Usage: %s -cam0 camera0config.txt -camera1config.txt ",argv[0]);
     return -1;
   }

   ret = ParseConfig(argv[2], cam0config);
   if(ret != 0) {
     ALOGD("%s: failed ",__func__);
   }

   return ret;
}

int32_t getCamera1Config(int argc, char *argv[], TestConfig *cam1config)
{
   ALOGD("%s: Enter ",__func__);

   int32_t ret;

   if(strcmp(argv[3], "-cam1")) {
     ALOGD("Usage: %s -cam0 camera0config.txt -cam1 camera1config.txt",argv[0]);
     return -1;
   }

   ret = ParseConfig(argv[4], cam1config);
   if(ret != 0) {
     ALOGD("%s: failed ",__func__);
   }

   return ret;
}

template <typename TYPE, void(TYPE::*run)()>
void *thread_rounter(void * param)
{
    TYPE *p=(TYPE*)param;

    p->run();

    return NULL;
}

int main(int argc, char* argv[])
{
    //TestConfig config = parseCommandline(argc, argv);
	TestConfig camrea0config;
	TestConfig camrea1config;

    getCamera0Config(argc, argv, &camrea0config);
    getCamera1Config(argc, argv, &camrea1config);

    setLogMask(camrea0config);
	setLogMask(camrea1config);

    CAM_PRINT("%s print camera 0 config...\n",__FUNCTION__);
	PrintCameraConfig(&camrea0config);
	CAM_PRINT("%s print camera 1 config...\n",__FUNCTION__);
	PrintCameraConfig(&camrea1config);

    Camera1Test *hirescameratest = new Camera1Test(camrea0config);
    pthread_t hiresthread;
	int hiresthread_ret ;

	hiresthread_ret = pthread_create( &hiresthread, NULL, thread_rounter<Camera1Test,&Camera1Test::run>, (void*)(hirescameratest));

    //make sure camera 0 work first.
    sleep(1);

	Camera1Test *trackingcameratest = new Camera1Test(camrea1config);
	pthread_t trackingthread;
	int trackingthread_ret ;

	trackingthread_ret = pthread_create( &trackingthread, NULL, thread_rounter<Camera1Test,&Camera1Test::run>, (void*)(trackingcameratest));

	pthread_join( hiresthread, (void**)&hiresthread_ret );
	pthread_join( trackingthread, (void**)&trackingthread_ret );

    return EXIT_SUCCESS;
}
