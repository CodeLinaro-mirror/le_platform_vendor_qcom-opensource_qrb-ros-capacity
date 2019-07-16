/* Copyright (c) 2019, The Linux Foundation. All rights reserved.

 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *    * Redistributions of source code must retain the above copyright
 *      notice, this list of conditions and the following disclaimer.
 *    * Redistributions in binary form must reproduce the above
 *      copyright notice, this list of conditions and the following
 *      disclaimer in the documentation and/or other materials provided
 *      with the distribution.
 *    * Neither the name of The Linux Foundation nor the names of its
 *      contributors may be used to endorse or promote products derived
 *      from this software without specific prior written permission.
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

#include "bufferhandler.h"
#include <stdlib.h>
#include <fcntl.h>
#include <dlfcn.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <string.h>
#include <errno.h>

namespace android {

BufferHandler::BufferHandler():\
mNumTotalBuffers(0),
mBufferStrideValue(0){

    HandlerInitialize();
    mIonBufFd = -1;
}

BufferHandler::~BufferHandler()
{
    HandlerDestroy();
}

void BufferHandler::HandlerDestroy()
{
    ReleaseAllBuffers();

    close(mIonBufFd);

}

int BufferHandler::HandlerInitialize()
{
    int result = 0;

    return result;
}


buffer_handle_t* BufferHandler::GetOneFreeBuffer()
{
    ALOGE("%s: E ", __FUNCTION__);
    std::unique_lock<std::mutex> lock(mFreeBufMutex);
    ALOGE("%s: AAAAA ", __FUNCTION__);
    if (mFreeBuffersList.size() == 0) {
        //wait for usable buf
        ALOGE("%s: wait for usable buf............", __FUNCTION__);
        mBufListCv.wait(lock);
    }
    ALOGE("%s: before mFreeBuffersList.front()", __FUNCTION__);
    buffer_handle_t* buffer = mFreeBuffersList.front();
    mFreeBuffersList.pop_front();
    ALOGE("%s: X buffer %p", __FUNCTION__, buffer);
    return buffer;
}

void BufferHandler::PutOneFreeBuffer(buffer_handle_t* buffer)
{
    ALOGE("%s: E buffer %p", __FUNCTION__, buffer);
    std::unique_lock<std::mutex> lock(mFreeBufMutex);
    ALOGE("%s: E buffer %p -done- std::unique_lock<std::mutex> lock(mFreeBufMutex)", __FUNCTION__, buffer);
    mFreeBuffersList.push_back(buffer);
    mBufListCv.notify_all();
    ALOGE("%s: x buffer %p", __FUNCTION__, buffer);
}

buffer_handle_t* BufferHandler::GetOneBusyBuffer()
{
   ALOGE("%s: before std::unique_lock<std::mutex> lock(mBusyBufMutex)", __FUNCTION__);
   std::unique_lock<std::mutex> lock(mBusyBufMutex);
   ALOGE("%s: -done- std::unique_lock<std::mutex> lock(mBusyBufMutex)", __FUNCTION__);
   if (mBusyBuffersList.size() == 0) {
       //wait for usable buf
       ALOGE("%s: No busy buffer for callback....", __FUNCTION__);
       ALOGE("%s: X buffer NULL", __FUNCTION__);
       return NULL;
   }
   buffer_handle_t* buffer = mBusyBuffersList.front();
   mBusyBuffersList.pop_front();
   ALOGE("%s: X buffer %p", __FUNCTION__,buffer);
   return buffer;
}

void BufferHandler::PutOneBusyBuffer(buffer_handle_t* buffer, nsecs_t timestamp)
{
    ALOGE("%s: E buffer %p", __FUNCTION__, buffer);
    sp<CallbackFrameAvailableListener> listener;

    {
        // scope for the lock
        ALOGE("%s: before std::unique_lock<std::mutex> lockf(mFrameAvailableMutex)", __FUNCTION__);
        std::unique_lock<std::mutex> lockf(mFrameAvailableMutex);
        ALOGE("%s: -done- std::unique_lock<std::mutex> lockf(mFrameAvailableMutex)", __FUNCTION__);
        ALOGE("%s: before std::unique_lock<std::mutex> lock1(mBusyBufMutex)", __FUNCTION__);
        std::unique_lock<std::mutex> lock1(mBusyBufMutex);
        ALOGE("%s: -done- std::unique_lock<std::mutex> lock1(mBusyBufMutex)", __FUNCTION__);
        listener = mFrameAvailableListener.promote();
        ALOGE("%s: listener %p, buffer %p", __FUNCTION__, listener,buffer);
        mBusyBuffersList.push_back(buffer);
        updateBufferInfo(buffer,timestamp);
    }

    if (listener != NULL) {
       ALOGE("%s: actually call listener.onFrameAvailable()", __FUNCTION__);
       listener->onFrameAvailable();
       ALOGE("%s: -done- actually call listener.onFrameAvailable()", __FUNCTION__);
    } else {
        ALOGE("%s: listener == NULL, call PutBuffer() buffer %p", __FUNCTION__, buffer);
        PutOneFreeBuffer(buffer);
    }
    mBufCvBusy.notify_all();
    ALOGE("%s: X buffer %p", __FUNCTION__, buffer);
}

size_t BufferHandler::FreeBufferListSize()
{
    std::unique_lock<std::mutex> lock(mFreeBufMutex);
    return mFreeBuffersList.size();
}

BufferHandlerInfo* BufferHandler::getBufferHandlerInfo(buffer_handle_t* buffer)
{
   std::unique_lock<std::mutex> lock(mBufInfoMutex);
   for (uint32_t i = 0;i < mNumTotalBuffers;i++){
       if (*buffer == mBuffersList[i]){
          return &(mBufferinfo[i]);
       }
   }
   return NULL;
}

int BufferHandler::updateBufferInfo(buffer_handle_t* buffer, nsecs_t timestamp)
{
   int ret = 0;
   
   std::unique_lock<std::mutex> lock(mBufInfoMutex);
   for (uint32_t i = 0;i < mNumTotalBuffers;i++){
       if (*buffer == mBuffersList[i]){
          mBufferinfo[i].timestamp = timestamp;
          return ret;
       }
   }
   return -1;
}

void BufferHandler::setFrameAvailableListener(
    const wp<CallbackFrameAvailableListener>& listener) {
    std::unique_lock<std::mutex> lock(mFrameAvailableMutex);
    mFrameAvailableListener = listener;
    ALOGE("%s:    mFrameAvailableListener %p", __FUNCTION__,mFrameAvailableListener);
}

int BufferHandler::AllocateIONBufferList(
    uint32_t    numBuffersList,
    uint32_t    width,
    uint32_t    height,
    uint32_t    format,
    StreamType  streamType,
    uint32_t    isVideoMeta,
    uint32_t    isUBWC)
{
    int result = 0;

    ALOGV("BufferManager::AllocateBuffers, Enter, numBuffersList %d",numBuffersList);
    mIsMetadataBuf = isVideoMeta;
    mIsUBWCBuf = isUBWC;

    for (uint32_t i = 0; i < numBuffersList; i++)
    {
        AllocateOneIONBuffer(width, height, format, streamType, &mBuffersList[i], i);
        mNumTotalBuffers++;
        mBufferinfo[i].handle = &mBuffersList[i];
        mFreeBuffersList.push_back(&mBuffersList[i]);
    }

    ALOGV("BufferManager::AllocateBuffers, EXIT");
    return result;
}

int BufferHandler::AllocateOneIONBuffer(
    uint32_t           width,
    uint32_t           height,
    uint32_t           format,
    StreamType         streamType,
    buffer_handle_t*   pAllocatedBuffer,
    uint32_t           index)
{
    int rc = 0;
    struct ion_allocation_data alloc;
    struct ion_fd_data ion_info_fd;
    struct ion_fd_data data2;
    native_handle_t* nh = nullptr;
    size_t buf_size;
    uint32_t stride = 0;
    uint32_t slice = 0;;

    if (mIonBufFd <= 0) {
        mIonBufFd = open("/dev/ion", O_RDONLY);
    }
    if (mIonBufFd <= 0) {
        ALOGE("Ion dev open failed %s\n", strerror(errno));
        return NULL;
    }
    memset(&alloc, 0, sizeof(alloc));

    if ((streamType == STREAM_DEPTH_Y16) || (streamType == STREAM_DEPTH_RAWPLAINE16)) {
        stride   = width * 2;
        slice    = height;
        buf_size = (size_t)(stride * slice);
    } else if (streamType == STREAM_PREVIEW_RAW10) {
        stride   = ALIGN((width * 5 / 4), 16);
        slice    = height;
        buf_size = (size_t)(stride * slice);
    } else if (streamType == STREAM_PREVIEW) {
        // ZSL or non-ZSL Preview
        stride = ALIGN(width, 64);
        slice  = ALIGN(height, 64);
        buf_size = (size_t)(stride * slice * 3 / 2);
    } else if (streamType == STREAM_RECORD ||
               streamType == STREAM_RECORD_HFR) {
        // Video
        stride = ALIGN(width, 128);
        slice  = ALIGN(height, 32);
        buf_size = (size_t)(stride * slice * 3 / 2);
    } else {
        // Blob
        buf_size = (size_t)(width);
    }

    alloc.len = (size_t)(buf_size);
    alloc.len = (alloc.len + 4095U) & (~4095U);
    alloc.align = 4096;
    alloc.flags = ION_FLAG_CACHED;
    alloc.heap_id_mask = ION_HEAP(ION_SYSTEM_HEAP_ID);
    rc = ioctl(mIonBufFd, ION_IOC_ALLOC, &alloc);
    if (rc < 0) {
        ALOGE("ION allocation failed %s with rc = %d fd:%d\n", strerror(errno), rc, mIonBufFd);
        return NULL;
    }
    memset(&ion_info_fd, 0, sizeof(ion_info_fd));
    ion_info_fd.handle = alloc.handle;
    rc = ioctl(mIonBufFd, ION_IOC_SHARE, &ion_info_fd);
    if (rc < 0) {
        ALOGE("ION map failed %s\n", strerror(errno));
        return NULL;
    }

    if (!mIsMetadataBuf) {
        *pAllocatedBuffer = native_handle_create(2, 4);
        nh = (native_handle_t*)(*pAllocatedBuffer);
        (nh)->data[0] = ion_info_fd.fd;
        (nh)->data[1] = 0;
        (nh)->data[2] = 0;
        (nh)->data[3] = 0;
        (nh)->data[4] = alloc.len;
        (nh)->data[5] = 0;
    } else {
        /*alloc private handle_t */

        /*(buffer_handler_t **)*/
        if (!mIsUBWCBuf) {
            *pAllocatedBuffer = native_handle_create(1, 2);
            nh = (native_handle_t*)(*pAllocatedBuffer);
            (nh)->data[0] = ion_info_fd.fd;
            (nh)->data[1] = 0;
            (nh)->data[2] = alloc.len;
        } else {
            /*UBWC Mode*/
            #if 0
            private_handle_t *pnh = new private_handle_t(ion_info_fd.fd,
                alloc.len,
                0,
                0,
                0,
                width,
                height);
            *pAllocatedBuffer = (native_handle_t *)pnh;
            pnh->flags |= private_handle_t::PRIV_FLAGS_UBWC_ALIGNED;
            pnh->width = width;
            pnh->height = height;
            pnh->size = alloc.len;
            pnh->unaligned_width = width;
            pnh->unaligned_height = height;
            pnh->fd = ion_info_fd.fd;
            pnh->format = format;
            #endif
        }
    }

    data2.handle = ion_info_fd.handle;
    rc = ioctl(mIonBufFd, ION_IOC_MAP, &data2);
    if (rc) {
        ALOGE("ION MAP failed %s\n", strerror(errno));
        return NULL;
    }
    mBufferinfo[index].vaddr = mmap( NULL,
                                     alloc.len,
                                     PROT_READ  | PROT_WRITE,
                                     MAP_SHARED,
                                     data2.fd,
                                     0 );
    mBufferinfo[index].size       = alloc.len;
    mBufferinfo[index].allocData  = alloc;
    mBufferinfo[index].fd         = ion_info_fd.fd;
    mBufferinfo[index].width      = width;
    mBufferinfo[index].height     = height;
    mBufferinfo[index].stride     = stride;
    mBufferinfo[index].slice      = slice;
    mBufferinfo[index].format     = format;
    mBufferinfo[index].streamType = streamType;

    ALOGE("Alloc buffer streamType:%d fd:%d vaddr:%p len:%d width:%d height:%d stride:%d slice:%d\n",
        streamType,
        data2.fd,
        mBufferinfo[index].vaddr,
        alloc.len,
        width,
        height,
        stride,
        slice);

    return rc;

}


void BufferHandler::ReleaseAllBuffers()
{
    for (uint32_t i = 0; i < mNumTotalBuffers; i++)
    {
        if (NULL != mBuffersList[i])
        {
            munmap(mBufferinfo[i].vaddr, mBufferinfo[i].size);

            ioctl(mIonBufFd, ION_IOC_FREE,mBufferinfo[i].allocData.handle);
            close(mBufferinfo[i].fd);
            native_handle_close((native_handle_t *)mBuffersList[i]);
            native_handle_delete((native_handle_t *)mBuffersList[i]);

            mBuffersList[i] = NULL;
        }
    }
}
}

