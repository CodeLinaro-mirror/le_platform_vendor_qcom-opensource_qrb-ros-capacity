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

#include "gst-ros2node/GstRos2Msg.h"

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
GstRos2SharedMem::GstRos2SharedMem()
{
    m_ionFd      = -1;

    for (int32_t i = 0; i < MAX_GST_ROS2_PIPELINES; i++)
    {
        m_socketFd[i]   = -1;
    }
}

GstRos2SharedMem::~GstRos2SharedMem()
{
    Deinit();
}

GstRos2SharedMem* GstRos2SharedMem::GetInstance()
{
    static GstRos2SharedMem* g_GstRos2SharedMem = NULL;

    if (g_GstRos2SharedMem)
    {
        return g_GstRos2SharedMem;
    }

    g_GstRos2SharedMem = new GstRos2SharedMem();
    if (g_GstRos2SharedMem == NULL)
    {
        return g_GstRos2SharedMem;
    }

    if (g_GstRos2SharedMem->Init() < 0)
    {
        g_GstRos2SharedMem->Destroy();
        g_GstRos2SharedMem = NULL;
    }

    return  g_GstRos2SharedMem;
}

void GstRos2SharedMem::Destroy()
{
    delete this;
}

int32_t GstRos2SharedMem::Init()
{
    int32_t rc = IonOpen();
    return rc;
}

void GstRos2SharedMem::Deinit()
{
    IonClose();
    SocketClose();
}

int32_t GstRos2SharedMem::SocketCreate(int pipelineId)
{
    if (m_socketFd[pipelineId] > 0)
    {
        return m_socketFd[pipelineId];
    }

    int socket_fd;
    struct sockaddr_un addr_un;

    memset(&addr_un, 0, sizeof(struct sockaddr_un));

    socket_fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (socket_fd <= 0) {
        GSTROS2_ERR("error create socket fd =%d", socket_fd);
        return socket_fd;
    }

    addr_un.sun_family = AF_UNIX;
    snprintf(addr_un.sun_path,
             UNIX_PATH_MAX, GSTROS2_WORKDIR"/socket%d", pipelineId);

    if (connect(socket_fd, (struct sockaddr *)&addr_un, sizeof(addr_un))) {
        GSTROS2_ERR("connect failed socket_fd=%d %s ", socket_fd, strerror(errno));
        close(socket_fd);
        socket_fd = -1;
        return socket_fd;
    }

    GSTROS2_DBG("socket_fd=%d %s", socket_fd, addr_un.sun_path);
    m_socketFd[pipelineId] = socket_fd;

    return socket_fd;
}

int32_t GstRos2SharedMem::SocketBind(int pipelineId)
{
    if (m_socketFd[pipelineId] > 0)
    {
        return m_socketFd[pipelineId];
    }

    int socket_fd;
    struct sockaddr_un addr_un;

    memset(&addr_un, 0, sizeof(struct sockaddr_un));

    socket_fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (socket_fd <= 0) {
        GSTROS2_ERR("error create socket fd =%d", socket_fd);
        return socket_fd;
    }

    addr_un.sun_family = AF_UNIX;
    snprintf(addr_un.sun_path,
             UNIX_PATH_MAX, GSTROS2_WORKDIR"/socket%d", pipelineId);

    /* remove the socket path if it already exists, otherwise bind might fail */
    unlink(addr_un.sun_path);

    if (bind(socket_fd, (struct sockaddr *)&addr_un, sizeof(addr_un))) {
      close(socket_fd);
      socket_fd = -1;
      GSTROS2_ERR("bind failed socket_fd=%d %s ", socket_fd, strerror(errno));
    }

    GSTROS2_DBG("socket_fd=%d %s", socket_fd, addr_un.sun_path);

    m_socketFd[pipelineId] = socket_fd;

    return socket_fd;
}

void GstRos2SharedMem::SocketClose()
{
    int32_t rc = 0;

    for (int32_t i = 0; i < MAX_GST_ROS2_PIPELINES; i++)
    {
        if (m_socketFd[i] > 0)
        {
            close(m_socketFd[i]);
        }
        m_socketFd[i] = -1;
    }
}

int32_t GstRos2SharedMem::SendFd(int32_t pipelineId, int32_t sendFd)
{
    if (m_socketFd[pipelineId] < 0)
    {
        int32_t rc = SocketCreate(pipelineId);
        if (rc < 0)
        {
            return rc;
        }
    }

    char control[CMSG_SPACE(sizeof(int))];

    struct cmsghdr *cmsghp = NULL;
    struct iovec    iov[1];
    iov[0].iov_base = (int8_t *)&sendFd;
    iov[0].iov_len  = sizeof(int32_t);

    struct msghdr   msgh;
    memset(&msgh, 0, sizeof(msgh));
    msgh.msg_name    = NULL;
    msgh.msg_namelen = 0;
    msgh.msg_iov     = iov;
    msgh.msg_iovlen  = 1;
    msgh.msg_control = NULL;
    msgh.msg_controllen = 0;

    if(sendFd >= 0)
    {
        msgh.msg_control    = control;
        msgh.msg_controllen = sizeof(control);
        cmsghp              = CMSG_FIRSTHDR(&msgh);
        if (cmsghp != NULL)
        {
            cmsghp->cmsg_level              = SOL_SOCKET;
            cmsghp->cmsg_type               = SCM_RIGHTS;
            cmsghp->cmsg_len                = CMSG_LEN(sizeof(int32_t));
            *((int32_t *)CMSG_DATA(cmsghp)) = sendFd;
        }
        else
        {
            GSTROS2_ERR("invalid cmsghp");
            return -EINVAL;
        }
    }

    return sendmsg(m_socketFd[pipelineId], &msgh, 0);
}

int32_t GstRos2SharedMem::RecvFd(int32_t pipelineId, int32_t *rcvdFd)
{
    if (m_socketFd[pipelineId] < 0)
    {
        int32_t rc = SocketBind(pipelineId);
        if (rc < 0)
        {
            return rc;
        }
    }

    char control[CMSG_SPACE(sizeof(int))];

    struct cmsghdr *cmsghp = NULL;
    int32_t         origianlFd;
    struct iovec iov[1];
    iov[0].iov_base = (int8_t *)&origianlFd;
    iov[0].iov_len  = sizeof(int32_t);

    int32_t rcvd_fd = -1;
    int32_t rcvd_len = 0;

    struct msghdr msgh;
    memset(&msgh, 0, sizeof(msgh));
    msgh.msg_name = NULL;
    msgh.msg_namelen = 0;
    msgh.msg_control = control;
    msgh.msg_controllen = sizeof(control);
    msgh.msg_iov = iov;
    msgh.msg_iovlen = 1;

    if ( (rcvd_len = recvmsg(m_socketFd[pipelineId], &(msgh), 0)) <= 0)
    {
        GSTROS2_ERR("recvmsg failed");
        return rcvd_len;
    }

    //GSTROS2_DBG("msg_ctrl %p len %zd", msgh.msg_control,
    //    msgh.msg_controllen);

    if(((cmsghp = CMSG_FIRSTHDR(&msgh)) != NULL) &&
        (cmsghp->cmsg_len == CMSG_LEN(sizeof(int32_t))))
    {
        if (cmsghp->cmsg_level == SOL_SOCKET &&
            cmsghp->cmsg_type == SCM_RIGHTS)
        {
            rcvd_fd = *((int *) CMSG_DATA(cmsghp));
            //GSTROS2_DBG("Receieved fd = %d --> %d", origianlFd, rcvd_fd);
        }
        else
        {
            GSTROS2_ERR("Unexpected Control Msg");
        }
    }

    if (rcvdFd) {
      *rcvdFd = rcvd_fd;
    }

    return rcvd_len;
}

int32_t GstRos2SharedMem::IonOpen()
{
    if (m_ionFd > 0)
    {
        return m_ionFd;
    }

    m_ionFd = open("/dev/ion", O_RDONLY | O_CLOEXEC);
    if (m_ionFd < 0)
    {
        GSTROS2_ERR("open /dev/ion failed!");
    }
    else
    {
        GSTROS2_DBG("open /dev/ion success!");
    }

    return m_ionFd;
}

void GstRos2SharedMem::IonClose()
{
    int32_t rc = 0;
    if (m_ionFd > 0)
    {
        close(m_ionFd);
    }

    m_ionFd = -1;
}

int32_t GstRos2SharedMem::MapBuffer(GstRos2Frame *frame)
{
    if (m_ionFd <= 0)
    {
        GSTROS2_ERR("m_ionFd invalid");
        return -EINVAL;
    }

    if (frame->info.size == sizeof(GstRos2MmapInfo))
    {
        int32_t fd    = frame->info.fd;
        if (fd <= 0)
        {
            GSTROS2_ERR("invalid fd %d", fd);
            return -EINVAL;
        }

        GstRos2MmapInfo *info = (GstRos2MmapInfo *) frame->data;
        uint64_t size = info->size;
        if (size <= 0)
        {
            GSTROS2_ERR("invalid size %lu", size);
        }

        /// TODO: fd wil be changed among processes.
        ///       need to use socket to pass fd.
        void* vaddr = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (MAP_FAILED == vaddr) {
            GSTROS2_ERR("Failed to map fd %d, size %lu : %d[%s]!", fd, size, -errno, strerror(errno));
            return -ENOMEM;
        }

        frame->data      = (uint8_t *)vaddr;
        frame->info.fd   = fd;
        frame->info.size = size;

        //GSTROS2_DBG("fd %d, data %p, size %lu", frame->info.fd, frame->data, frame->info.size);
    }
    else
    {
        GSTROS2_ERR("invalid size %lu", frame->info.size);
        return -EINVAL;
    }

    return 0;
}

int32_t GstRos2SharedMem::UnmapBuffer(GstRos2Frame *frame)
{
    if (m_ionFd <= 0)
    {
        GSTROS2_ERR("m_ionFd invalid");
        return -EINVAL;
    }

    if (frame->data && frame->info.fd > 0)
    {
        if (munmap((void *)frame->data, frame->info.size) < 0) {
          GSTROS2_ERR("unable to unmap buffer[%d]: %d[%s]",
                 frame->info.fd, errno, strerror(errno));
          return errno;
        }

        //GSTROS2_DBG("fd %d, data %p, size %lu", frame->info.fd, frame->data, frame->info.size);
        if (frame->info.fd > 0)
        {
            close(frame->info.fd);
            frame->info.fd   = -1;
        }

        frame->data      = NULL;
        frame->info.size = 0;
    }

    return 0;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
GstRos2MsgPublisher::GstRos2MsgPublisher(GstRos2MsgCreateInfo *info)
{
    m_pImageTransport      = NULL;
    m_pImgPublisher        = NULL;
    m_pStrPublisher        = NULL;
    m_pRos2Node            = NULL;
    m_timeNsOffset         = 0;
    m_socketFd             = -1;

    //memset(&m_topic, 0, sizeof(m_topic));
}

GstRos2MsgPublisher::~GstRos2MsgPublisher()
{
    Deinit();
}

GstRos2MsgPublisher* GstRos2MsgPublisher::CreateInstance(GstRos2MsgCreateInfo *info)
{
    GstRos2MsgPublisher* gstRos2MsgPublisher = new GstRos2MsgPublisher(info);

    if (gstRos2MsgPublisher == NULL)
    {
        return gstRos2MsgPublisher;
    }

    if (gstRos2MsgPublisher->Init(info))
    {
        gstRos2MsgPublisher->Destroy();
        gstRos2MsgPublisher = NULL;
    }

    return  gstRos2MsgPublisher;
}

void GstRos2MsgPublisher::Destroy()
{
    delete this;
}

int32_t GstRos2MsgPublisher::Init(GstRos2MsgCreateInfo *info)
{
    m_pRos2Node    = info->ros2Node;
    m_timeNsOffset = info->timeNsOffset;

    return 0;
}

void GstRos2MsgPublisher::Deinit()
{
    m_itImgPublisher.shutdown();

    if (m_pImageTransport)
    {
        delete m_pImageTransport;
        m_pImageTransport = NULL;
    }

    if (m_socketFd > 0)
    {
        close(m_socketFd);
        m_socketFd = -1;
    }
}

int32_t GstRos2MsgPublisher::AdvertiseTopic(GstRos2MsgTopic topic)
{
    if (topic.direction != GstRos2MsgDirectionPublish)
    {
        GSTROS2_ERR("invalid direction");
        return -EINVAL;
    }

    GSTROS2_INFO("idx %d, type %d, topicName %s",
        topic.idx, topic.type, topic.topicName);

    switch (topic.type)
    {
        case GstRos2MsgImg:
        case GstRos2MsgSharedImg:
        {
            #ifdef ENABLE_IMAGE_TRANSPORT
            if (m_pImageTransport == NULL && m_itImgPublisher == NULL)
            {
                m_pImageTransport = new image_transport::ImageTransport(m_pRos2Node);
                if (m_pImageTransport)
                {
                    m_itImgPublisher = m_pImageTransport->advertise(topic.topicName, 10);
                }
            }
            #else
            if (m_pImgPublisher == NULL)
            {
                auto qos = rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default);
                //qos.history(RMW_QOS_POLICY_HISTORY_KEEP_ALL);

                // TODO: drop frames if using with SensorDataQoS
                //auto qos = rclcpp::SensorDataQoS();
                m_pImgPublisher =
                    m_pRos2Node->create_publisher<sensor_msgs::msg::Image>(topic.topicName, qos);
            }
            #endif

            break;
        }
        case GstRos2MsgStr:
        {
            if (m_pStrPublisher == NULL)
            {
                // publish msg info
                auto qos = rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default);
                m_pStrPublisher =
                    m_pRos2Node->create_publisher<std_msgs::msg::String>(topic.topicName, qos);
            }
            break;
        }
        default:
        {
            break;
        }
    }

    //m_topic = topic;

    return 0;
}

void GstRos2MsgPublisher::ConvertFrame2ImgMsg(GstRos2Frame *frame, sensor_msgs::msg::Image::UniquePtr& imgMsg)
{
    if (frame == NULL || imgMsg == NULL)
    {
        return;
    }

    GstRos2GetBasicImgInfo(frame, imgMsg);

    if (frame->info.memSave == GstRos2MemSaveDisable)
    {
        // TODO: copy non-blanking data according to format
        imgMsg->data.insert(imgMsg->data.begin(), frame->data, frame->data + frame->info.size);
    }
    else if (frame->info.memSave == GstRos2MemSaveBySharedMem)
    {
        GstRos2MmapInfo info;
        info.flag = GST_ROS2_MMAP_FLAG;
        info.fd   = frame->info.fd;
        info.size = frame->info.size;
        imgMsg->data.insert(imgMsg->data.begin(), (uint8_t *)(&info), (uint8_t *)(&info) + sizeof(GstRos2MmapInfo));
    }

    #if 0
    GSTROS2_DBG("frame_id %s, encoding %s, size %lu, ts %d(s)+%u(ns)",
        imgMsg->header.frame_id.c_str(),
        imgMsg->encoding.c_str(),
        imgMsg->data.size(),
        imgMsg->header.stamp.sec,
        imgMsg->header.stamp.nanosec);
    #endif
}

int32_t GstRos2MsgPublisher::SendFd(int32_t pipelineId, int32_t sendFd)
{
    return GstRos2SharedMem::GetInstance()->SendFd(pipelineId, sendFd);
}

int32_t GstRos2MsgPublisher::PublishImage(GstRos2Frame *frame)
{
    // Update timestamp with offset
    frame->info.timestamp          = frame->info.timestamp + m_timeNsOffset;

    sensor_msgs::msg::Image::UniquePtr imgMsg(new sensor_msgs::msg::Image());
    ConvertFrame2ImgMsg(frame, imgMsg);

    #ifdef ENABLE_IMAGE_TRANSPORT
    m_itImgPublisher.publish(std::move(imgMsg));
    #else
    if (m_pImgPublisher)
    {
        m_pImgPublisher->publish(std::move(imgMsg));
    }
    #endif
    if (frame->info.memSave == GstRos2MemSaveBySharedMem)
    {
        int32_t len = SendFd(frame->info.pipelineId, frame->info.fd);
        if (len < 0)
        {
            GSTROS2_ERR("send fd failed");
        }
    }

    return 0;
}

int32_t GstRos2MsgPublisher::PublishSentence(const char* sentence)
{
    std_msgs::msg::String msg;
    msg.data = sentence;

    if(m_pStrPublisher)
    {
        GSTROS2_INFO("%s", msg.data.c_str());
        m_pStrPublisher->publish(msg);
    }
    return 0;
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
GstRos2MsgListener::GstRos2MsgListener(GstRos2MsgCreateInfo *info)
{
    m_pImageTransport       = NULL;
    m_pImgSubscriber        = NULL;
    m_pStrSubscriper        = NULL;
    m_pNotify               = NULL;
    m_pRos2Node             = NULL;

    //memset(&m_topic, 0, sizeof(m_topic));
}

GstRos2MsgListener::~GstRos2MsgListener()
{
    Deinit();
}

GstRos2MsgListener* GstRos2MsgListener::CreateInstance(GstRos2MsgCreateInfo *info)
{
    GstRos2MsgListener* gstRos2MsgListener = new GstRos2MsgListener(info);

    if (gstRos2MsgListener == NULL)
    {
        return gstRos2MsgListener;
    }

    if (gstRos2MsgListener->Init(info))
    {
        gstRos2MsgListener->Destroy();
        gstRos2MsgListener = NULL;
    }

    return  gstRos2MsgListener;
}

void GstRos2MsgListener::Destroy()
{
    delete this;
}

int32_t GstRos2MsgListener::Init(GstRos2MsgCreateInfo *info)
{
    m_pRos2Node = info->ros2Node;
    return 0;
}

void GstRos2MsgListener::Deinit()
{
    m_itImgSubscriber.shutdown();

    if (m_pImageTransport)
    {
        delete m_pImageTransport;
        m_pImageTransport = NULL;
    }
}

void GstRos2MsgListener::ConvertImgMsg2Frame(Ros2ImageMsgType imgMsg, GstRos2Frame *frame)
{
    if (frame == NULL || imgMsg == NULL)
    {
        return;
    }

    char src[16];
    sscanf(imgMsg->header.frame_id.c_str(),
        GST_ROS2_FRAME_ID,
        src,
        &frame->info.pipelineId,
        &frame->info.cameraId,
        &frame->info.frameId);

    frame->info.cameraSource   = src;
    frame->info.size           = (uint32_t) imgMsg->data.size();
    frame->info.width          = imgMsg->width;
    frame->info.height         = imgMsg->height;
    frame->info.format         = imgMsg->encoding.c_str();

    //frame->info.stride       = imgMsg->step;
    GetAlignment((frame->info.cameraSource == QMMFSRC),
                 GetFormatType(frame->info.format),
                 frame->info.width,   frame->info.height,
                 &frame->info.stride, &frame->info.slice);

    frame->info.timestamp    = (int64_t)(imgMsg->header.stamp.sec) * 1000000000 +
                               (int64_t)(imgMsg->header.stamp.nanosec);

    frame->data = (uint8_t*) imgMsg->data.data();

    #if 0
    GSTROS2_DBG(GST_ROS2_FRAME_ID
        " format %s, w x h[%u x %u], str x sli [%u x %u], size %lu, ts %d(s)+%u(ns)",
        frame->info.cameraSource.c_str(),
        frame->info.pipelineId,
        frame->info.cameraId,
        frame->info.frameId,
        frame->info.format.c_str(),
        frame->info.width,
        frame->info.height,
        frame->info.stride,
        frame->info.slice,
        frame->info.size,
        imgMsg->header.stamp.sec,
        imgMsg->header.stamp.nanosec);
    #endif
}

int32_t GstRos2MsgListener::RecvFd(int32_t pipelineId, int32_t *rcvdFd)
{
    return GstRos2SharedMem::GetInstance()->RecvFd(pipelineId, rcvdFd);
}

void GstRos2MsgListener::ImageNotify(Ros2ImageMsgType imgMsg)
{
    GstRos2MsgListener::ImageNotify(imgMsg, this);
}

void GstRos2MsgListener::ImageNotify(Ros2ImageMsgType imgMsg, void* userData)
{
    if (userData == NULL)
    {
        GSTROS2_ERR("invalid params");
        return;
    }

    GstRos2MsgListener *listener = (GstRos2MsgListener *)userData;

    if (listener->m_pNotify)
    {
        GstRos2Frame frame;

        listener->ConvertImgMsg2Frame(imgMsg, &frame);

        uint32_t flag = *(uint32_t *)(frame.data);
        if (flag == GST_ROS2_MMAP_FLAG)
        {
            int32_t len = listener->RecvFd(frame.info.pipelineId, &frame.info.fd);
            if (len <= 0)
            {
                GSTROS2_ERR("Get fd failed");
                return;
            }
            GstRos2SharedMem::GetInstance()->MapBuffer(&frame);
        }

        GstRos2MsgPkg msgPkg;
        msgPkg.type    = GstRos2MsgImg;
        msgPkg.data    = (void*)&frame;
        (listener->m_pNotify)(msgPkg);

        if (flag == GST_ROS2_MMAP_FLAG && frame.info.fd > 0 )
        {
            GstRos2SharedMem::GetInstance()->UnmapBuffer(&frame);
        }
    }
}

void GstRos2MsgListener::SentenceNotify(const std_msgs::msg::String::SharedPtr msg, void* userData)
{
    if (userData == NULL)
    {
        GSTROS2_ERR("invalid params");
        return;
    }

    GstRos2MsgListener *listener = (GstRos2MsgListener *)userData;
    if (listener->m_pNotify)
    {
        GstRos2MsgPkg msgPkg;
        msgPkg.type = GstRos2MsgStr;
        msgPkg.data = (void*)msg->data.c_str();
        (listener->m_pNotify)(msgPkg);
    }
}

int32_t GstRos2MsgListener::RegisterMsgNotify(GstRos2MsgTopic topic, GstRos2MsgNotifyCb notify)
{
    if (topic.direction != GstRos2MsgDirectionListen)
    {
        GSTROS2_ERR("invalid direction");
        return -EINVAL;
    }

    GSTROS2_INFO("idx %d, type %d, topicName %s",
        topic.idx, topic.type, topic.topicName);

    switch (topic.type)
    {
        case GstRos2MsgImg:
        case GstRos2MsgSharedImg:
        {
            void *cb = (void*) this;
            std::function<void(Ros2ImageMsgType imgMsg)> imgCb =
                [&, cb] (Ros2ImageMsgType imgMsg)
                {
                    GstRos2MsgListener::ImageNotify(imgMsg, cb);
                };

            // Subscripe camera image
            #ifdef ENABLE_IMAGE_TRANSPORT
            if (m_pImageTransport == NULL && m_itImgSubscriber == NULL)
            {
                m_pImageTransport = new image_transport::ImageTransport(m_pRos2Node);
                if (m_pImageTransport)
                {
                    //m_itImgSubscriber = m_pImageTransport->subscribe(
                    //     topic.topicName, 10, &GstRos2MsgListener::ImageNotify, this, NULL);

                    m_itImgSubscriber = m_pImageTransport->subscribe(
                        topic.topicName, 10, imgCb, NULL);
                }
            }
            #else
            if (m_pImgSubscriber == NULL)
            {
                auto qos = rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default);
                //qos.history(RMW_QOS_POLICY_HISTORY_KEEP_ALL);

                // TO Check: drop frames if using with SensorDataQoS
                //auto qos = rclcpp::SensorDataQoS();
                m_pImgSubscriber =
                    m_pRos2Node->create_subscription<sensor_msgs::msg::Image>(topic.topicName, qos, imgCb);
            }
            #endif

            break;
        }
        case GstRos2MsgStr:
        {
            // Subscripe camera cfg
            void *cb = (void*) this;
            std::function<void(const std_msgs::msg::String::SharedPtr msg)> msgCb =
                [&, cb] (const std_msgs::msg::String::SharedPtr msg)
                {
                    GstRos2MsgListener::SentenceNotify(msg, cb);
                };

            auto qos = rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default);
            m_pStrSubscriper =
                m_pRos2Node->create_subscription<std_msgs::msg::String>(topic.topicName, qos, msgCb);

            break;
        }
        default:
        {
            break;
        }
    }

    m_pNotify = notify;
    //m_topic   = topic;

    return 0;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
GstRos2Msg::GstRos2Msg(GstRos2MsgCreateInfo *info)
{
    for (int32_t i = 0; i < MAX_GST_ROS2_PIPELINES; i++)
    {
        m_pGstRos2ImgPublisher[i]   =  NULL;
        m_pGstRos2ImgListener[i]    =  NULL;
    }

    m_pGstRos2MsgPublisher = NULL;
    m_pGstRos2MsgListener  = NULL;
}

GstRos2Msg::~GstRos2Msg()
{
    Deinit();
}

GstRos2Msg* GstRos2Msg::CreateInstance(GstRos2MsgCreateInfo *info)
{
    static GstRos2Msg* g_gstRos2Msg = NULL;

    if (g_gstRos2Msg || info == NULL)
    {
        return g_gstRos2Msg;
    }

    g_gstRos2Msg = new GstRos2Msg(info);
    if (g_gstRos2Msg == NULL)
    {
        return g_gstRos2Msg;
    }

    if (g_gstRos2Msg->Init(info))
    {
        g_gstRos2Msg->Destroy();
        g_gstRos2Msg = NULL;
    }

    return  g_gstRos2Msg;
}

void GstRos2Msg::Destroy()
{
    delete this;
}

int32_t GstRos2Msg::Init(GstRos2MsgCreateInfo *info)
{
    if (info == NULL)
    {
        GSTROS2_ERR("invalid params");
        return -EINVAL;
    }

    m_createInfo = *info;

    return 0;
}

void GstRos2Msg::Deinit()
{
    for (int32_t i = 0; i < MAX_GST_ROS2_PIPELINES; i++)
    {
        if (m_pGstRos2ImgPublisher[i])
        {
            m_pGstRos2ImgPublisher[i]->Destroy();
            m_pGstRos2ImgPublisher[i] = NULL;
        }
        if (m_pGstRos2ImgListener[i])
        {
            m_pGstRos2ImgListener[i]->Destroy();
            m_pGstRos2ImgListener[i] = NULL;
        }
    }

    if (m_pGstRos2MsgPublisher)
    {
        m_pGstRos2MsgPublisher->Destroy();
        m_pGstRos2MsgPublisher = NULL;
    }

    if (m_pGstRos2MsgListener)
    {
        m_pGstRos2MsgListener->Destroy();
        m_pGstRos2MsgListener  = NULL;
    }
}

void GstRos2Msg::SyncTimestamp(int64_t gstTime)
{
    //rclcpp::Clock ros_clock(RCL_ROS_TIME);
    //rclcpp::Time  ros_time = ros_clock.now();
    rclcpp::Time  ros_time = m_createInfo.ros2Node->now();

    m_createInfo.timeNsOffset = ros_time.nanoseconds() - gstTime;

    GSTROS2_DBG("ros_time %ld, gstTime %ld, offset %ld",
        ros_time.nanoseconds(), gstTime, m_createInfo.timeNsOffset);
}

int32_t GstRos2Msg::AdvertiseTopic(GstRos2MsgTopic topic)
{
    int32_t rc = 0;
    if (topic.direction != GstRos2MsgDirectionPublish)
    {
        GSTROS2_ERR("invalid direction");
        return -EINVAL;
    }

    GstRos2MsgPublisher **pub = NULL;
    if (topic.type == GstRos2MsgStr)
    {
        pub = &m_pGstRos2MsgPublisher;
    }
    else
    {
        uint32_t idx = topic.idx;
        if (idx >= MAX_GST_ROS2_PIPELINES)
        {
            GSTROS2_ERR("invalid idx");
            return -EINVAL;
        }
        pub = &m_pGstRos2ImgPublisher[idx];
    }

    if ((*pub) == NULL)
    {
        *pub = GstRos2MsgPublisher::CreateInstance(&m_createInfo);
    }

    if (*pub)
    {
        rc = (*pub)->AdvertiseTopic(topic);
    }

    return 0;
}

int32_t GstRos2Msg::RegisterMsgNotify(GstRos2MsgTopic topic, GstRos2MsgNotifyCb notify)
{
    int32_t rc = 0;
    if (topic.direction != GstRos2MsgDirectionListen)
    {
        GSTROS2_ERR("invalid direction");
        return -EINVAL;
    }

    GstRos2MsgListener **listener = NULL;
    if (topic.type == GstRos2MsgStr)
    {
        listener = &m_pGstRos2MsgListener;
    }
    else
    {
        uint32_t idx = topic.idx;
        if (idx >= MAX_GST_ROS2_PIPELINES)
        {
            GSTROS2_ERR("invalid idx");
            return -EINVAL;
        }
        listener = &m_pGstRos2ImgListener[idx];
    }

    if (*listener)
    {
        GSTROS2_DBG("Notify aready register!");
        return -EINVAL;
    }

    *listener = GstRos2MsgListener::CreateInstance(&m_createInfo);

    if (*listener)
    {
        rc = (*listener)->RegisterMsgNotify(topic, notify);
    }

    return rc;
}

void GstRos2Msg::PublishImage(GstRos2Frame *frame, int32_t topicIdx, void* userData)
{
    if (userData == NULL)
    {
        return;
    }

    GstRos2Msg* msg = (GstRos2Msg*)userData;
    if (msg->m_pGstRos2ImgPublisher[topicIdx])
    {
        msg->m_pGstRos2ImgPublisher[topicIdx]->PublishImage(frame);
    }
}

void GstRos2Msg::PublishSentence(const char* sentence, int32_t topicIdx, void* userData)
{
    if (userData == NULL)
    {
        return;
    }

    GstRos2Msg* msg = (GstRos2Msg*)userData;
    if (msg->m_pGstRos2MsgPublisher)
    {
        msg->m_pGstRos2MsgPublisher->PublishSentence(sentence);
    }
}

