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
GstRos2MsgPublisher::GstRos2MsgPublisher(GstRos2MsgCreateInfo *info)
{
    m_pImageTransport = NULL;
    m_pImgPublisher   = NULL;
    m_pStrPublisher   = NULL;
    m_pRos2Node       = NULL;
    m_timeNsOffset    = 0;

    Init(info);
}

GstRos2MsgPublisher::~GstRos2MsgPublisher()
{
    Deinit();
}

GstRos2MsgPublisher* GstRos2MsgPublisher::CreateInstance(GstRos2MsgCreateInfo *info)
{
    GstRos2MsgPublisher* gstRos2MsgPublisher = new GstRos2MsgPublisher(info);

    return  gstRos2MsgPublisher;
}

void GstRos2MsgPublisher::Destroy()
{
    delete this;
}

int GstRos2MsgPublisher::Init(GstRos2MsgCreateInfo *info)
{
    m_pRos2Node    = info->ros2Node;
    m_timeNsOffset = info->timeNsOffset;

    return 0;
}

void GstRos2MsgPublisher::Deinit()
{
    m_imgPublisher.shutdown();

    if (m_pImageTransport)
    {
        delete m_pImageTransport;
        m_pImageTransport = NULL;
    }
}

int GstRos2MsgPublisher::AdvertiseTopic(GstRos2MsgTopic topic)
{
    if (topic.direction != GstRos2MsgDirectionPublish)
    {
        GSTROS2_ERR("invalid direction");
        return -EINVAL;
    }

    GSTROS2_PRINT("AdvertiseTopic: directionIdx %d, type %d, topicName %s",
        topic.directionIdx, topic.type, topic.topicName);

    if (topic.type == GstRos2MsgImg)
    {
        // publish camera image
        #ifdef ENABLE_IMAGE_TRANSPORT
            if (m_pImageTransport == NULL && m_imgPublisher == NULL)
            {
                // Known LifecycleNode issue:https://github.com/ros-perception/image_common/issues/108
                m_pImageTransport = new image_transport::ImageTransport(m_pRos2Node);
                if (m_pImageTransport)
                {
                    m_imgPublisher = m_pImageTransport->advertise(topic.topicName, 10);
                }
            }
        #else
            if (m_pImgPublisher == NULL)
            {
                auto qos = rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default);
                //qos.history(RMW_QOS_POLICY_HISTORY_KEEP_ALL);
                //auto qos = rclcpp::SensorDataQoS();
                m_pImgPublisher =
                    m_pRos2Node->create_publisher<sensor_msgs::msg::Image>(topic.topicName, qos);
            }
        #endif
    }
    else if (topic.type == GstRos2MsgStr &&
             m_pStrPublisher == NULL)
    {
        // publish msg info
        auto qos = rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default);
        m_pStrPublisher =
            m_pRos2Node->create_publisher<std_msgs::msg::String>(topic.topicName, qos);
    }

    return 0;
}

int GstRos2MsgPublisher::PublishImage(GstRos2Frame *frame)
{
    // Create a new unique_ptr to an Image message for storage.
    sensor_msgs::msg::Image::UniquePtr imgMsg(new sensor_msgs::msg::Image());

    // Update timestamp with offset
    frame->info.timestamp         = frame->info.timestamp + m_timeNsOffset;

    GstRos2Msg::ConvertFrame2ImgMsg(frame, imgMsg);

    #ifdef ENABLE_IMAGE_TRANSPORT
    m_imgPublisher.publish(std::move(imgMsg));
    #else
    if (m_pImgPublisher)
    {
        m_pImgPublisher->publish(std::move(imgMsg));
    }
    #endif

    return 0;
}

int GstRos2MsgPublisher::PublishSentence(const char* sentence)
{
    std_msgs::msg::String msg;
    msg.data = sentence;

    if(m_pStrPublisher)
    {
        GSTROS2_PRINT("%s", msg.data.c_str());
        m_pStrPublisher->publish(msg);
    }
    return 0;
}
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
GstRos2MsgListener::GstRos2MsgListener(GstRos2MsgCreateInfo *info)
{
    m_pImageTransport   = NULL;
    m_pImgSubscriber    = NULL;
    m_pStrSubscriper    = NULL;
    m_pNotify           = NULL;
    m_pRos2Node         = NULL;
    Init(info);
}

GstRos2MsgListener::~GstRos2MsgListener()
{
    Deinit();
}

GstRos2MsgListener* GstRos2MsgListener::CreateInstance(GstRos2MsgCreateInfo *info)
{
    GstRos2MsgListener* gstRos2MsgListener = new GstRos2MsgListener(info);

    return  gstRos2MsgListener;
}

void GstRos2MsgListener::Destroy()
{
    delete this;
}

int GstRos2MsgListener::Init(GstRos2MsgCreateInfo *info)
{
    m_pRos2Node = info->ros2Node;
    return 0;
}

void GstRos2MsgListener::Deinit()
{
    m_imgSubscriber.shutdown();

    if (m_pImageTransport)
    {
        delete m_pImageTransport;
        m_pImageTransport = NULL;
    }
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

        const char src[16] = { 0 };
        frame.info.cameraSource = src;

        GstRos2Msg::ConvertImgMsg2Frame(imgMsg, &frame);

        GstRos2MsgPkg msgPkg;
        msgPkg.type    = GstRos2MsgImg;
        msgPkg.data    = (void*)&frame;
        (listener->m_pNotify)(msgPkg);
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

int GstRos2MsgListener::RegisterMsgNotify(GstRos2MsgTopic topic, GstRos2MsgNotifyCb notify)
{
    if (topic.direction != GstRos2MsgDirectionListen)
    {
        GSTROS2_ERR("invalid direction");
        return -EINVAL;
    }

    GSTROS2_PRINT("RegisterMsgNotify: directionIdx %d, type %d, topicName %s",
        topic.directionIdx, topic.type, topic.topicName);

    if (topic.type == GstRos2MsgImg)
    {
        void *cb = (void*) this;
        std::function<void(Ros2ImageMsgType imgMsg)> imgCb =
            [&, cb] (Ros2ImageMsgType imgMsg)
            {
                GstRos2MsgListener::ImageNotify(imgMsg, cb);
            };

        // Subscripe camera image
        #ifdef ENABLE_IMAGE_TRANSPORT
            if (m_pImageTransport == NULL && m_imgSubscriber == NULL)
            {
                m_pImageTransport = new image_transport::ImageTransport(m_pRos2Node);
                if (m_pImageTransport)
                {
                    //m_imgSubscriber = m_pImageTransport->subscribe(
                    //   topic.topicName, 10, &GstRos2MsgListener::ImageNotify, this, NULL);

                    m_imgSubscriber = m_pImageTransport->subscribe(
                        topic.topicName, 10, imgCb, NULL);
                }
            }
        #else
            if (m_pImgSubscriber == NULL)
            {
                auto qos = rclcpp::QoS(rclcpp::KeepLast(10), rmw_qos_profile_default);
                //qos.history(RMW_QOS_POLICY_HISTORY_KEEP_ALL);
                //auto qos = rclcpp::SensorDataQoS();
                m_pImgSubscriber =
                    m_pRos2Node->create_subscription<sensor_msgs::msg::Image>(topic.topicName, qos, imgCb);
            }
        #endif
    }
    else if (topic.type == GstRos2MsgStr && m_pStrSubscriper == NULL)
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
    }

    m_pNotify = notify;

    return 0;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////
GstRos2Msg::GstRos2Msg(GstRos2MsgCreateInfo *info)
{
    for (int i = 0; i < MAX_GST_ROS2_MSG_NUM; i++)
    {
        m_pGstRos2Publisher[i]   =  NULL;
        m_pGstRos2MsgListener[i] =  NULL;
    }

    Init(info);
}

GstRos2Msg::~GstRos2Msg()
{
    Deinit();
}

GstRos2Msg* GstRos2Msg::CreateInstance(GstRos2MsgCreateInfo *info)
{
    static GstRos2Msg* g_gstRos2Msg = NULL;
    if (g_gstRos2Msg == NULL && info != NULL)
    {
        g_gstRos2Msg = new GstRos2Msg(info);
    }
    return  g_gstRos2Msg;
}

void GstRos2Msg::Destroy()
{
    delete this;
}

int GstRos2Msg::Init(GstRos2MsgCreateInfo *info)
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
    for (int i = 0; i < MAX_GST_ROS2_MSG_NUM; i++)
    {
        if (m_pGstRos2Publisher[i])
        {
            m_pGstRos2Publisher[i]->Destroy();
            m_pGstRos2Publisher[i] = NULL;
        }
        if (m_pGstRos2MsgListener[i])
        {
            m_pGstRos2MsgListener[i]->Destroy();
            m_pGstRos2MsgListener[i] = NULL;
        }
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

int GstRos2Msg::AdvertiseTopic(GstRos2MsgTopic topic)
{
    if (topic.direction != GstRos2MsgDirectionPublish)
    {
        GSTROS2_ERR("invalid direction");
        return -EINVAL;
    }

    uint32_t idx = topic.directionIdx;
    if (idx >= MAX_GST_ROS2_MSG_NUM)
    {
        GSTROS2_ERR("invalid idx");
        return -EINVAL;
    }

    if (m_pGstRos2Publisher[idx] == NULL)
    {
        m_pGstRos2Publisher[idx] = GstRos2MsgPublisher::CreateInstance(&m_createInfo);
    }

    if (m_pGstRos2Publisher[idx])
    {
        m_pGstRos2Publisher[idx]->AdvertiseTopic(topic);
    }

    return 0;
}

int GstRos2Msg::RegisterMsgNotify(GstRos2MsgTopic topic, GstRos2MsgNotifyCb notify)
{
    int rc = 0;
    if (topic.direction != GstRos2MsgDirectionListen)
    {
        GSTROS2_ERR("invalid direction");
        return -EINVAL;
    }

    int idx = topic.directionIdx;
    if (idx < 0 || idx >= MAX_GST_ROS2_MSG_NUM)
    {
        GSTROS2_ERR("invalid idx");
        return -EINVAL;
    }

    if (m_pGstRos2MsgListener[idx])
    {
        GSTROS2_DBG("Notift already exist");
        return -EALREADY;
    }

    m_pGstRos2MsgListener[idx] = GstRos2MsgListener::CreateInstance(&m_createInfo);

    if (m_pGstRos2MsgListener[idx])
    {
        rc = m_pGstRos2MsgListener[idx]->RegisterMsgNotify(topic, notify);
    }
    return rc;
}

void GstRos2Msg::PublishImage(GstRos2Frame *frame, int topicIdx, void* userData)
{
    if (userData == NULL)
    {
        return;
    }

    GstRos2Msg* msg = (GstRos2Msg*)userData;
    if (msg->m_pGstRos2Publisher[topicIdx])
    {
        msg->m_pGstRos2Publisher[topicIdx]->PublishImage(frame);
    }
}

void GstRos2Msg::PublishSentence(const char* sentence, int topicIdx, void* userData)
{
    if (userData == NULL)
    {
        return;
    }

    GstRos2Msg* msg = (GstRos2Msg*)userData;
    if (msg->m_pGstRos2Publisher[topicIdx])
    {
        msg->m_pGstRos2Publisher[topicIdx]->PublishSentence(sentence);
    }
}

void GstRos2Msg::ConvertFrame2ImgMsg(GstRos2Frame *frame, sensor_msgs::msg::Image::UniquePtr& imgMsg)
{
    if (frame == NULL  ||
        imgMsg == NULL ||
        frame->info.cameraSource == NULL ||
        frame->info.format == NULL)
    {
        return;
    }

    imgMsg->header.stamp.sec      = (int32_t)(frame->info.timestamp / 1000000000);
    imgMsg->header.stamp.nanosec  = (uint32_t)(frame->info.timestamp % 1000000000);

    char frameIdString[48];
    snprintf((char *)frameIdString, sizeof(frameIdString),
        GST_ROS2_FRAME_ID,
        frame->info.cameraSource,
        frame->info.pipelineId,
        frame->info.cameraId,
        frame->info.frameId);

    imgMsg->header.frame_id       = (const char*)frameIdString;
    imgMsg->width                 = frame->info.width;
    imgMsg->height                = frame->info.height;
    imgMsg->encoding              = frame->info.format;
    imgMsg->is_bigendian          = false;
    imgMsg->step                  = frame->info.stride;

    // TODO: copy non-blanking data according to format
    imgMsg->data.insert(imgMsg->data.end(), frame->data, frame->data + frame->info.size);

    //GSTROS2_DBG("frame_id %s, encoding %s, size %lu, ts %d(s)-%u(ns)",
    //    imgMsg->header.frame_id.c_str(),
    //    imgMsg->encoding.c_str(),
    //    imgMsg->data.size(),
    //    imgMsg->header.stamp.sec,
    //    imgMsg->header.stamp.nanosec);

}

void GstRos2Msg::ConvertImgMsg2Frame(Ros2ImageMsgType imgMsg, GstRos2Frame *frame)
{
    if (frame == NULL || imgMsg == NULL || frame->info.cameraSource == NULL)
    {
        return;
    }

    sscanf(imgMsg->header.frame_id.c_str(),
        GST_ROS2_FRAME_ID,
        (char*) frame->info.cameraSource,
        &frame->info.pipelineId,
        &frame->info.cameraId,
        &frame->info.frameId);

    frame->info.size         = (uint32_t) imgMsg->data.size();
    frame->info.width        = imgMsg->width;
    frame->info.height       = imgMsg->height;
    frame->info.format       = imgMsg->encoding.c_str();

    //frame->info.stride       = imgMsg->step;
    GetAlignment(frame->info.cameraSource,
                 GetFormatType(frame->info.format),
                 frame->info.width,   frame->info.height,
                 &frame->info.stride, &frame->info.slice);

    frame->data              = (uint8_t*) imgMsg->data.data();
    frame->info.timestamp    = (int64_t)(imgMsg->header.stamp.sec) * 1000000000 +
                               (int64_t)(imgMsg->header.stamp.nanosec);

    //GSTROS2_DBG(GST_ROS2_FRAME_ID" format %s, size %lu, ts %d(s)-%u(ns)",
    //    frame->info.cameraSource,
    //    frame->info.pipelineId,
    //    frame->info.cameraId,
    //    frame->info.frameId,
    //    frame->info.format,
    //    frame->info.size,
    //    imgMsg->header.stamp.sec,
    //    imgMsg->header.stamp.nanosec);
}
