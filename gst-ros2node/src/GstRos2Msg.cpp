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
    m_pStrPublisher   = NULL;
    m_pRos2Node         = NULL;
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
    m_pRos2Node = info->ros2Node;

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

    if (topic.type == GstRos2MsgImg &&
        m_pImageTransport == NULL &&
        m_imgPublisher == NULL)
    {
        // publish camera image
        m_pImageTransport = new image_transport::ImageTransport(m_pRos2Node);
        if (m_pImageTransport)
        {
            m_imgPublisher = m_pImageTransport->advertise(topic.topicName, 10);
        }
    }
    else if (topic.type == GstRos2MsgStr &&
             m_pStrPublisher == NULL)
    {
        // publish camera info
        m_pStrPublisher =
            m_pRos2Node->create_publisher<std_msgs::msg::String>(topic.topicName, 10);
    }

    return 0;
}

int GstRos2MsgPublisher::PublishImage(GstRos2Frame frame)
{
    // Create a new unique_ptr to an Image message for storage.
    sensor_msgs::msg::Image::UniquePtr msg(new sensor_msgs::msg::Image());

    //set_now(msg->header.stamp);
    msg->header.frame_id = "camera_frame";
    msg->width           = frame.info.width;
    msg->height          = frame.info.height;
    msg->encoding        = GetFileType((GstRos2Fmt)frame.info.format); //sensor_msgs::image_encodings::TYPE_16UC1;
    msg->is_bigendian    = false;
    msg->step            = frame.info.stride;

    uint8_t *pInfo = (uint8_t *)(&frame.info);
    msg->data.insert(msg->data.begin(), pInfo, pInfo + sizeof(frame.info));
    msg->data.insert(msg->data.end(), frame.data, frame.data + frame.info.size);

    if (m_imgPublisher)
    {
        m_imgPublisher.publish(std::move(msg));
    }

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
    m_pNotify           = NULL;
    m_pStrSubscriper    = NULL;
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

void GstRos2MsgListener::ImageNotify(const sensor_msgs::msg::Image::ConstSharedPtr& msg)
{
    if (m_pNotify)
    {
        GstRos2Frame frame;
        frame.info          = *((GstRos2FrameInfo*) msg->data.data());
        frame.data          = (uint8_t*)(msg->data.data() + sizeof(GstRos2FrameInfo));

        GstRos2MsgPkg msgPkg;
        msgPkg.type    = GstRos2MsgImg;
        msgPkg.data    = (void*)&frame;
        (m_pNotify)(msgPkg);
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

    if (topic.type == GstRos2MsgImg)
    {
        // Subscripe camera image
        m_pImageTransport = new image_transport::ImageTransport(m_pRos2Node);
        if (m_pImageTransport)
        {
            GSTROS2_PRINT("Listening img msg [%s]", topic.topicName);
            m_imgSubscriber = m_pImageTransport->subscribe(
                topic.topicName, 10, &GstRos2MsgListener::ImageNotify, this, NULL);
        }
    }
    else if (topic.type == GstRos2MsgStr)
    {
        // Subscripe camera cfg
        void *cb = (void*) this;
        std::function<void(const std_msgs::msg::String::SharedPtr msg)> msgCb =
            [&, cb] (const std_msgs::msg::String::SharedPtr msg)
            {
                GstRos2MsgListener::SentenceNotify(msg, cb);
            };

        GSTROS2_PRINT("Listening str msg [%s]", topic.topicName);
        m_pStrSubscriper =
            m_pRos2Node->create_subscription<std_msgs::msg::String>(topic.topicName, 1, msgCb);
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

void GstRos2Msg::PublishImage(GstRos2Frame frame, int topicIdx, void* userData)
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
