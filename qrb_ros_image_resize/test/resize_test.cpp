// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "cv_bridge/cv_bridge.h"

#include <qrb_ros_transport/image_utils.hpp>
#include <qrb_ros_transport/type/image.hpp>

#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <fstream>
#include <sys/mman.h>

using namespace qrb_ros::transport::image_utils;
namespace qrb_ros::resize
{
class TestPubNode : public rclcpp::Node
{
public:
  explicit TestPubNode(
                const rclcpp::NodeOptions & options) : rclcpp::Node("Resize_test_Pub", options)
  {
    RCLCPP_INFO(this->get_logger()," === Resize_test_Pub Start === ");

    rclcpp::PublisherOptions pub_options;
    pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
    image_pub_ = this->create_publisher<qrb_ros::transport::type::Image>("/image_raw",
                                                                              10, pub_options);

    // Read and publish the local demo.yuv file
    int count = 1000;
    while (count-- > 0) {
      publish_local_image();
      rclcpp::sleep_for(std::chrono::milliseconds(20));
    }
  }

private:
  std::unique_ptr<char[]> mock_image_data(
                    const std::string &path, int width, int height, const std::string &encoding)
  {
    int size = get_image_align_size(width, height, encoding);
    auto data = std::make_unique<char[]>(size);

    std::ifstream ifs(path, std::ios::in | std::ios::binary);
    if (ifs.is_open()) {
      ifs.read(data.get(), size);
    } else {
      RCLCPP_INFO(this->get_logger(), "mock_image_data ifs.is_open failed");
    }
    ifs.close();
    return data;
  }

  void publish_local_image()
  {
    RCLCPP_INFO(this->get_logger(), " ++ TEST: Publish demo image ++ ");

    int height = 1920;
    int width = 1280;

    // Create and publish the image message
    auto image_msg = std::make_unique<qrb_ros::transport::type::Image>();
    image_msg->header.stamp = this->now();
    image_msg->header.frame_id = "test";
    image_msg->width = width;
    image_msg->height = height;
    image_msg->encoding = "nv12";

    // Allocate dmabuf
    RCLCPP_DEBUG(this->get_logger(), "Allocate dmabuf size.");
    auto size = get_image_align_size(image_msg->width, image_msg->height, "nv12");
    auto dmabuf = lib_mem_dmabuf::DmaBuffer::alloc(size, "/dev/dma_heap/system");
    if (dmabuf == nullptr) {
      RCLCPP_ERROR(rclcpp::get_logger("image_test"), "dma buffer alloc failed");
    }

    // save image data to dmabuf
    RCLCPP_DEBUG(this->get_logger(), "save image data to dmabuf.");
    std::string home_dir = std::getenv("HOME");
    RCLCPP_DEBUG(this->get_logger(), "home_dir is: %s", home_dir.c_str());
    std::string src_path = home_dir + "/demo.yuv";
    RCLCPP_INFO(this->get_logger(), "path is: %s", src_path.c_str());
    auto data = mock_image_data(src_path, width, height, "nv12");
    if (data == nullptr) {
      RCLCPP_ERROR(this->get_logger(), "Failed to read image data.");
    }
    auto step = get_image_stride(width, "nv12");
    if (!save_image_to_dmabuf(dmabuf, data.get(), width, height, step, "nv12", true)) {
      RCLCPP_ERROR(rclcpp::get_logger("image_test"), "dma buffer write failed");
    }
    image_msg->dmabuf = dmabuf;

    RCLCPP_DEBUG(this->get_logger(), "Publishing local image.");
    image_pub_->publish(std::move(image_msg));
    RCLCPP_INFO(this->get_logger(), "Published local image.");
  }

  rclcpp::Publisher<qrb_ros::transport::type::Image>::SharedPtr image_pub_;
};

class TestSubNode : public rclcpp::Node
{
public:
  explicit TestSubNode(
                const rclcpp::NodeOptions & options) : rclcpp::Node("Resize_test_Sub", options)
  {
    RCLCPP_INFO(this->get_logger()," === Resize_test_Sub Start === ");

    rclcpp::SubscriptionOptions sub_options;
    sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
    image_sub_ = this->create_subscription<qrb_ros::transport::type::Image>("/image_resize",
          10, std::bind(&TestSubNode::test_callback, this, std::placeholders::_1), sub_options);

  }

private:
  void test_callback(const qrb_ros::transport::type::Image &image_msg)
  {
    RCLCPP_INFO(this->get_logger(), " --- TEST: received resized image --- ");
    uint32_t aligned_width = align_width(image_msg.width);
    uint32_t aligned_height = align_height(image_msg.height);

    RCLCPP_INFO(this->get_logger(), "src width: %d, height: %d",
                                                            image_msg.width, image_msg.height);
    RCLCPP_INFO(this->get_logger(), "src align width: %d, height: %d",
                                                                    aligned_width, aligned_height);

    auto src_size = get_image_align_size(image_msg.width, image_msg.height, image_msg.encoding);

	// save received image
    void *mapped_data = mmap(nullptr, src_size, PROT_READ, MAP_SHARED, image_msg.dmabuf->fd(), 0);
    if (mapped_data != MAP_FAILED) {
      std::string home_dir = std::getenv("HOME");
      RCLCPP_DEBUG(this->get_logger(), "home_dir is: %s", home_dir.c_str());
      std::string path = home_dir + "/resize_after_image.yuv";
      RCLCPP_DEBUG(this->get_logger(), "path is: %s", path.c_str());
      save_image(static_cast<const uint8_t *>(mapped_data), aligned_width, aligned_height, path);
      munmap(mapped_data, aligned_width * aligned_height * 1.5);
    } else {
      RCLCPP_ERROR(this->get_logger(),"Failed to map file descriptor to memory.");
    }
  }

  void save_image(const uint8_t *data, uint32_t width, uint32_t height, const std::string &file_path)
  {
    std::ofstream file(file_path, std::ios::binary);
    if (file.is_open()) {
      file.write(reinterpret_cast<const char *>(data), width * height * 1.5);
      file.close();
      RCLCPP_INFO(this->get_logger(), "Saved image to %s", file_path.c_str());
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to open file %s", file_path.c_str());
    }
  }

  rclcpp::Subscription<qrb_ros::transport::type::Image>::SharedPtr image_sub_;
};

} // namespace qrb_ros::resize
#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable
// when its library is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::resize::TestSubNode)
RCLCPP_COMPONENTS_REGISTER_NODE(qrb_ros::resize::TestPubNode)

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto pub_node = std::make_shared<qrb_ros::resize::TestPubNode>(rclcpp::NodeOptions());
  auto sub_node = std::make_shared<qrb_ros::resize::TestSubNode>(rclcpp::NodeOptions());

  rclcpp::spin(pub_node);

  rclcpp::spin(sub_node);

  rclcpp::shutdown();

  return 0;
}