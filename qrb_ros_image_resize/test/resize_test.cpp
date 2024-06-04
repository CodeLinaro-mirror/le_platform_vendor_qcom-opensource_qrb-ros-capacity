// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "cv_bridge/cv_bridge.h"

#include <qrb_ros_transport/image_utils.hpp> // 添加这一行以包含头文件
#include <qrb_ros_transport/type/image.hpp>

#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <fstream>    // - debug
#include <sys/mman.h> // - debug

namespace qrb_ros::resize {
class TestNode : public rclcpp::Node {
public:
  TestNode(const rclcpp::NodeOptions &options)
      : rclcpp::Node("TestNode", options) {

    rclcpp::SubscriptionOptions sub_options;
    sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;

    image_sub_ = this->create_subscription<qrb_ros::transport::type::Image>(
        "/image_resize", 10,
        std::bind(&TestNode::Test_callback, this, std::placeholders::_1),
        sub_options);

    rclcpp::PublisherOptions pub_options;
    pub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
    image_pub_ = this->create_publisher<qrb_ros::transport::type::Image>(
        "/image_raw", 10, pub_options);

    // Read and publish the local demo.yuv file
    int count = 10;
    while (count-- > 0) {
      publish_local_image();
      rclcpp::sleep_for(std::chrono::seconds(1));
    }
  }

private:
  std::unique_ptr<char[]> mock_image_data(const std::string &path, int width,
                                          int height,
                                          const std::string &encoding) {
    int size = qrb_ros::transport::image_utils::get_image_align_size(
        width, height, encoding);
    auto data = std::make_unique<char[]>(size);

    std::ifstream ifs(path, std::ios::in | std::ios::binary);
    if (ifs.is_open()) {
      ifs.read(data.get(), size);
    } else {
      std::cerr << "open file: " << path << " failed" << std::endl;
      RCLCPP_INFO_STREAM(this->get_logger(),
                         "mock_image_data ifs.is_open failed");
    }
    ifs.close();
    return data;
  }

  void publish_local_image() {
    RCLCPP_INFO_STREAM(this->get_logger(), " ---------- image_test_pub start");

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
    RCLCPP_INFO(this->get_logger(), "Allocate dmabuf size.");
    auto size = qrb_ros::transport::image_utils::get_image_align_size(
        image_msg->width, image_msg->height, "nv12");
    auto dmabuf =
        lib_mem_dmabuf::DmaBuffer::alloc(size, "/dev/dma_heap/system");
    if (dmabuf == nullptr) {
      RCLCPP_ERROR(rclcpp::get_logger("image_test"), "dma buffer alloc failed");
    }

    // save image data to dmabuf
    RCLCPP_INFO(this->get_logger(), "save image data to dmabuf.");
    std::string home_dir = std::getenv("HOME");
    RCLCPP_INFO(this->get_logger(), "home_dir is: %s", home_dir.c_str());
    std::string src_path = home_dir + "/demo.yuv";
    RCLCPP_INFO(this->get_logger(), "path is: %s", src_path.c_str());
    auto data = mock_image_data(src_path, width, height, "nv12");
    if (data == nullptr) {
      RCLCPP_ERROR(this->get_logger(), "Failed to read image data.");
    }
    auto step =
        qrb_ros::transport::image_utils::get_image_stride(width, "nv12");
    if (!qrb_ros::transport::image_utils::save_image_to_dmabuf(
            dmabuf, data.get(), width, height, step, "nv12")) {
      RCLCPP_ERROR(rclcpp::get_logger("image_test"), "dma buffer write failed");
    }
    image_msg->dmabuf = dmabuf;

    RCLCPP_INFO(this->get_logger(), "Publishing local image.");
    image_pub_->publish(std::move(image_msg));
    RCLCPP_INFO(this->get_logger(), "Published local image.");
  }

  void Test_callback(const qrb_ros::transport::type::Image &image_msg) {
    RCLCPP_INFO(this->get_logger(), " ========== Received resized image.");

    uint32_t align_width =
        qrb_ros::transport::image_utils::align_width(image_msg.width);
    uint32_t align_height =
        qrb_ros::transport::image_utils::align_height(image_msg.height);

    RCLCPP_INFO(this->get_logger(), "src width: %d, height: %d",
                image_msg.width, image_msg.height);
    RCLCPP_INFO(this->get_logger(), "src align width: %d, height: %d",
                align_width, align_height);

	// save received image
    void *mapped_data = mmap(nullptr, align_width * align_height * 1.5,
                             PROT_READ, MAP_SHARED, image_msg.dmabuf->fd(), 0);
    if (mapped_data != MAP_FAILED) {
      std::string home_dir = std::getenv("HOME");
      RCLCPP_INFO(this->get_logger(), "home_dir is: %s", home_dir.c_str());
      std::string path = home_dir + "/resize_after_image.yuv";
      RCLCPP_INFO(this->get_logger(), "path is: %s", path.c_str());
      save_image_to_file(static_cast<const uint8_t *>(mapped_data), align_width,
                         align_height, path);
      munmap(mapped_data, align_width * align_height * 1.5);
    } else {
      RCLCPP_ERROR(this->get_logger(),
                   "Failed to map file descriptor to memory.");
    }
  }

  void save_image_to_file(const uint8_t *data, uint32_t width, uint32_t height,
                          const std::string &file_path) {
    std::ofstream file(file_path, std::ios::binary);
    if (file.is_open()) {
      file.write(reinterpret_cast<const char *>(data), width * height * 1.5);
      file.close();
      RCLCPP_INFO(this->get_logger(), "Saved image to %s", file_path.c_str());
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to open file %s",
                   file_path.c_str());
    }
  }

  rclcpp::Subscription<qrb_ros::transport::type::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<qrb_ros::transport::type::Image>::SharedPtr image_pub_;
};

} // namespace qrb_ros::resize

int main(int argc, char *argv[]) {
  // Init ROS 2
  rclcpp::init(argc, argv);

  // Create node option
  rclcpp::NodeOptions options;

  // Create and Run TestNode
  auto node = std::make_shared<qrb_ros::resize::TestNode>(options);
  rclcpp::spin(node);

  // Shutdown ROS 2
  rclcpp::shutdown();
  return 0;
}
