//=============================================================================
//
//Copyright (c) 2025 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear
//
//=============================================================================


#include <chrono>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "llm_genie.hpp"


void Dialog::queryCallback(const char *responseStr,
                           const GenieDialog_SentenceCode_t sentenceCode,
                           const void *userData) {
    Dialog *dialog = static_cast<Dialog *>(const_cast<void *>(userData)); // Cast user data to Dialog pointer
    switch (sentenceCode) {
        case GENIE_DIALOG_SENTENCE_COMPLETE:
            std::cout << "[COMPLETE]: " << std::flush;
            break;
        case GENIE_DIALOG_SENTENCE_BEGIN:
            std::cout << "[BEGIN]: " << std::flush;
            break;
        case GENIE_DIALOG_SENTENCE_CONTINUE:
            break;
        case GENIE_DIALOG_SENTENCE_END:
            std::cout << "[END]" << std::flush;
            break;
        case GENIE_DIALOG_SENTENCE_ABORT:
            std::cout << "[ABORT]: " << std::flush;
            break;
        default:
            std::cout << "[UNKNOWN]: " << std::flush;
            break;
    }
        if (responseStr != NULL) {
                std::cout << responseStr << std::flush;
                dialog->res_ans_str_ += responseStr;
        }
}


LlmGenieNode::LlmGenieNode(std::string node_name) : Node(node_name), node_name_(node_name),
                                                    GenieDialog(nullptr)
{
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "begin genie");
    input_talk_sub_ = this->create_subscription<llm_genie_interface::msg::UserInput>("/user_input", 10,
                                                                                           std::bind(
                                                                                                   &LlmGenieNode::userinput_callback,
                                                                                                   this,
                                                                                                   std::placeholders::_1));
    talk_response_publisher_ = this->create_publisher<
            llm_genie_interface::msg::Response>("/llm_response", 10);
    input_talk_ = this->declare_parameter<std::string>("input_talk_", "");
    is_launch_ = this->declare_parameter<bool>("is_launch_", true);
    llm_current_workspace_ = this->declare_parameter<std::string>("llm_current_workspace_", ".");
    llm_config_file_ = this->declare_parameter<std::string>("llm_config_file_", " htp-model-config-tinyllama.json");
    abs_config_path_para_ = this->declare_parameter<std::string>("abs_config_path_para_", "");
    construct_dialog_process();
}

LlmGenieNode::~LlmGenieNode() {
}


bool LlmGenieNode::construct_dialog_process() {
    char *buffer;
    //check the workding directory
    if ((buffer = getcwd(nullptr, 0)) == nullptr) {
        perror("getcwd error");
        RCLCPP_ERROR(rclcpp::get_logger(node_name_), "getcwd error");
    } else {
        printf("current working directory path is: %s\n", buffer);
        RCLCPP_INFO(rclcpp::get_logger(node_name_), "current abs working directory path: %s", buffer);
    }
    std::string current_abs_path = buffer; //temp change to abs path
    llm_current_workspace_ = current_abs_path + "/src/llm_genie";
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "current llm abs working directory path: %s",
                llm_current_workspace_.c_str());
    free(buffer);
    std::string llm_current_workspace_pre_built;
    llm_current_workspace_pre_built = llm_current_workspace_ + "/pre-built/arm64-ubuntu-2204";
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "llm_current_workspace_pre_built path: %s",
                llm_current_workspace_pre_built.c_str());
    std::cout << "Using libGenie.so version " << Genie_getApiMajorVersion() << "."
              << Genie_getApiMinorVersion() << "." << Genie_getApiPatchVersion() << "\n"
              << std::endl;
    abs_config_path_ = llm_current_workspace_pre_built + "/conf/htp-model-config-tinyllama.json";
    if(is_launch_)
        abs_config_path_ = abs_config_path_para_;
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "abs_config path: %s",
                abs_config_path_.c_str());
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "llm_config_file_: %s",
                llm_config_file_.c_str());
    std::ifstream configStream(abs_config_path_);
    std::string config;
    std::getline(configStream, config, '\0');
    try {
        GenieDialog = std::make_unique<Dialog>(config);
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return EXIT_FAILURE;
    }

    return EXIT_SUCCESS;

}


void LlmGenieNode::userinput_callback(const llm_genie_interface::msg::UserInput &llm_user_input_msg) {
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "**********go into userinput call back function***********");
    input_talk_ = llm_user_input_msg.input_text;
    RCLCPP_INFO(rclcpp::get_logger(node_name_), "input talk is: %s\n", input_talk_.c_str());
    res_answer_ = "";
    GenieDialog->query(input_talk_);
    llm_genie_interface::msg::Response llm_response;
    llm_response.response_text = GenieDialog->get_resanswer();
    talk_response_publisher_->publish(llm_response);

}

