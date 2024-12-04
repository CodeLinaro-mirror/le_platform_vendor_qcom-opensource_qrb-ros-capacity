//=============================================================================
//
//Copyright (c) 2025 Qualcomm Innovation Center, Inc. All rights reserved.
//SPDX-License-Identifier: BSD-3-Clause-Clear
//
//=============================================================================

#ifndef LLM_GENIE_HPP_
#define LLM_GENIE_HPP_

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include "llm_genie_interface/msg/response.hpp"
#include "llm_genie_interface/msg/user_input.hpp"


//ROS2 common headers
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "GenieCommon.h"
#include "GenieDialog.h"


class Dialog {
public:

    Dialog(const std::string &config) {

        int32_t status_config = GenieDialogConfig_createFromJson(config.c_str(), &m_config_handle);
        if ((GENIE_STATUS_SUCCESS != status_config) || (!m_config_handle)) {
            throw std::runtime_error("Failed to create the dialog config.");
        }
        int32_t status = GenieDialog_create(m_config_handle, &m_handle);
        if ((GENIE_STATUS_SUCCESS != status) || (!m_handle)) {
            throw std::runtime_error("Failed to create the dialog.");
        }
    }

    ~Dialog() {
        int32_t status_config = GenieDialogConfig_free(m_config_handle);
        std::cout << "current status is: " << status_config << std::endl;
        if (GENIE_STATUS_SUCCESS != status_config) {
            std::cerr << "Failed to free the dialog config." << std::endl;
        }
        int32_t status = GenieDialog_free(m_handle);
        if (GENIE_STATUS_SUCCESS != status) {
            std::cerr << "Failed to free the dialog." << std::endl;
        }
    }

    void query(const std::string prompt) {
        res_ans_str_.clear();
        int32_t status = GenieDialog_query(m_handle,
                                           prompt.c_str(),
                                           GenieDialog_SentenceCode_t::GENIE_DIALOG_SENTENCE_COMPLETE,
                                           queryCallback,
                                           this);
        std::cout << "current query status is: " << status << std::endl;
        if (GENIE_STATUS_SUCCESS != status) {
            throw std::runtime_error("Failed to query.");
        }
    }


    std::string get_resanswer() const {
        return res_ans_str_;
    }

    void set_resanswer(std::string &res_ans) {
        res_ans_str_ = res_ans;
    }


private:
    GenieDialog_Handle_t m_handle = NULL;

    static void queryCallback(const char *responseStr,
                              const GenieDialog_SentenceCode_t sentenceCode,
                              const void *);

    std::string res_ans_str_;
    GenieDialogConfig_Handle_t m_config_handle = NULL;
};


class LlmGenieNode : public rclcpp::Node {
public:
    LlmGenieNode(std::string node_name);

    ~LlmGenieNode();

private:
    // private function
    void userinput_callback(const llm_genie_interface::msg::UserInput &llm_user_input_msg);

    rclcpp::Subscription<llm_genie_interface::msg::UserInput>::SharedPtr input_talk_sub_;
    rclcpp::Publisher<llm_genie_interface::msg::Response>::SharedPtr talk_response_publisher_;

    bool construct_dialog_process();

    // private variable
    std::string node_name_;
    std::string input_talk_;
    bool is_launch_;
    std::string llm_current_workspace_;
    std::string llm_config_file_;
    bool show_kpis_;
    bool save_json_;
    std::string sys_prompt_;
    std::string res_answer_;
    std::string abs_config_path_;
    std::string abs_config_path_para_;
    std::unique_ptr <Dialog> GenieDialog;
};

#endif