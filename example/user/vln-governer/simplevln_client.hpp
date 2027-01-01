#pragma once

#include <curl/curl.h>
#include <csignal>
#include <memory>
#include <string>
#include <vector>

class SimpleVLNClient
{
public:
    explicit SimpleVLNClient(std::string baseUrl = "http://127.0.0.1:22001/v1",
                             std::string model = "qwen3vl");

    const std::string &endpoint() const { return endpoint_; }
    const std::string &model() const { return model_; }

    // 输入为已采样的历史帧和当前帧，均为 JPEG Base64。返回去除思考段的动作文本。
    std::string predict(const std::string &instruction, const std::vector<std::string> &history,
                        const std::string &current, const volatile std::sig_atomic_t *stop = nullptr);

private:
    std::string endpoint_;
    std::string model_;
    std::unique_ptr<curl_slist, decltype(&curl_slist_free_all)> headers_{nullptr, curl_slist_free_all};
    std::unique_ptr<CURL, decltype(&curl_easy_cleanup)> handle_{nullptr, curl_easy_cleanup};
};
