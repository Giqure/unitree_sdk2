#include "simplevln_client.hpp"

#include <nlohmann/json.hpp>
#include <stdexcept>
#include <utility>

namespace
{
using Json = nlohmann::json;

Json textPart(const std::string &text)
{
    return {{"type", "text"}, {"text", text}};
}

Json imagePart(const std::string &jpeg)
{
    if (jpeg.empty())
        throw std::invalid_argument("SimpleVLN 图片数据为空");
    return {{"type", "image_url"}, {"image_url", {{"url", "data:image/jpeg;base64," + jpeg}}}};
}

std::string buildRequest(const std::string &model, const std::string &instruction,
                         const std::vector<std::string> &history, const std::string &current)
{
    Json content = Json::array();
    content.push_back(textPart("Imagine you are a robot programmed for navigation tasks. "
                               "You have been given a video of historical observations"));
    if (history.empty())
        content.push_back(imagePart(current));
    for (const auto &frame : history)
        content.push_back(imagePart(frame));
    content.push_back(textPart(" and an image of the current observation"));
    content.push_back(imagePart(current));
    content.push_back(textPart(". Your assigned task is: '" + instruction + "'. "
                               "Analyze this series of images to decide your next move, which could involve "
                               "turning left or right by a specific degree or moving forward a certain distance."));

    Json messages = Json::array();
    messages.push_back({{"role", "system"}, {"content", Json::array({
        textPart("You are a visual language navigation model.")})}});
    messages.push_back({{"role", "user"}, {"content", std::move(content)}});
    return Json{{"model", model}, {"temperature", 0.3}, {"top_p", 0.95},
                {"max_completion_tokens", 512}, {"messages", std::move(messages)}}.dump();
}

std::string parseAction(const std::string &response)
{
    std::string text;
    try
    {
        const auto json = Json::parse(response);
        text = json.at("choices").at(0).at("message").at("content").get<std::string>();
    }
    catch (const Json::exception &error)
    {
        throw std::runtime_error(std::string("SimpleVLN 响应格式错误: ") + error.what());
    }

    for (auto start = text.find("<think>"); start != std::string::npos; start = text.find("<think>", start))
    {
        const auto end = text.find("</think>", start + 7);
        if (end == std::string::npos)
            throw std::runtime_error("SimpleVLN 返回了未闭合的思考段");
        text.erase(start, end + 8 - start);
    }
    constexpr auto whitespace = " \t\r\n\f\v";
    const auto first = text.find_first_not_of(whitespace);
    if (first == std::string::npos)
        throw std::runtime_error("SimpleVLN 未返回动作文本");
    return text.substr(first, text.find_last_not_of(whitespace) - first + 1);
}

struct Transfer
{
    std::string response;
    const volatile std::sig_atomic_t *stop;
};

std::size_t receive(char *data, std::size_t size, std::size_t count, void *user) noexcept
{
    try
    {
        static_cast<Transfer *>(user)->response.append(data, size * count);
        return size * count;
    }
    catch (...)
    {
        return 0; // 让 libcurl 报告写入失败，避免异常穿过 C 回调。
    }
}

int checkStop(void *user, curl_off_t, curl_off_t, curl_off_t, curl_off_t)
{
    const auto *stop = static_cast<Transfer *>(user)->stop;
    return stop && *stop;
}

void checkCurl(CURLcode rc)
{
    if (rc != CURLE_OK)
        throw std::runtime_error(std::string("SimpleVLN: ") + curl_easy_strerror(rc));
}

struct CurlRuntime
{
    CurlRuntime() { checkCurl(curl_global_init(CURL_GLOBAL_DEFAULT)); }
    ~CurlRuntime() { curl_global_cleanup(); }
};
}

SimpleVLNClient::SimpleVLNClient(std::string baseUrl, std::string model)
    : model_(std::move(model))
{
    static CurlRuntime runtime;
    if (!baseUrl.empty() && baseUrl.back() == '/')
        baseUrl.pop_back();
    if (baseUrl.empty() || model_.empty())
        throw std::invalid_argument("SimpleVLN 服务地址和模型名不能为空");
    endpoint_ = baseUrl + "/chat/completions";

    handle_.reset(curl_easy_init());
    if (!handle_)
        throw std::runtime_error("SimpleVLN 无法创建 HTTP 客户端");

    for (const char *header : {"Content-Type: application/json", "Authorization: Bearer dummy"})
    {
        auto *list = curl_slist_append(headers_.get(), header);
        if (!list)
            throw std::bad_alloc();
        if (!headers_)
            headers_.reset(list);
    }

    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_URL, endpoint_.c_str()));
    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_HTTPHEADER, headers_.get()));
    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_POST, 1L));
    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_NOPROXY, "localhost,127.0.0.1,::1"));
    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_CONNECTTIMEOUT, 5L));
    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_TIMEOUT, 120L));
    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_WRITEFUNCTION, receive));
    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_XFERINFOFUNCTION, checkStop));
    checkCurl(curl_easy_setopt(handle_.get(), CURLOPT_NOPROGRESS, 0L));
}

std::string SimpleVLNClient::predict(const std::string &instruction,
                                     const std::vector<std::string> &history,
                                     const std::string &current, const volatile std::sig_atomic_t *stop)
{
    const auto body = buildRequest(model_, instruction, history, current);
    Transfer transfer{{}, stop};
    auto *curl = handle_.get();
    checkCurl(curl_easy_setopt(curl, CURLOPT_POSTFIELDSIZE_LARGE, static_cast<curl_off_t>(body.size())));
    checkCurl(curl_easy_setopt(curl, CURLOPT_POSTFIELDS, body.c_str()));
    checkCurl(curl_easy_setopt(curl, CURLOPT_WRITEDATA, &transfer));
    checkCurl(curl_easy_setopt(curl, CURLOPT_XFERINFODATA, &transfer));
    const auto rc = curl_easy_perform(curl);
    if (rc == CURLE_ABORTED_BY_CALLBACK && stop && *stop)
        return {};
    checkCurl(rc);

    long status = 0;
    checkCurl(curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status));
    if (status < 200 || status >= 300)
        throw std::runtime_error("SimpleVLN HTTP " + std::to_string(status) + ": "
                                 + transfer.response.substr(0, 512));
    return parseAction(transfer.response);
}
