#include "observation_history.hpp"

#include <librealsense2/rs.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <openssl/evp.h>
#include <cmath>
#include <stdexcept>
#include <utility>

ObservationHistory::ObservationHistory(std::size_t capacity) : capacity_(capacity)
{
    if (capacity_ == 0)
        throw std::invalid_argument("观测窗口容量必须大于 0");
}

void ObservationHistory::append(const rs2::video_frame &rgb)
{
    if (!rgb || rgb.get_profile().format() != RS2_FORMAT_RGB8)
        throw std::invalid_argument("观测需要有效的 RGB8 帧");

    // 只在编码期间借用相机内存。OpenCV 的 JPEG 编码器接收 BGR。
    const cv::Mat view(rgb.get_height(), rgb.get_width(), CV_8UC3,
                       const_cast<void *>(rgb.get_data()), rgb.get_stride_in_bytes());
    cv::Mat bgr;
    cv::cvtColor(view, bgr, cv::COLOR_RGB2BGR);
    std::vector<unsigned char> jpeg;
    if (!cv::imencode(".jpg", bgr, jpeg, {cv::IMWRITE_JPEG_QUALITY, 75}))
        throw std::runtime_error("观测 JPEG 编码失败");

    // EVP_EncodeBlock 在 Base64 数据后写入一个终止符。
    std::string encoded(4 * ((jpeg.size() + 2) / 3) + 1, '\0');
    const int length = EVP_EncodeBlock(reinterpret_cast<unsigned char *>(encoded.data()),
                                       jpeg.data(), static_cast<int>(jpeg.size()));
    if (length <= 0)
        throw std::runtime_error("观测 Base64 编码失败");
    encoded.resize(length);
    frames_.push_back(std::move(encoded));
    if (frames_.size() > capacity_)
        frames_.pop_front();
}

const std::string &ObservationHistory::current() const
{
    if (frames_.empty())
        throw std::logic_error("尚无当前观测");
    return frames_.back();
}

std::vector<std::string> ObservationHistory::sampleHistory(std::size_t count) const
{
    if (frames_.empty() || count == 0)
        return {};
    if (frames_.size() == 1)
        return {current()};

    const std::size_t n = frames_.size() - 1;
    if (n <= count)
        return {frames_.begin(), frames_.end() - 1};
    if (count == 1)
        return {frames_[n - 1]};

    // 对应 SimpleVLN 的 uniform_sample_with_ends，保留最早和最近的历史帧。
    std::vector<std::string> result;
    result.reserve(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        const double index = static_cast<double>(i) * (n - 1) / (count - 1);
        result.push_back(frames_[static_cast<std::size_t>(std::nearbyint(index))]);
    }
    return result;
}
