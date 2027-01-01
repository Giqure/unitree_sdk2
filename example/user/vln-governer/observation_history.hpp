#pragma once

#include <cstddef>
#include <deque>
#include <string>
#include <vector>

namespace rs2 { class video_frame; }

class ObservationHistory
{
public:
    explicit ObservationHistory(std::size_t capacity = 200);

    // 每个导航步只追加一次 RGB8 观测，窗口包含当前帧。
    void append(const rs2::video_frame &rgb);
    void clear() { frames_.clear(); }
    std::size_t size() const { return frames_.size(); }

    // 返回 JPEG 的 Base64 数据，不含 data URL 前缀。首次用当前帧兼作历史帧。
    std::vector<std::string> sampleHistory(std::size_t count = 8) const;
    const std::string &current() const;

private:
    std::size_t capacity_;
    std::deque<std::string> frames_;
};
