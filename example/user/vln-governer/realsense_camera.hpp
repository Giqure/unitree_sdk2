#pragma once

#include <librealsense2/rs.hpp>
#include <csignal>
#include <memory>
#include <string>

class RealSenseCamera
{
public:
    RealSenseCamera(const std::string &orinIp, const volatile std::sig_atomic_t &stopRequested);
    ~RealSenseCamera();

    // 丢弃积压帧，等到新的对齐 RGB-D 帧对。中断时返回空帧。
    rs2::frameset waitForFreshFrames();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
