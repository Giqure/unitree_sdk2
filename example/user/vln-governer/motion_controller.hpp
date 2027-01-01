#pragma once

#include "action_parser.hpp"
#include <unitree/robot/as2/sport/sport_client.hpp>
#include <csignal>

class MotionController
{
public:
    MotionController(unitree::robot::as2::SportClient &client,
                     const volatile std::sig_atomic_t &stopRequested)
        : client_(client), stopRequested_(stopRequested) {}
    MotionController(const MotionController &) = delete;
    MotionController &operator=(const MotionController &) = delete;

    void stand();
    // 每个动作结束都停车。收到 stop 或中断时返回 false，结束导航。
    bool execute(const Action &action);

private:
    void stop();
    unitree::robot::as2::SportClient &client_;
    const volatile std::sig_atomic_t &stopRequested_;
};
