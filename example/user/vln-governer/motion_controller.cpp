#include "motion_controller.hpp"
#include <unitree/robot/internal/internal_error.hpp>

#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace
{
using Clock = std::chrono::steady_clock;
using Seconds = std::chrono::duration<double>;
using namespace std::chrono_literals;

// 与 rule_app 的 RuleExecutor 默认参数一致。
constexpr float forwardSpeed = 0.3f; // m/s
constexpr float turnSpeed = 0.5f;    // rad/s
constexpr double turnStepRad = turnStepDeg * 3.141592653589793 / 180.0;
}

void MotionController::stop()
{
    constexpr int maxAttempts = 3;
    int attempt = 0;
    while (++attempt && !stopRequested_)
    {
        const auto start = Clock::now();
        const int rc = client_.StopMove();
        const double stopMs = std::chrono::duration<double, std::milli>(Clock::now() - start).count();

        if (rc == 0)
        {
            std::cout << "[As2] StopMove 成功. (" << attempt << '/' << maxAttempts << " "
                      << stopMs << "ms)" << std::endl;
            return;
        }

        std::cerr << "[As2] StopMove 失败. (" << attempt << '/' << maxAttempts << " "
                  << stopMs << "ms) 错误码 " << rc << "." << std::endl;
        if (attempt == maxAttempts)
        {
            std::cerr << "[As2] StopMove 失败, 达到尝试次数." << std::endl; 
            break;
        }
        std::this_thread::sleep_for(20ms);
    }

    std::cerr << "[As2] stop 失败，抛出了异常。" << std::endl; 
    throw std::runtime_error("[As2] stop 失败");
}

void MotionController::stand()
{
    std::string lastFsmName;
    std::map<std::string, std::string> state;
    constexpr int maxAttempts = 50;
    int attempt = 0;
    while (++attempt && !stopRequested_)
    {
        std::this_thread::sleep_for(200ms);
        int rc = client_.GetState(state);
        if (rc != 0)
        {
            std::cout << "[As2] 获取状态失败. (" << attempt << '/' << maxAttempts << ")" << std::endl;
            continue;
        }

        if (state.at("fsm_name") == "NORMAL_WALK")
        {
            std::cout << "[As2] 狗在可行走状态. (" << attempt << '/' << maxAttempts << ")" << std::endl;
            return;
        }

        if (state.at("fsm_name") != lastFsmName)
        {
            attempt = 0;
            lastFsmName = state.at("fsm_name");
        }

        if (lastFsmName == "PASSIVE" || lastFsmName == "STAND_DOWN")
        {
            client_.RecoveryStand();
            std::cout << "[As2] RecoveryStand. (" << attempt << '/' << maxAttempts << ")" << std::endl;
        }
        else if (lastFsmName == "STAND_UP")
        {
            client_.BalanceStand();
            std::cout << "[As2] BalanceStand. (" << attempt << '/' << maxAttempts << ")" << std::endl;
        }
        else
        {
            std::cout << "[As2] 检查狗的状态, 当前状态" << lastFsmName << ". " << std::endl;
        }

        if (attempt == maxAttempts)
        {
            std::cerr << "[As2] 初始状态设置失败, 达到尝试次数." << std::endl;
            break;
        }
    }
}

bool MotionController::execute(const Action &action)
{
    if (action.type == ActionType::Stop)
    {
        stop();
        return false;
    }

    float vx = 0, yaw = 0;
    double seconds;
    if (action.type == ActionType::Forward)
    {
        vx = forwardSpeed;
        seconds = action.distanceMeters / forwardSpeed;
    }
    else if (action.type == ActionType::TurnLeft || action.type == ActionType::TurnRight)
    {
        yaw = action.type == ActionType::TurnLeft ? turnSpeed : -turnSpeed;
        seconds = turnStepRad / turnSpeed;
    }
    else
        throw std::invalid_argument("未知运动类型");

    std::cout << "[As2] 执行 " << action << "." << std::endl;
    const int rc = client_.Move(vx, 0, yaw);
    const auto returned = Clock::now();
    if (rc != 0)
    {
        stop();
        std::cerr << "[As2] Move 失败，已跳过剩余等待并收到停车成功回复" << std::endl;
        return true;
    }

    const auto deadline = returned + Seconds(seconds);
    while (!stopRequested_ && Clock::now() < deadline)
        std::this_thread::sleep_for(std::min<Seconds>(deadline - Clock::now(), 20ms));

    stop();
    return true;
}
