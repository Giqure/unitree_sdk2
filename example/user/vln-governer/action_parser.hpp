#pragma once

#include <ostream>
#include <string>
#include <vector>

enum class ActionType { Stop = 0, Forward = 1, TurnLeft = 2, TurnRight = 3 };

inline constexpr int turnStepDeg = 15;

struct Action
{
    ActionType type;
    double distanceMeters = 0; // 仅 Forward 使用，转向仍按每步 15° 执行。
};

// 只取前两条子指令，每条最多 3 个元动作。前进连续执行，转向分步执行。
std::vector<Action> parseActions(const std::string &text);
std::ostream &operator<<(std::ostream &out, const Action &action);
