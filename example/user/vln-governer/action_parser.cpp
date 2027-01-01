#include "action_parser.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <regex>
#include <stdexcept>

namespace
{
constexpr int maxStepsPerCommand = 3;
constexpr double forwardStepCm = 25.0;
constexpr double maxForwardMeters = maxStepsPerCommand * forwardStepCm / 100.0;

void appendActions(std::string part, std::vector<Action> &actions)
{
    // 实机只接受完整动作，避免把说明文字中的数字或否定句当成运动指令。
    static const std::regex stop(R"(\s*stop\.?\s*)");
    static const std::regex forward(
        R"(\s*(?:move\s+)?forward(?:\s+(\d+(?:\.\d+)?|\.\d+)\s*(cm|centimeters?|m|meters?)?)?\.?\s*)");
    static const std::regex turn(
        R"(\s*(?:turn\s+)?(left|right)(?:\s+(\d+)\s*(?:degrees?|deg|°)?)?\.?\s*)");
    std::transform(part.begin(), part.end(), part.begin(),
                   [](unsigned char c) { return std::tolower(c); });
    std::smatch match;
    if (std::regex_match(part, stop))
    {
        actions.push_back({ActionType::Stop});
        return;
    }
    if (std::regex_match(part, match, forward))
    {
        // SimpleVLN 缺省前进 25 cm，无单位的数值按 cm 解释。
        const double value = match[1].matched ? std::stod(match[1].str()) : forwardStepCm;
        const double meters = match[2].matched && match[2].str().front() == 'm'
                                  ? value : value / 100.0;
        if (!std::isfinite(meters) || meters <= 0)
            throw std::invalid_argument("SimpleVLN 前进距离无效: " + part);
        // 仅限制最大距离，限内不取整到 25 cm 的倍数。
        actions.push_back({ActionType::Forward, std::min(meters, maxForwardMeters)});
        return;
    }
    if (std::regex_match(part, match, turn))
    {
        const double angle = match[2].matched ? std::stod(match[2].str()) : turnStepDeg;
        const auto count = static_cast<int>(std::min<double>(maxStepsPerCommand, std::round(angle / turnStepDeg)));
        if (count == 0)
            throw std::invalid_argument("SimpleVLN 转角不足一个有效步: " + part);
        const auto type = match[1] == "left" ? ActionType::TurnLeft : ActionType::TurnRight;
        actions.insert(actions.end(), count, Action{type});
        return;
    }
    throw std::invalid_argument("SimpleVLN 无法识别动作: " + part);
}
}

std::vector<Action> parseActions(const std::string &text)
{
    // 兼容整段或逐条包裹的 <answer> 标签。
    static const std::regex answer(R"(<answer>([\s\S]*?)</answer>)");
    const auto commands = std::regex_replace(text, answer, "$1");

    std::vector<Action> actions;
    std::size_t start = 0;
    for (int i = 0; i < 2; ++i)
    {
        const auto end = commands.find(',', start);
        appendActions(commands.substr(start, end - start), actions);
        if (end == std::string::npos || actions.back().type == ActionType::Stop)
            break;
        start = end + 1;
    }
    return actions;
}

std::ostream &operator<<(std::ostream &out, const Action &action)
{
    switch (action.type)
    {
    case ActionType::Stop: return out << "stop";
    case ActionType::Forward: return out << "forward " << action.distanceMeters << " m";
    case ActionType::TurnLeft: return out << "turn left " << turnStepDeg << " deg";
    case ActionType::TurnRight: return out << "turn right " << turnStepDeg << " deg";
    }
    throw std::invalid_argument("未知动作");
}
