#ifndef UNITREE_RULE_EXECUTOR_HPP
#define UNITREE_RULE_EXECUTOR_HPP

#include <unitree/robot/as2/sport/sport_client.hpp>
#include "parse.hpp"
#include "realsense_recorder.hpp"
#include "video_recorder.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>
#include <utility>

// 把规则(RuleFileReader 解析出的每一行)换算成对 SportClient 的运动调用。
class RuleExecutor
{
public:
    // 可调参数：速度、纯数字的换算倍率、缺省转角等
    struct Config
    {
        float  forwardSpeed   = 0.3f;  // m/s，前进线速度
        float  turnSpeed      = 0.5f;  // rad/s，转向角速度
        double distQuantum    = 0.25;  // 纯数字时每单位米数
        double angleQuantum   = 15.0;  // 纯数字时每单位度数
        double defaultTurnDeg = 90.0;  // turn 缺省角度
        double standDelaySec  = 3.0;   // 执行前站立等待秒数

        // capture 录制用的组播取流参数
        std::string videoIface;               // 网卡名,一般传入 argv[1]
        std::string multicastAddr = "230.1.1.1"; // 组播地址
        int         multicastPort = 1720;        // 端口
    };

    explicit RuleExecutor(unitree::robot::as2::SportClient& client)
        : client_(client) { setupRecorder(); }

    RuleExecutor(unitree::robot::as2::SportClient& client, Config cfg)
        : client_(client), cfg_(cfg) { setupRecorder(); }

    // 站稳 -> 逐条执行 -> 停止
    void run(const RuleFileReader::Data& rules)
    {
        client_.RecoveryStand();
        client_.BalanceStand();
        sleepSeconds(cfg_.standDelaySec);
        for (const auto& row : rules) execute(row);
        client_.StopMove();
    }

    // 执行单条规则
    void execute(const RuleFileReader::Row& row)
    {
        if (row.empty()) return;
        const std::string cmd = toLower(row[0]);

        if (cmd == "forward")
        {
            forwardAction(row.size() > 1 ? parseDistanceMeters(row[1]) : 0.0);
        }
        else if (cmd == "turn")
        {
            if (row.size() < 2) { warn("turn 缺少方向"); return; }
            const std::string dir = toLower(row[1]);
            const std::string* val = row.size() > 2 ? &row[2] : nullptr;
            if (isLeft(dir))       turnAction(true, val);
            else if (isRight(dir)) turnAction(false, val);
            else warn("未知转向方向 '" + row[1] + "'");
        }
        else if (cmd == "tl") turnAction(true, row.size() > 1 ? &row[1] : nullptr);
        else if (cmd == "tr") turnAction(false, row.size() > 1 ? &row[1] : nullptr);
        else if (cmd == "nothing")
        {
            if (row.size() != 2 || row[1].empty()) { warn("nothing 需要一个时间参数"); return; }
            sleepSeconds(parseTimeSeconds(row[1]));
        }
        else if (cmd == "stop" || cmd == "no")
        {
            stopAction(row.size() > 1 ? parseTimeSeconds(row[1]) : 0.0);
        }
        else if (cmd == "capture") captureAction(row);
        else warn("未知指令 '" + row[0] + "'");
    }

private:
    void setupRecorder()
    {
        recorder_.configure(cfg_.videoIface, cfg_.multicastAddr, cfg_.multicastPort);
    }

    void captureAction(const RuleFileReader::Row& row)
    {
        if (row.size() < 2) { warn("capture 缺少录像类型"); return; }
        const auto type = toLower(row[1]);
        const auto action = toLower(row.back());
        if (action != "start" && action != "stop")
        {
            warn("capture 末尾需要 start 或 stop");
            return;
        }

        if (type == "gstream")
        {
            if (row.size() != 4 || row[2].empty())
            {
                warn("格式应为 capture:GStream:<path>:<start|stop>");
                return;
            }
            if (action == "start") recorder_.start(row[2]);
            else recorder_.stop();
        }
        else if (type == "realsense")
        {
            if (row.size() != 5)
            {
                warn("格式应为 capture:Realsense:<domain-id>:<S/N>:<start|stop>");
                return;
            }

            const auto& domain = row[2];
            int domainId = 1;
            if (!domain.empty())
            {
                const auto end = domain.data() + domain.size();
                const auto result = std::from_chars(domain.data(), end, domainId);
                if (result.ec != std::errc{} || result.ptr != end)
                {
                    warn("无效的 DDS 域 ID '" + domain + "'");
                    return;
                }
            }

            // 启停都先匹配本条规则的设备，匹配失败时不操作原连接。
            if (!realsenseRecorder_.connect(domainId, row[3])) return;
            const bool ok = action == "start" ? realsenseRecorder_.start() : realsenseRecorder_.stop();
            if (!ok) warn("RealSense 录像 " + action + " 失败");
        }
        else warn("未知录像类型 '" + row[1] + "'");
    }

    static std::string toLower(std::string s)
    {
        std::transform(s.begin(), s.end(), s.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        return s;
    }
    static bool isLeft(const std::string& d)  { return d == "left"  || d == "l"; }
    static bool isRight(const std::string& d) { return d == "right" || d == "r"; }
    static double deg2rad(double deg) { return deg * M_PI / 180.0; }
    static void warn(const std::string& msg) { std::cerr << "[warn] " << msg << "，跳过\n"; }
    static void sleepSeconds(double s)
    {
        if (s > 0) std::this_thread::sleep_for(std::chrono::duration<double>(s));
    }

    // "2"/"2m"/"50cm"/"90d"/"1.57rad" -> 数字 + 单位(小写)
    static std::pair<double, std::string> splitValueUnit(const std::string& token)
    {
        size_t i = 0;
        while (i < token.size() &&
               (std::isdigit(static_cast<unsigned char>(token[i])) ||
                token[i] == '.' || token[i] == '+' || token[i] == '-'))
        {
            ++i;
        }
        double num = i > 0 ? std::stod(token.substr(0, i)) : 0.0;
        std::string unit = toLower(token.substr(i));
        return {num, unit};
    }

    double parseDistanceMeters(const std::string& token) const
    {
        auto [num, unit] = splitValueUnit(token);
        if (unit.empty()) return num * cfg_.distQuantum;
        if (unit == "m")  return num;
        if (unit == "cm") return num / 100.0;
        warn("未知距离单位 '" + unit + "'");
        return num * cfg_.distQuantum;
    }

    // "2"/"2s"/"500ms" -> 秒;无单位默认按秒
    double parseTimeSeconds(const std::string& token) const
    {
        auto [num, unit] = splitValueUnit(token);
        if (unit.empty()) return num;          // 无单位默认秒
        if (unit == "s")  return num;
        if (unit == "ms") return num / 1000.0;
        warn("未知时间单位 '" + unit + "'");
        return num;
    }

    double parseAngleRadians(const std::string& token) const
    {
        auto [num, unit] = splitValueUnit(token);
        if (unit.empty()) return deg2rad(num * cfg_.angleQuantum);
        if (unit == "rad") return num;
        if (unit == "d" || unit == "de" || unit == "deg" ||
            unit == "degree" || unit == "degrees")
        {
            return deg2rad(num);
        }
        warn("未知角度单位 '" + unit + "'");
        return deg2rad(num * cfg_.angleQuantum);
    }

    void stopAction(double seconds)
    {
        std::cout << "stop " << seconds << "s -> 原地保持不动\n";
        client_.StopMove();
        sleepSeconds(seconds);
    }

    void forwardAction(double meters)
    {
        double t = std::fabs(meters) / cfg_.forwardSpeed;
        std::cout << "forward " << meters << "m -> Move(" << cfg_.forwardSpeed
                  << ",0,0) for " << t << "s\n";
        client_.Move(cfg_.forwardSpeed, 0, 0);
        sleepSeconds(t);
        client_.StopMove();
    }

    void turnAction(bool left, const std::string* valueToken)
    {
        double angle = valueToken ? parseAngleRadians(*valueToken)
                                  : deg2rad(cfg_.defaultTurnDeg);
        float vyaw = left ? cfg_.turnSpeed : -cfg_.turnSpeed;
        double t = std::fabs(angle) / cfg_.turnSpeed;
        std::cout << "turn " << (left ? "left" : "right") << " "
                  << (angle * 180.0 / M_PI) << "deg -> Move(0,0," << vyaw
                  << ") for " << t << "s\n";
        client_.Move(0, 0, vyaw);
        sleepSeconds(t);
        client_.StopMove();
    }

    unitree::robot::as2::SportClient& client_;
    Config cfg_{};
    VideoRecorder recorder_{};
    RealsenseRecorder realsenseRecorder_{};
};

#endif // UNITREE_RULE_EXECUTOR_HPP
