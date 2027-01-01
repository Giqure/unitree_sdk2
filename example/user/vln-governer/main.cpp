#include "action_parser.hpp"
#include "motion_controller.hpp"
#include "observation_history.hpp"
#include "realsense_camera.hpp"
#include "simplevln_client.hpp"
#include <unitree/robot/as2/sport/sport_client.hpp>
#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/common/exception.hpp>
#include <csignal>
#include <iostream>
#include <string>
#include <vector>

namespace
{
volatile std::sig_atomic_t stopRequested = 0;

void requestStop(int)
{
    stopRequested = 1;
}
}

int main(int argc, char **argv) try
{
    if ((argc != 3 && argc != 4) || argv[1][0] == '\0' || argv[2][0] == '\0')
    {
        std::cerr << "[governer] Usage: " << argv[0] << " networkInterface \"instruction\" [Orin IPv4]" << std::endl;
        return 1;
    }

    const std::string networkInterface = argv[1];
    const std::string instruction = argv[2];
    const std::string orinIp = argc == 4 ? argv[3] : "100.72.8.78";
    std::signal(SIGINT, requestStop);
    std::signal(SIGTERM, requestStop);
    std::cout << "[As2] Unitree 网卡: " << networkInterface << std::endl
              << "[governer] 导航指令: " << instruction << std::endl;

    // 在 DDS 启动后台线程前初始化 libcurl。
    SimpleVLNClient simplevln;
    std::cout << "[VLN] 客户端初始化完成: " << simplevln.endpoint()
              << " | 模型: " << simplevln.model() << std::endl;

    // 确认相机能提供完整的 RGB-D 帧对后，才进入站立流程。
    RealSenseCamera camera(orinIp, stopRequested);
    if (!camera.waitForFreshFrames() || stopRequested)
        return 0;

    // AS2 使用 DDS Domain 0，网卡由命令行指定。
    unitree::robot::ChannelFactory::Instance()->Init(0, networkInterface);
    unitree::robot::as2::SportClient sportClient;
    sportClient.Init();

    // VXLAN 上首次 RPC 可能早于 DDS 端点匹配。只重试只读查询，不重发站立指令。
    constexpr int maxAttempts = 4;
    std::string serverVersion;
    for (int attempt = 1; attempt <= maxAttempts && !stopRequested; ++attempt)
    {
        std::cout << "[As2] 等待运动服务 (" << attempt << '/' << maxAttempts << ')' << std::endl;
        serverVersion = sportClient.GetServerApiVersion();
        if (!serverVersion.empty())
            break;
    }
    if (stopRequested)
        return 0;
    if (serverVersion.empty())
    {
        std::cerr << "[As2] 未收到运动服务版本，网卡 " << networkInterface << "，未发送站立指令" << std::endl;
        return 1;
    }
    std::cout << "[As2] 运动服务已响应，API 版本 " << serverVersion << std::endl;

    sportClient.SetTimeout(25.0f);
    MotionController controller(sportClient, stopRequested);
    std::cout << "[As2] 准备站立，Ctrl+C 停止导航" << std::endl;
    controller.stand();
    // 运动中缩短同步 RPC 的等待时间，避免网络故障长时间阻塞停车。
    sportClient.SetTimeout(0.5f);

    ObservationHistory history;
    std::vector<Action> actions;
    std::size_t next = 0;
    while (!stopRequested)
    {
        // 丢弃站立或上一个动作期间积压的帧，等待下一组有效观测。
        {
            const auto frames = camera.waitForFreshFrames();
            if (!frames || stopRequested)
                break;
            const auto rgb = frames.get_color_frame();
            const auto depth = frames.get_depth_frame();
            history.append(rgb);
            std::cout << "[Realsense] RGB #" << rgb.get_frame_number() << " | 对齐深度 #"
                      << depth.get_frame_number() << std::endl;
        }
        if (stopRequested)
            break;

        // 仍有待执行的动作时只记录观测，整批执行完再请求模型。
        if (next == actions.size())
        {
            const auto past = history.sampleHistory();
            std::cout << "[VLN] 推理中，历史帧数 " << past.size() << std::endl;
            const auto text = simplevln.predict(instruction, past, history.current(), &stopRequested);
            if (stopRequested)
                break;
            std::cout << "[VLN] 动作文本: " << text << std::endl;
            actions = parseActions(text);
            next = 0;
            std::cout << "[governer] 动作序列: ";
            for (std::size_t i = 0; i < actions.size(); ++i)
                std::cout << (i ? ", " : "") << actions[i];
            std::cout << std::endl;
        }
        if (!controller.execute(actions[next++]))
            break;
    }
    return 0;
}
catch (const rs2::error &error)
{
    std::cerr << "[Realsense] DDS 错误 (" << error.get_failed_function() << "): "
              << error.what() << std::endl;
    return 1;
}
catch (const unitree::common::Exception &error)
{
    std::cerr << "[As2] Unitree SDK 错误 (" << error.GetCode() << "): " << error.what() << std::endl;
    return 1;
}
catch (const std::exception &error)
{
    std::cerr << "[governer] 运行失败: " << error.what() << std::endl;
    return 1;
}
