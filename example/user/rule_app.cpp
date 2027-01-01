#include <unitree/robot/client/client.hpp>
#include <unitree/robot/as2/sport/sport_client.hpp>
#include "parse.hpp"
#include "rule_executor.hpp"

int main(int argc, char **argv)
{
    if (argc < 3)
    {
        std::cout << "Usage: " << argv[0] << " networkInterface ruleFile" << std::endl;
        exit(-1);
    }

    // 初始化接口
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);

    // 读取规则文件
    RuleFileReader::Data rules;
    try
    {
        RuleFileReader reader;
        rules = reader.read(std::string(argv[2]));
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }

    // 实例化 sport_client 并初始化
    // As2:与官方 example/as2/sport 一致,超时 25s,不启用租约
    unitree::robot::as2::SportClient sport_client;
    sport_client.SetTimeout(25.0f); // 超时时间
    sport_client.Init();

    // 交给封装好的执行器：站稳 -> 逐条执行 -> 停止
    // 把网卡名传给执行器,capture 录制会用同一张网卡收组播视频流
    RuleExecutor::Config cfg;
    cfg.videoIface = argv[1];
    RuleExecutor(sport_client, cfg).run(rules);

    return 0;
}
