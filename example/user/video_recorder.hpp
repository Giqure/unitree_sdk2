#ifndef UNITREE_VIDEO_RECORDER_HPP
#define UNITREE_VIDEO_RECORDER_HPP

#include <cctype>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

// 通过 fork + exec 一个 gst-launch-1.0 子进程录制机器人摄像头的 H.264 组播视频流。
// start() 拉起后台录制,stop() 发 SIGINT 让 gst-launch(-e)触发 EOS 干净收尾。
// 录制在后台进行,不阻塞运动规则的执行。
class VideoRecorder
{
public:
    // 组播取流参数;网卡名一般用 rule_app 的 argv[1](与 SDK 通信同一张网卡)。
    void configure(std::string iface, std::string addr, int port)
    {
        iface_ = std::move(iface);
        addr_  = std::move(addr);
        port_  = port;
    }

    ~VideoRecorder()
    {
        // 程序结束时若仍在录制,自动收尾,避免文件损坏 / 子进程残留。
        if (recording()) stop();
    }

    bool recording() const { return pid_ > 0; }

    // 开始录制到 path;按扩展名决定封装格式(.mp4 -> mp4mux,其余 -> 裸 H.264)。
    void start(const std::string& path)
    {
        if (path.empty()) { warn("GStreamer 录像缺少文件地址"); return; }
        if (recording())
        {
            warn("已有录制在进行,先停止旧的再开始新的");
            stop();
        }
        if (iface_.empty())
        {
            warn("未设置网卡名(videoIface),无法录制");
            return;
        }

        const std::vector<std::string> args = buildArgs(path);

        pid_t pid = fork();
        if (pid < 0)
        {
            warn(std::string("fork 失败: ") + std::strerror(errno));
            return;
        }

        if (pid == 0)
        {
            // 子进程:转成 char* 数组并 exec
            std::vector<char*> argv;
            argv.reserve(args.size() + 1);
            for (const auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
            argv.push_back(nullptr);

            execvp(argv[0], argv.data());
            // 只有 exec 失败才会到这里
            std::cerr << "[capture] 无法启动 gst-launch-1.0: "
                      << std::strerror(errno) << std::endl;
            _exit(127);
        }

        // 父进程
        pid_  = pid;
        path_ = path;
        std::cout << ">> 开始录制 -> " << path_ << " (pid=" << pid_ << ")" << std::endl;
    }

    // 停止录制:发 SIGINT 让 gst-launch -e 正常收尾,再回收子进程。
    void stop()
    {
        if (!recording())
        {
            warn("当前没有正在进行的 GStreamer 录像，忽略停止指令");
            return;
        }

        if (kill(pid_, SIGINT) != 0)
        {
            warn(std::string("发送 SIGINT 失败: ") + std::strerror(errno));
        }

        int status = 0;
        while (waitpid(pid_, &status, 0) < 0 && errno == EINTR) {}

        std::cout << ">> 停止录制 -> " << path_ << std::endl;
        pid_  = -1;
        path_.clear();
    }

private:
    static void warn(const std::string& msg) { std::cerr << "[warn] " << msg << "\n"; }

    // 判断是否以某后缀结尾(不区分大小写)。
    static bool endsWith(const std::string& s, const std::string& suffix)
    {
        if (s.size() < suffix.size()) return false;
        for (size_t i = 0; i < suffix.size(); ++i)
        {
            char a = static_cast<char>(std::tolower(
                static_cast<unsigned char>(s[s.size() - suffix.size() + i])));
            char b = static_cast<char>(std::tolower(
                static_cast<unsigned char>(suffix[i])));
            if (a != b) return false;
        }
        return true;
    }

    // 组装 gst-launch-1.0 的 argv 词元。
    // 注意:每个元素 / caps / 属性都要作为独立参数,"!" 也是独立词元。
    std::vector<std::string> buildArgs(const std::string& path) const
    {
        std::vector<std::string> a = {
            "gst-launch-1.0", "-e",
            "udpsrc",
            "address=" + addr_,
            "port=" + std::to_string(port_),
            "multicast-iface=" + iface_,
            "!", "application/x-rtp,media=video,encoding-name=H264",
            "!", "rtph264depay",
            "!", "h264parse", "config-interval=-1",
        };

        if (endsWith(path, ".mp4"))
        {
            a.insert(a.end(), {"!", "mp4mux"});
        }
        else
        {
            // 裸 H.264:强制 byte-stream,任何时刻中断都不会损坏,可后续 remux。
            a.insert(a.end(), {"!", "video/x-h264,stream-format=byte-stream,alignment=au"});
        }

        a.insert(a.end(), {"!", "filesink", "location=" + path});
        return a;
    }

    pid_t       pid_  = -1;
    std::string path_;
    std::string iface_;
    std::string addr_ = "230.1.1.1";
    int         port_ = 1720;
};

#endif // UNITREE_VIDEO_RECORDER_HPP
