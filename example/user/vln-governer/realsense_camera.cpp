#include "realsense_camera.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <utility>
#include <stdexcept>
#include <cstdio>
#include <iostream>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>

namespace
{
void check(int rc, const char *operation)
{
    if (rc < 0)
        throw std::system_error(errno, std::generic_category(), operation);
}

struct UdpSocket
{
    int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    UdpSocket() { check(fd, "socket"); }
    ~UdpSocket() { close(fd); }
    UdpSocket(const UdpSocket &) = delete;
    UdpSocket &operator=(const UdpSocket &) = delete;
};

// 只给本进程的 SPDP 发现报文补发一份单播。图像始终由 SDK 直接接收。
class DiscoveryRelay
{
    UdpSocket rx, tx;
    char localIp[INET_ADDRSTRLEN]{};
    std::atomic<bool> stopping{false};
    std::thread worker;

  public:
    const char *localAddress() const { return localIp; }

    DiscoveryRelay(in_addr peer, const std::string &name)
    {
        // Domain 1，远端 rs-dds-adapter 为 Participant 0。
        sockaddr_in target{AF_INET, htons(7660), peer, {}};
        check(connect(tx.fd, reinterpret_cast<sockaddr *>(&target), sizeof(target)), "connect UDP");
        sockaddr_in local{};
        socklen_t size = sizeof(local);
        check(getsockname(tx.fd, reinterpret_cast<sockaddr *>(&local), &size), "getsockname");
        if (!inet_ntop(AF_INET, &local.sin_addr, localIp, sizeof(localIp)))
            throw std::system_error(errno, std::generic_category(), "inet_ntop");

        // 通过到对端的路由选择组播接口，兼容有线和 Wi-Fi。
        const int yes = 1, no = 0;
        check(setsockopt(rx.fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes)), "SO_REUSEADDR");
        check(setsockopt(rx.fd, IPPROTO_IP, IP_MULTICAST_ALL, &no, sizeof(no)), "IP_MULTICAST_ALL");
        sockaddr_in group{AF_INET, htons(7650), {inet_addr("239.255.0.1")}, {}};
        check(bind(rx.fd, reinterpret_cast<sockaddr *>(&group), sizeof(group)), "bind discovery");
        const ip_mreq membership{group.sin_addr, local.sin_addr};
        check(setsockopt(rx.fd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &membership, sizeof(membership)),
              "IP_ADD_MEMBERSHIP");
        const timeval timeout{0, 200000};
        check(setsockopt(rx.fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)), "SO_RCVTIMEO");

        worker = std::thread([this, local, name] {
            const std::string_view participant(name.c_str(), name.size() + 1);
            char buffer[65536];
            while (!stopping)
            {
                sockaddr_in src{};
                socklen_t len = sizeof(src);
                const auto n =
                    recvfrom(rx.fd, buffer, sizeof(buffer), 0, reinterpret_cast<sockaddr *>(&src), &len);
                if (n < 0)
                {
                    if (errno == EAGAIN || errno == EINTR)
                        continue;
                    perror("[Realsense] DDS discovery recvfrom");
                    break;
                }
                const std::string_view packet(buffer, n);
                // 过滤其他主机和本机其他 DDS 程序，匹配 SPDP Writer EntityId。
                if (src.sin_addr.s_addr != local.sin_addr.s_addr || packet.substr(0, 4) != "RTPS" ||
                    packet.find(std::string_view("\x00\x01\x00\xc2", 4)) == packet.npos ||
                    packet.find(participant) == packet.npos)
                    continue;
                if (send(tx.fd, buffer, n, 0) < 0)
                    perror("[Realsense] DDS discovery send");
            }
        });
    }

    ~DiscoveryRelay()
    {
        stopping = true;
        worker.join();
    }
};

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
constexpr int captureFps = 6;

in_addr parseAddress(const std::string &peer)
{
    in_addr address{};
    if (inet_pton(AF_INET, peer.c_str(), &address) != 1 || (ntohl(address.s_addr) >> 24) == 0 ||
        (ntohl(address.s_addr) >> 24) >= 224)
        throw std::invalid_argument("Orin 单播 IPv4 地址无效: " + peer);
    return address;
}

// 在同步之前分别计数，缺少一路时仍能判断另一路是否正常。
class Stream
{
    rs2::sensor sensor;
    std::shared_ptr<std::atomic<unsigned>> count = std::make_shared<std::atomic<unsigned>>(0);

  public:
    Stream(const rs2::device &device, rs2_stream type, rs2_format format, rs2::syncer sync)
    {
        for (auto &candidate : device.query_sensors())
        {
            for (auto &profile : candidate.get_stream_profiles())
            {
                if (profile.stream_type() != type || profile.format() != format || profile.fps() != captureFps)
                    continue;
                const auto video = profile.as<rs2::video_stream_profile>();
                if (!video || video.width() != 640 || video.height() != 480)
                    continue;
                sensor = candidate;
                sensor.open(profile);
                try
                {
                    sensor.start([counter = count, sync](rs2::frame frame) {
                        ++*counter;
                        sync(std::move(frame));
                    });
                }
                catch (...)
                {
                    sensor.close();
                    throw;
                }
                return;
            }
        }
        throw std::runtime_error("Missing 640x480 @ " + std::to_string(captureFps) +
                                 " FPS profile: " + rs2_stream_to_string(type));
    }

    Stream(const Stream &) = delete;
    Stream &operator=(const Stream &) = delete;
    unsigned received() const { return count->load(); }

    ~Stream()
    {
        try
        {
            sensor.stop();
        }
        catch (const rs2::error &e)
        {
            std::cerr << "[Realsense] Stop: " << e.what() << std::endl;
        }
        try
        {
            sensor.close();
        }
        catch (const rs2::error &e)
        {
            std::cerr << "[Realsense] Close: " << e.what() << std::endl;
        }
    }
};

// 每次重连重建整个会话，旧帧和对齐状态不跨会话使用。
struct Session
{
    rs2::syncer sync{4};
    Stream depth, color;
    rs2::align alignToColor{RS2_STREAM_COLOR};

    explicit Session(const rs2::device &device)
        : depth(device, RS2_STREAM_DEPTH, RS2_FORMAT_Z16, sync),
          color(device, RS2_STREAM_COLOR, RS2_FORMAT_RGB8, sync)
    {
        std::cout << "[Realsense] DDS: " << device.get_info(RS2_CAMERA_INFO_NAME) << " | RGB8 + Z16 | 640x480 @ "
                  << captureFps << " FPS" << std::endl;
    }

    rs2::frameset waitForPair(const volatile std::sig_atomic_t &stopRequested)
    {
        // 从本次取帧开始计时，站立、推理和动作执行耗时不计入超时。
        const auto deadline = Clock::now() + 3s;
        const auto rgbStart = color.received(), depthStart = depth.received();
        {
            rs2::frameset stale;
            while (!stopRequested && Clock::now() < deadline && sync.poll_for_frames(&stale))
            {
            }
        }
        while (!stopRequested && Clock::now() < deadline)
        {
            rs2::frameset raw;
            if (sync.poll_for_frames(&raw) && raw.get_color_frame() && raw.get_depth_frame())
            {
                auto frames = alignToColor.process(raw);
                if (frames.get_color_frame() && frames.get_depth_frame())
                    return frames;
            }
            std::this_thread::sleep_for(10ms);
        }
        if (!stopRequested)
            std::cerr << "[Realsense] 3 秒内未获得 RGB-D 帧对，收到 RGB=" << color.received() - rgbStart
                      << " Depth=" << depth.received() - depthStart << std::endl;
        return {};
    }
};
} // namespace

struct RealSenseCamera::Impl
{
    const volatile std::sig_atomic_t &stopRequested;
    DiscoveryRelay relay;
    rs2::context context;
    std::unique_ptr<Session> session;

    Impl(const std::string &peer, const std::string &name, const volatile std::sig_atomic_t &stop)
        : stopRequested(stop), relay(parseAddress(peer), name),
          context(R"({"dds":{"enabled":true,"domain":1,"participant":")" + name + R"(","udp":{"whitelist":[")" +
                  relay.localAddress() + R"("]}},"device-mask":)" +
                  std::to_string(RS2_PRODUCT_LINE_SW_ONLY | RS2_PRODUCT_LINE_ANY) + "}")
    {
        std::cout << "[Realsense] DDS Domain 1 | 本地 " << relay.localAddress() << " | 组播 + 单播发现 " << peer
                  << ":7660" << std::endl;
    }
};

RealSenseCamera::RealSenseCamera(const std::string &orinIp, const volatile std::sig_atomic_t &stopRequested)
    : impl_(std::make_unique<Impl>(orinIp, "vln-governer-" + std::to_string(getpid()), stopRequested))
{
}

RealSenseCamera::~RealSenseCamera() = default;

rs2::frameset RealSenseCamera::waitForFreshFrames()
{
    auto &session = impl_->session;
    const auto &stopRequested = impl_->stopRequested;
    while (!stopRequested)
    {
        try
        {
            if (!session)
            {
                auto devices = impl_->context.query_devices();
                if (devices.size() == 0)
                    std::cerr << "[Realsense] 未发现 DDS 相机" << std::endl;
                else if (!stopRequested)
                    session = std::make_unique<Session>(devices[0]);
            }
            if (session)
            {
                auto frames = session->waitForPair(stopRequested);
                if (frames || stopRequested)
                    return frames;
            }
        }
        catch (const rs2::error &error)
        {
            std::cerr << "[Realsense] DDS 取流失败: " << error.what() << std::endl;
        }
        session.reset();
        if (stopRequested)
            break;
        std::cerr << "[Realsense] 1 秒后重试 DDS" << std::endl;
        const auto restart = Clock::now() + 1s;
        while (!stopRequested && Clock::now() < restart)
            std::this_thread::sleep_for(20ms);
    }
    return {};
}
