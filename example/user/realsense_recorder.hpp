#ifndef UNITREE_REALSENSE_RECORDER_HPP
#define UNITREE_REALSENSE_RECORDER_HPP

#include <memory>
#include <string>

namespace realdds
{
    class dds_device;
    class dds_device_watcher;
}

class RealsenseRecorder
{
public:
    struct RecordStatus
    {
        bool recording = false;
        std::string filename;
    };

    RealsenseRecorder();
    ~RealsenseRecorder();

    // 设备连接
    bool connect(int domainId, const std::string& serialNumber);
    void disconnect();
    bool isConnected() const;

    // 远端录像控制
    bool start();
    bool stop();
    bool getStatus(RecordStatus& status);

private:
    static std::unique_ptr<realdds::dds_device_watcher> initDDS(int domainId);
    bool sendDDSControl(const std::string& controlId, RecordStatus& status);

    int domainId_ = -1;
    std::string serialNumber_;

    std::shared_ptr<realdds::dds_device> device_;
    std::unique_ptr<realdds::dds_device_watcher> watcher_;
};

#endif
