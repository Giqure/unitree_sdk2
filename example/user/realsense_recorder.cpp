#include "realsense_recorder.hpp"

#include <realdds/dds-device.h>
#include <realdds/dds-device-watcher.h>
#include <realdds/dds-participant.h>
#include <realdds/topics/dds-topic-names.h>
#include <realdds/topics/device-info-msg.h>
#include <rsutils/json.h>
#include <rsutils/json-config.h>
#include <rsutils/os/executable-name.h>
#include <rsutils/os/special-folder.h>

#include <chrono>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

RealsenseRecorder::RealsenseRecorder() = default;
RealsenseRecorder::~RealsenseRecorder() = default;

bool RealsenseRecorder::connect(int domainId, const std::string& serialNumber)
{
    auto watcher = initDDS(domainId);
    if (!watcher)
        return false;

    try
    {
        watcher->start();
        // 等待设备发现完成。
        std::this_thread::sleep_for(std::chrono::seconds(1));

        std::vector<std::shared_ptr<realdds::dds_device>> matches;
        watcher->foreach_device([&](const auto& device) {
            if (serialNumber.empty() || device->device_info().serial_number() == serialNumber)
                matches.push_back(device);
            return true;
        });

        if (matches.empty())
            throw std::runtime_error("未找到匹配设备");
        if (matches.size() > 1)
            throw std::runtime_error(serialNumber.empty() ? "发现多个设备，请指定序列号"
                                                          : "发现多个相同序列号的设备");

        auto& target = matches.front();
        auto targetSerial = target->device_info().serial_number();
        if (domainId == domainId_ && targetSerial == serialNumber_ && isConnected())
            return true;

        // 新设备就绪后再替换原连接。
        target->wait_until_ready();
        device_ = std::move(target);
        watcher_ = std::move(watcher);
        serialNumber_ = std::move(targetSerial);
        domainId_ = domainId;
        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[RealsenseRecorder] 连接设备 " << serialNumber << " 失败: " << e.what() << '\n';
        return false;
    }
}

void RealsenseRecorder::disconnect()
{
    device_.reset();
    watcher_.reset();
    serialNumber_.clear();
    domainId_ = -1;
}

bool RealsenseRecorder::isConnected() const
{
    return device_ && device_->is_online() && device_->is_ready();
}

bool RealsenseRecorder::start()
{
    RecordStatus status;
    return sendDDSControl(realdds::topics::control::record_start::id, status) && status.recording;
}

bool RealsenseRecorder::stop()
{
    RecordStatus status;
    return sendDDSControl(realdds::topics::control::record_stop::id, status) && !status.recording;
}

bool RealsenseRecorder::getStatus(RecordStatus& status)
{
    return sendDDSControl(realdds::topics::control::record_status::id, status);
}

std::unique_ptr<realdds::dds_device_watcher> RealsenseRecorder::initDDS(int domainId)
{
    if (domainId < 0 || domainId > 232)
    {
        std::cerr << "[RealsenseRecorder] DDS 域 ID 超出范围 [0, 232]: " << domainId << '\n';
        return nullptr;
    }

    try
    {
        // 与 rs-dds-record 使用相同的 DDS 配置，域 ID 由调用方指定。
        const auto path = rsutils::os::get_special_folder(rsutils::os::special_folder::app_data)
                        + "realsense-config.json";
        const auto config = rsutils::json_config::load_from_file(path);
        const auto context = rsutils::json_config::load_settings(config, "context", "config-file");
        auto settings = context.nested("dds").default_object();
        settings.erase("enabled");

        auto participant = std::make_shared<realdds::dds_participant>();
        participant->init(domainId, rsutils::os::executable_name(), settings);

        // Watcher 持有 Participant。设备发现由 connect() 启动。
        return std::make_unique<realdds::dds_device_watcher>(participant);
    }
    catch (const std::exception& e)
    {
        std::cerr << "[RealsenseRecorder] 初始化 DDS 失败: " << e.what() << '\n';
        return nullptr;
    }
}

bool RealsenseRecorder::sendDDSControl(const std::string& controlId, RecordStatus& status)
{
    namespace control = realdds::topics::control;
    namespace key = realdds::topics::reply::record_status::key;

    if (!device_)
    {
        std::cerr << "[RealsenseRecorder] 设备未连接，无法发送 " << controlId << '\n';
        return false;
    }

    try
    {
        const rsutils::json request = {{control::key::id, controlId}};
        rsutils::json reply;
        device_->send_control(request, &reply);
        std::cout << "[RealsenseRecorder] " << controlId
                  << " reply: " << reply.dump(4) << std::endl;

        // 远端只在录像中返回文件名。完整解析成功后再更新调用方的状态。
        RecordStatus result;
        result.recording = reply.at(key::recording).get<bool>();
        if (result.recording)
            result.filename = reply.at(key::filename).get<std::string>();
        status = std::move(result);
        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[RealsenseRecorder] " << controlId << " 失败: " << e.what() << '\n';
        return false;
    }
}
