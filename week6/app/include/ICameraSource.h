#pragma once

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace precland {

// Giao diện trừu tượng cho mọi nguồn ảnh (Video mẫu offline hoặc Gazebo Transport live)
class ICameraSource {
public:
    virtual ~ICameraSource() = default;
    virtual bool open(std::string *errOut = nullptr) = 0;
    virtual bool grabFrame(cv::Mat &outBgr, uint64_t &outTimestampUsec) = 0;
    virtual bool hasReceivedAnyFrame() const = 0;
    virtual bool isEndOfStream() const { return false; }
    virtual std::string sourceName() const = 0;
};

// Nguồn 1: Đọc từ file video mẫu (.avi / .mp4) phục vụ kiểm thử Tuần 6A
class VideoFileCamera : public ICameraSource {
public:
    explicit VideoFileCamera(std::string filePath);

    bool open(std::string *errOut = nullptr) override;
    bool grabFrame(cv::Mat &outBgr, uint64_t &outTimestampUsec) override;
    bool hasReceivedAnyFrame() const override { return m_framesRead > 0; }
    bool isEndOfStream() const override { return m_eof; }
    std::string sourceName() const override { return "VideoFile:" + m_filePath; }

private:
    std::string m_filePath;
    cv::VideoCapture m_cap;
    double m_fps = 20.0;
    uint64_t m_framesRead = 0;
    bool m_eof = false;
};

// Nguồn 2: Đăng ký trực tiếp topic ảnh từ Gazebo Sim 8 qua gz-transport (không nén, độ trễ ~0 ms)
class GzTransportCamera : public ICameraSource {
public:
    explicit GzTransportCamera(std::string topicName);
    ~GzTransportCamera() override = default;

    bool open(std::string *errOut = nullptr) override;
    bool grabFrame(cv::Mat &outBgr, uint64_t &outTimestampUsec) override;
    bool hasReceivedAnyFrame() const override;
    std::string sourceName() const override { return "GzTransport:" + m_topicName; }

private:
    void onImage(const gz::msgs::Image &msg);

    std::string m_topicName;
    gz::transport::Node m_node;
    mutable std::mutex m_mutex;
    cv::Mat m_latestBgr;
    uint64_t m_latestTimestampUsec = 0;
    uint64_t m_latestSeq = 0;
    uint64_t m_lastConsumedSeq = 0;
    bool m_subscribed = false;
};

} // namespace precland
