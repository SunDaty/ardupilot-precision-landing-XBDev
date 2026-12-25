#pragma once

#include "V4l2CameraFix.h"

#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace precland {

// Giao diện trừu tượng cho mọi nguồn ảnh (Video mẫu, Gazebo Transport, Webcam thật)
// Giữ đúng chữ ký hàm kế thừa từ week6/app/include/ICameraSource.h
class ICameraSource {
public:
    virtual ~ICameraSource() = default;
    virtual bool open(std::string *errOut = nullptr) = 0;
    virtual bool grabFrame(cv::Mat &outBgr, uint64_t &outTimestampUsec) = 0;
    virtual bool hasReceivedAnyFrame() const = 0;
    virtual bool isEndOfStream() const { return false; }
    virtual std::string sourceName() const = 0;
};

// Nguồn 1: Đọc từ file video mẫu (.avi / .mp4)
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

// Nguồn 2: Đăng ký trực tiếp topic ảnh từ Gazebo Sim 8 qua gz-transport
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

// Nguồn 3: Webcam thật qua V4L2 (fallback CAP_ANY), khóa đúng độ phân giải YAML calib
class WebcamCamera : public ICameraSource {
public:
    WebcamCamera(int camIndex, int expectedWidth, int expectedHeight);
    ~WebcamCamera() override;

    bool open(std::string *errOut = nullptr) override;
    bool grabFrame(cv::Mat &outBgr, uint64_t &outTimestampUsec) override;
    bool hasReceivedAnyFrame() const override { return m_framesRead > 0; }
    std::string sourceName() const override;

    int actualWidth() const { return m_actualWidth; }
    int actualHeight() const { return m_actualHeight; }
    bool autofocusDisabled() const { return m_autofocusDisabled; }
    const std::string &fourccName() const { return m_fourccName; }

private:
    bool tryGrabValidFrame(cv::Mat &outFrame, int maxAttempts = 8);

    int m_camIndex = 0;
    int m_expectedWidth = 0;
    int m_expectedHeight = 0;
    int m_actualWidth = 0;
    int m_actualHeight = 0;
    std::string m_backendName = "NONE";
    std::string m_fourccName = "NONE";
    double m_fps = 0.0;
    bool m_autofocusDisabled = false;
    bool m_dynamicFpsDisabled = false;
    bool m_opened = false;

    cv::VideoCapture m_cap;
    MjpgFrameGuard m_mjpgGuard;
    cv::Mat m_initialFrame;
    bool m_hasInitialFrame = false;
    uint64_t m_framesRead = 0;
};

} // namespace precland
