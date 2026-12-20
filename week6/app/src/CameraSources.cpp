#include "ICameraSource.h"

#include <opencv2/imgproc.hpp>
#include <chrono>

namespace precland {

namespace {
uint64_t nowUsec() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}
} // namespace

// =============================================================================
// VideoFileCamera
// =============================================================================
VideoFileCamera::VideoFileCamera(std::string filePath)
    : m_filePath(std::move(filePath)) {}

bool VideoFileCamera::open(std::string *errOut) {
    if (!m_cap.open(m_filePath)) {
        if (errOut) {
            *errOut = "Không thể mở file video: " + m_filePath;
        }
        return false;
    }
    const double fps = m_cap.get(cv::CAP_PROP_FPS);
    m_fps = (fps > 1.0 && fps < 240.0) ? fps : 20.0;
    m_framesRead = 0;
    m_eof = false;
    return true;
}

bool VideoFileCamera::grabFrame(cv::Mat &outBgr, uint64_t &outTimestampUsec) {
    if (m_eof || !m_cap.isOpened()) {
        return false;
    }
    cv::Mat frame;
    if (!m_cap.read(frame) || frame.empty()) {
        m_eof = true;
        return false;
    }
    outBgr = frame;
    outTimestampUsec = static_cast<uint64_t>((m_framesRead * 1000000.0) / m_fps);
    ++m_framesRead;
    return true;
}

// =============================================================================
// GzTransportCamera
// =============================================================================
GzTransportCamera::GzTransportCamera(std::string topicName)
    : m_topicName(std::move(topicName)) {}

bool GzTransportCamera::open(std::string *errOut) {
    if (m_subscribed) {
        return true;
    }
    if (!m_node.Subscribe(m_topicName, &GzTransportCamera::onImage, this)) {
        if (errOut) {
            *errOut = "Không thể subscribe topic Gazebo: " + m_topicName;
        }
        return false;
    }
    m_subscribed = true;
    return true;
}

void GzTransportCamera::onImage(const gz::msgs::Image &msg) {
    if (msg.width() == 0 || msg.height() == 0 || msg.data().empty()) {
        return;
    }

    const int h = static_cast<int>(msg.height());
    const int w = static_cast<int>(msg.width());
    cv::Mat bgr;

    const auto fmt = msg.pixel_format_type();
    if (fmt == gz::msgs::PixelFormatType::RGB_INT8) {
        cv::Mat rgb(h, w, CV_8UC3, const_cast<char *>(msg.data().data()), msg.step());
        cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
    } else if (fmt == gz::msgs::PixelFormatType::BGR_INT8) {
        cv::Mat view(h, w, CV_8UC3, const_cast<char *>(msg.data().data()), msg.step());
        bgr = view.clone();
    } else if (fmt == gz::msgs::PixelFormatType::RGBA_INT8) {
        cv::Mat rgba(h, w, CV_8UC4, const_cast<char *>(msg.data().data()), msg.step());
        cv::cvtColor(rgba, bgr, cv::COLOR_RGBA2BGR);
    } else if (fmt == gz::msgs::PixelFormatType::L_INT8) {
        cv::Mat gray(h, w, CV_8UC1, const_cast<char *>(msg.data().data()), msg.step());
        cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
    } else {
        return;
    }

    uint64_t tsUsec = nowUsec();
    if (msg.has_header() && msg.header().has_stamp()) {
        const auto &st = msg.header().stamp();
        tsUsec = static_cast<uint64_t>(st.sec()) * 1000000ULL +
                 static_cast<uint64_t>(st.nsec()) / 1000ULL;
    }

    std::lock_guard<std::mutex> lock(m_mutex);
    m_latestBgr = std::move(bgr);
    m_latestTimestampUsec = tsUsec;
    ++m_latestSeq;
}

bool GzTransportCamera::grabFrame(cv::Mat &outBgr, uint64_t &outTimestampUsec) {
    std::lock_guard<std::mutex> lock(m_mutex);
    if (m_latestSeq == 0 || m_latestSeq == m_lastConsumedSeq || m_latestBgr.empty()) {
        return false;
    }
    outBgr = m_latestBgr.clone();
    outTimestampUsec = m_latestTimestampUsec;
    m_lastConsumedSeq = m_latestSeq;
    return true;
}

bool GzTransportCamera::hasReceivedAnyFrame() const {
    std::lock_guard<std::mutex> lock(m_mutex);
    return m_latestSeq > 0;
}

} // namespace precland
