#include "ICameraSource.h"
#include "V4l2CameraFix.h"

#include <opencv2/imgproc.hpp>
#include <chrono>
#include <iostream>
#include <sstream>

namespace precland {

namespace {
uint64_t nowUsec() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

std::string decodeFourcc(double fourccVal) {
    const unsigned int code = static_cast<unsigned int>(fourccVal);
    std::string out(4, ' ');
    for (int i = 0; i < 4; ++i) {
        const char ch = static_cast<char>((code >> (8 * i)) & 0xFF);
        out[static_cast<size_t>(i)] = (ch >= 32 && ch <= 126) ? ch : '?';
    }
    return out;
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

// =============================================================================
// WebcamCamera
// =============================================================================
WebcamCamera::WebcamCamera(int camIndex, int expectedWidth, int expectedHeight)
    : m_camIndex(camIndex),
      m_expectedWidth(expectedWidth),
      m_expectedHeight(expectedHeight) {}

WebcamCamera::~WebcamCamera() {
    if (m_cap.isOpened()) {
        m_cap.release();
    }
}

bool WebcamCamera::tryGrabValidFrame(cv::Mat &outFrame, int maxAttempts) {
    for (int i = 0; i < maxAttempts; ++i) {
        cv::Mat f;
        if (m_mjpgGuard.readCleanFrame(m_cap, f) && !f.empty()) {
            outFrame = f;
            return true;
        }
    }
    return false;
}

bool WebcamCamera::open(std::string *errOut) {
    if (m_opened) {
        return true;
    }
    if (m_expectedWidth <= 0 || m_expectedHeight <= 0) {
        if (errOut) {
            *errOut = "Độ phân giải mong đợi từ YAML calib không hợp lệ.";
        }
        return false;
    }

    // Áp dụng sớm V4L2 control chống tụt FPS động (tránh rách nửa dưới JPEG trên Arducam USB)
    V4l2StabilityResult stab = applyV4l2StabilityControls(m_camIndex);

    if (m_cap.open(m_camIndex, cv::CAP_V4L2)) {
        m_backendName = "V4L2";
    } else if (m_cap.open(m_camIndex, cv::CAP_ANY)) {
        m_backendName = "CAP_ANY";
    } else {
        if (errOut) {
            std::ostringstream oss;
            oss << "Không thể mở webcam index=" << m_camIndex
                << " (đã thử CAP_V4L2 và CAP_ANY). Kiểm tra /dev/video" << m_camIndex
                << " (nếu dùng WSL2 hãy gắn webcam qua usbipd).";
            *errOut = oss.str();
        }
        return false;
    }

    // Chủ động ép MJPG TRƯỚC width/height (tránh mặc định YUYV gây cắt frame / màn xanh trên WSL2 usbipd)
    // Khóa FPS=30 và dùng BUFFERSIZE=2 để tránh hụt buffer mà vẫn giữ độ trễ thấp.
    // Khi MJPG: đặt CAP_PROP_CONVERT_RGB=0 để MjpgFrameGuard lọc frame cụt / tụt DQT trước khi imdecode.
    auto applyFormat = [this](char a, char b, char c, char d, bool rawMjpg) {
        m_mjpgGuard.reset();
        m_cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc(a, b, c, d));
        m_cap.set(cv::CAP_PROP_FRAME_WIDTH, m_expectedWidth);
        m_cap.set(cv::CAP_PROP_FRAME_HEIGHT, m_expectedHeight);
        m_cap.set(cv::CAP_PROP_FPS, 30.0);
        m_cap.set(cv::CAP_PROP_BUFFERSIZE, 2);
        m_cap.set(cv::CAP_PROP_CONVERT_RGB, rawMjpg ? 0.0 : 1.0);
    };

    applyFormat('M', 'J', 'P', 'G', true);
    stab = applyV4l2StabilityControls(m_camIndex);
    // Cố gắng tắt auto-focus nếu driver V4L2 hỗ trợ
    m_autofocusDisabled = m_cap.set(cv::CAP_PROP_AUTOFOCUS, 0);

    cv::Mat warmup;
    bool gotFrame = tryGrabValidFrame(warmup, 8);

    // Fallback sang YUYV nếu camera không hỗ trợ MJPG ở độ phân giải mong đợi
    if (!gotFrame || warmup.cols != m_expectedWidth || warmup.rows != m_expectedHeight) {
        applyFormat('Y', 'U', 'Y', 'V', false);
        stab = applyV4l2StabilityControls(m_camIndex);
        gotFrame = tryGrabValidFrame(warmup, 8);
    }

    m_dynamicFpsDisabled = stab.dynamicFpsDisabled;
    if (isUvcNoDropEnabled()) {
        std::cerr << "[WARN] Kernel đang bật uvcvideo nodrop=1 (có thể đẩy frame lỗi/cắt nửa dưới lên OpenCV). "
                     "Khắc phục: echo 0 | sudo tee /sys/module/uvcvideo/parameters/nodrop"
                  << std::endl;
    }

    if (!gotFrame) {
        m_cap.release();
        if (errOut) {
            std::ostringstream oss;
            oss << "Đã mở webcam index=" << m_camIndex << " nhưng không đọc được frame nào.";
            *errOut = oss.str();
        }
        return false;
    }

    m_fourccName = decodeFourcc(m_cap.get(cv::CAP_PROP_FOURCC));
    m_fps = m_cap.get(cv::CAP_PROP_FPS);
    m_actualWidth = warmup.cols;
    m_actualHeight = warmup.rows;

    if (m_actualWidth != m_expectedWidth || m_actualHeight != m_expectedHeight) {
        m_cap.release();
        if (errOut) {
            std::ostringstream oss;
            oss << "TỪ CHỐI CHẠY: Độ phân giải webcam thực tế ("
                << m_actualWidth << "x" << m_actualHeight
                << ") KHÔNG khớp độ phân giải trong file YAML calib ("
                << m_expectedWidth << "x" << m_expectedHeight
                << "). Hãy hiệu chuẩn lại ở đúng độ phân giải hoặc đổi camera!";
            *errOut = oss.str();
        }
        return false;
    }

    m_initialFrame = warmup;
    m_hasInitialFrame = true;
    m_framesRead = 0;
    m_opened = true;
    return true;
}

bool WebcamCamera::grabFrame(cv::Mat &outBgr, uint64_t &outTimestampUsec) {
    if (!m_opened) {
        return false;
    }

    cv::Mat frame;
    if (m_hasInitialFrame) {
        frame = m_initialFrame;
        m_initialFrame.release();
        m_hasInitialFrame = false;
    } else if (!m_cap.isOpened() || !m_mjpgGuard.readCleanFrame(m_cap, frame) || frame.empty()) {
        return false;
    }

    if (frame.cols != m_expectedWidth || frame.rows != m_expectedHeight) {
        return false;
    }

    // KHÔNG gọi cv::flip() tại nguồn ảnh
    outBgr = frame;
    outTimestampUsec = nowUsec();
    ++m_framesRead;
    return true;
}

std::string WebcamCamera::sourceName() const {
    std::ostringstream oss;
    oss << "Webcam(index=" << m_camIndex
        << ", " << m_backendName
        << ", " << m_actualWidth << "x" << m_actualHeight
        << ", fourcc=" << m_fourccName
        << ", fps=" << m_fps
        << ", autofocus=" << (m_autofocusDisabled ? "OFF" : "AUTO/UNSUPPORTED")
        << ", dyn_fps=" << (m_dynamicFpsDisabled ? "OFF" : "AUTO/UNSUPPORTED")
        << ", mjpg_guard=" << (m_mjpgGuard.sawRawMjpg() ? "ON" : "OFF")
        << ")";
    return oss.str();
}

} // namespace precland
