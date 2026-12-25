#pragma once

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cstdint>
#include <deque>
#include <fstream>
#include <string>

#ifdef __linux__
#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace precland {

struct V4l2StabilityResult {
    bool dynamicFpsDisabled = false;
    bool powerLine50HzSet = false;
};

// Áp dụng các V4L2 control ổn định khung hình cho camera USB (đặc biệt Arducam 0c45:6366 trên WSL2/usbipd):
//  - Tắt Exposure, Dynamic Framerate (V4L2_CID_EXPOSURE_AUTO_PRIORITY=0) để hạn chế tụt FPS động.
//  - Đặt chống nhấp nháy đèn 50 Hz (V4L2_CID_POWER_LINE_FREQUENCY_50HZ, best-effort).
inline V4l2StabilityResult applyV4l2StabilityControls(int camIndex) {
    V4l2StabilityResult res;
#ifdef __linux__
    const std::string devPath = "/dev/video" + std::to_string(camIndex);
    const int fd = ::open(devPath.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        return res;
    }

    struct v4l2_control ctrl {};
    ctrl.id = V4L2_CID_EXPOSURE_AUTO_PRIORITY;
    ctrl.value = 0;
    if (::ioctl(fd, VIDIOC_S_CTRL, &ctrl) == 0) {
        res.dynamicFpsDisabled = true;
    }

    ctrl.id = V4L2_CID_POWER_LINE_FREQUENCY;
    ctrl.value = V4L2_CID_POWER_LINE_FREQUENCY_50HZ;
    if (::ioctl(fd, VIDIOC_S_CTRL, &ctrl) == 0) {
        res.powerLine50HzSet = true;
    }

    ::close(fd);
#else
    (void)camIndex;
#endif
    return res;
}

// Kiểm tra xem driver kernel uvcvideo có đang bật nodrop=1 (đẩy thẳng frame hỏng qua OpenCV thay vì loại bỏ) không.
inline bool isUvcNoDropEnabled() {
    std::ifstream ifs("/sys/module/uvcvideo/parameters/nodrop");
    if (!ifs.is_open()) {
        return false;
    }
    char ch = '\0';
    if (!ifs.get(ch)) {
        return false;
    }
    return ch == '1' || ch == 'Y' || ch == 'y';
}

enum class MjpgCheckStatus {
    Ok,
    Truncated,
    SonixDqtPlunge
};

// Bộ lọc khung hình MJPEG thô (bật qua CAP_PROP_CONVERT_RGB=0 + cv::imdecode):
//  1) Loại bỏ frame JPEG cắt cụt (thiếu SOI FF D8 hoặc EOI FF D9) khi kernel bật uvcvideo nodrop=1.
//  2) Loại bỏ frame bị lỗi dao động bitrate đặc trưng của chip Sonix (Arducam 0c45:6366),
//     khi bảng lượng tử DQT[0] tụt đột ngột (ví dụ 8 -> 6 -> 6 -> 3) khiến nửa khung hình dưới
//     bị giải mã sai biên độ/tương phản đúng ranh giới khối 8x8.
class MjpgFrameGuard {
public:
    void reset() {
        m_recentDqt0.clear();
        m_droppedTruncated = 0;
        m_droppedDqtPlunge = 0;
        m_sawRawMjpg = false;
    }

    MjpgCheckStatus inspectRawMjpg(const uint8_t *data, size_t len, int *dqt0Out = nullptr) {
        if (dqt0Out) {
            *dqt0Out = -1;
        }
        // 1. Kiểm tra tính toàn vẹn JPEG (SOI ở đầu & EOI trong 64 byte cuối)
        if (!data || len < 128 || data[0] != 0xFF || data[1] != 0xD8) {
            ++m_droppedTruncated;
            return MjpgCheckStatus::Truncated;
        }
        const size_t tailStart = (len > 64) ? (len - 64) : 2;
        bool hasEoi = false;
        for (size_t i = tailStart; i + 1 < len; ++i) {
            if (data[i] == 0xFF && data[i + 1] == 0xD9) {
                hasEoi = true;
                break;
            }
        }
        if (!hasEoi) {
            ++m_droppedTruncated;
            return MjpgCheckStatus::Truncated;
        }

        // 2. Quét phần header tìm marker DQT (0xFF 0xDB) và đọc hệ số DQT[0]
        int dqt0 = -1;
        const size_t hdrLimit = std::min(len - 6, static_cast<size_t>(1024));
        for (size_t i = 2; i < hdrLimit; ++i) {
            if (data[i] == 0xFF && data[i + 1] == 0xDB) {
                dqt0 = static_cast<int>(data[i + 5]);
                break;
            }
        }
        if (dqt0Out) {
            *dqt0Out = dqt0;
        }

        // 3. Phát hiện cú sụt DQT đột ngột của bộ điều khiển bitrate MJPEG chip Sonix
        int recentMax = -1;
        for (int v : m_recentDqt0) {
            if (v > recentMax) {
                recentMax = v;
            }
        }
        const bool isPlunge = (dqt0 > 0 && dqt0 <= 4 && !m_recentDqt0.empty() && (recentMax - dqt0) >= 2);

        if (dqt0 > 0) {
            m_recentDqt0.push_back(dqt0);
            while (m_recentDqt0.size() > 6) {
                m_recentDqt0.pop_front();
            }
        }

        if (isPlunge) {
            ++m_droppedDqtPlunge;
            return MjpgCheckStatus::SonixDqtPlunge;
        }
        return MjpgCheckStatus::Ok;
    }

    bool readCleanFrame(cv::VideoCapture &cap, cv::Mat &outBgr, int maxRetries = 4) {
        for (int attempt = 0; attempt < maxRetries; ++attempt) {
            cv::Mat raw;
            if (!cap.read(raw) || raw.empty()) {
                return false;
            }
            if (raw.type() == CV_8UC1 && (raw.rows == 1 || raw.cols == 1)) {
                m_sawRawMjpg = true;
                cv::Mat contig = raw.isContinuous() ? raw : raw.clone();
                if (inspectRawMjpg(contig.data, contig.total()) != MjpgCheckStatus::Ok) {
                    continue;
                }
                cv::Mat decoded = cv::imdecode(contig, cv::IMREAD_COLOR);
                if (decoded.empty()) {
                    ++m_droppedTruncated;
                    continue;
                }
                outBgr = std::move(decoded);
                return true;
            }
            // Fallback khi backend đã tự giải mã sang BGR (hoặc YUYV)
            outBgr = std::move(raw);
            return true;
        }
        return false;
    }

    bool sawRawMjpg() const { return m_sawRawMjpg; }
    uint64_t droppedTruncated() const { return m_droppedTruncated; }
    uint64_t droppedDqtPlunge() const { return m_droppedDqtPlunge; }

private:
    std::deque<int> m_recentDqt0;
    uint64_t m_droppedTruncated = 0;
    uint64_t m_droppedDqtPlunge = 0;
    bool m_sawRawMjpg = false;
};

} // namespace precland
