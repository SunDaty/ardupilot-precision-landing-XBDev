#include "PrecLandController.h"
#include "YamlCalibrationLoader.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>

namespace precland {

namespace {
constexpr qint64 kVisionLogIntervalMs = 150; // ~6.7 Hz (nằm trong khoảng 5–10 Hz)
constexpr size_t kRollingWindowSize = 30;

void pushWindow(std::deque<double> &win, double val) {
    win.push_back(val);
    while (win.size() > kRollingWindowSize) {
        win.pop_front();
    }
}

double windowMean(const std::deque<double> &win) {
    if (win.empty()) return -1.0;
    double sum = 0.0;
    for (double v : win) sum += v;
    return sum / static_cast<double>(win.size());
}

double windowStd(const std::deque<double> &win) {
    if (win.size() < 2) return 0.0;
    const double mean = windowMean(win);
    double sumSq = 0.0;
    for (double v : win) {
        const double d = v - mean;
        sumSq += d * d;
    }
    return std::sqrt(sumSq / static_cast<double>(win.size()));
}

void drawSemiTransparentBar(cv::Mat &img, const cv::Rect &rect, double alpha = 0.68) {
    const cv::Rect clamped = rect & cv::Rect(0, 0, img.cols, img.rows);
    if (clamped.width <= 0 || clamped.height <= 0) {
        return;
    }
    cv::Mat roi = img(clamped);
    cv::Mat dark(roi.size(), roi.type(), cv::Scalar(16, 16, 16));
    cv::addWeighted(dark, alpha, roi, 1.0 - alpha, 0.0, roi);
}
} // namespace

PrecLandController::PrecLandController(const RunConfig &cfg, QObject *parent)
    : QObject(parent),
      m_cfg(cfg),
      m_mav(new MavlinkNode(this)),
      m_controlTimer(new QTimer(this)),
      m_logTimer(new QTimer(this)) {
    connect(m_mav, &MavlinkNode::autopilotConnected, this, &PrecLandController::onAutopilotConnected);
    connect(m_mav, &MavlinkNode::modeChanged, this, &PrecLandController::onModeChanged);
    connect(m_mav, &MavlinkNode::armedChanged, this, &PrecLandController::onArmedChanged);
    connect(m_mav, &MavlinkNode::commandAckReceived, this, &PrecLandController::onCommandAck);
    connect(m_mav, &MavlinkNode::statusTextReceived, this, &PrecLandController::onStatusText);
    connect(m_mav, &MavlinkNode::paramValueReceived, this, &PrecLandController::onParamValue);

    connect(m_controlTimer, &QTimer::timeout, this, &PrecLandController::onControlTick);
    connect(m_logTimer, &QTimer::timeout, this, &PrecLandController::onTelemetryLogTick);
}

PrecLandController::~PrecLandController() {
    if (m_state == State::VISION_ONLY_LOOP && !m_visionSummaryPrinted && m_totalFramesProcessed > 0) {
        printVisionOnlySummary();
    }
    if (m_videoWriter.isOpened()) {
        m_videoWriter.release();
        logLine("REC", QString("Đã lưu video tại: %1").arg(QString::fromStdString(m_videoOutPath)));
    }
    if (!m_cfg.headless) {
        cv::destroyAllWindows();
    }
    if (m_logFile.isOpen()) {
        m_logStream.flush();
        m_logFile.close();
    }
}

void PrecLandController::recordFrameIfEnabled(cv::Mat &frame) {
    if (!m_cfg.saveVideo || m_videoWriterFailed || frame.empty()) {
        return;
    }

    if (!m_videoWriter.isOpened()) {
        const QString logDir = "/home/nxd/INTERN_TERM/week7/logs";
        QDir().mkpath(logDir);
        const QString tag = m_cfg.visionOnly
                                ? "vision"
                                : ((m_cfg.controlMode == "webcam_mirror") ? "modeB" : "modeA");
        const QString stamp = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
        m_videoOutPath = QString("%1/record_%2_%3.avi").arg(logDir, tag, stamp).toStdString();

        const int fourcc = cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
        if (!m_videoWriter.open(m_videoOutPath, fourcc, 20.0, frame.size(), true)) {
            m_videoWriterFailed = true;
            logLine("WARN", QString("[REC] Không thể mở VideoWriter để ghi: %1")
                                .arg(QString::fromStdString(m_videoOutPath)));
            return;
        }
        logLine("REC", QString("Đang ghi video vào: %1").arg(QString::fromStdString(m_videoOutPath)));
    }

    // Vẽ chấm đỏ + chữ REC nhỏ ở góc trên bên phải
    const int labelX = std::max(10, frame.cols - 68);
    const int labelY = 20;
    cv::circle(frame, cv::Point(labelX, labelY - 4), 5, cv::Scalar(0, 0, 255), cv::FILLED);
    cv::putText(frame, "REC", cv::Point(labelX + 10, labelY),
                cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(0, 0, 255), 2);
    m_videoWriter.write(frame);
}

bool PrecLandController::start() {
    if (m_cfg.mode != "video" && m_cfg.mode != "gazebo" && m_cfg.mode != "webcam") {
        logLine("ERROR",
                QString("Nguồn ảnh không hợp lệ: %1 (chỉ hỗ trợ video | gazebo | webcam)").arg(m_cfg.mode));
        return false;
    }
    if (m_cfg.controlMode != "precland" && m_cfg.controlMode != "webcam_mirror") {
        logLine("ERROR",
                QString("Chế độ điều khiển không hợp lệ: %1 (chỉ hỗ trợ precland | webcam_mirror)")
                    .arg(m_cfg.controlMode));
        return false;
    }

    // Cấu hình Phương án A (YawAlignHelper) và Phương án B1 (WebcamMirrorController)
    YawAlignConfig yawCfg;
    yawCfg.toleranceDeg = m_cfg.yawToleranceDeg;
    m_yawAligner.configure(yawCfg);

    WebcamMirrorConfig mirrorCfg;
    mirrorCfg.xyScale = m_cfg.mirrorXyScale;
    mirrorCfg.zScale = m_cfg.mirrorZScale;
    mirrorCfg.refCamZ_m = m_cfg.mirrorRefCamZM;
    mirrorCfg.baseAltM = m_cfg.takeoffAltM;
    mirrorCfg.minAltM = m_cfg.mirrorMinAltM;
    mirrorCfg.maxAltM = m_cfg.mirrorMaxAltM;
    mirrorCfg.maxRadiusM = m_cfg.mirrorMaxRadiusM;
    m_mirrorController.configure(mirrorCfg);

    if (!m_cfg.logFilePath.isEmpty()) {
        QFileInfo fi(m_cfg.logFilePath);
        QDir().mkpath(fi.absolutePath());
        m_logFile.setFileName(m_cfg.logFilePath);
        if (m_logFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
            m_logStream.setDevice(&m_logFile);
        }
    }

    m_totalTimer.start();
    m_strictParamConfirmed = (m_cfg.plndStrictOverride < 0);

    logLine("INFO", "==========================================================================");
    logLine("INFO", QString(" WING DELIVERY VISION APP — CASE: %1 (source=%2, vision_only=%3, headless=%4)")
                        .arg(m_cfg.caseName)
                        .arg(m_cfg.mode)
                        .arg(m_cfg.visionOnly ? "true" : "false")
                        .arg(m_cfg.headless ? "true" : "false"));
    if (!m_cfg.visionOnly) {
        logLine("INFO",
                QString(" ControlMode=%1 | AlignYaw=%2 (tol=%3 deg) | StartNED=(%4, %5) m | Alt=%6 m | CutAlt=%7 m")
                    .arg(m_cfg.controlMode)
                    .arg(m_cfg.alignYaw ? "ON" : "OFF")
                    .arg(m_cfg.yawToleranceDeg, 0, 'f', 1)
                    .arg(m_cfg.startNorthM, 0, 'f', 2)
                    .arg(m_cfg.startEastM, 0, 'f', 2)
                    .arg(m_cfg.takeoffAltM, 0, 'f', 1)
                    .arg(m_cfg.cutTargetAltM, 0, 'f', 1));
        if (m_cfg.controlMode == "webcam_mirror") {
            logLine("INFO",
                    QString(" MirrorConfig: xyScale=%1 zScale=%2 refCamZ=%3m alt=[%4..%5]m maxR=%6m")
                        .arg(m_cfg.mirrorXyScale, 0, 'f', 2)
                        .arg(m_cfg.mirrorZScale, 0, 'f', 2)
                        .arg(m_cfg.mirrorRefCamZM, 0, 'f', 2)
                        .arg(m_cfg.mirrorMinAltM, 0, 'f', 1)
                        .arg(m_cfg.mirrorMaxAltM, 0, 'f', 1)
                        .arg(m_cfg.mirrorMaxRadiusM, 0, 'f', 1));
        }
    }
    logLine("INFO", "==========================================================================");

    std::string err;
    VisionConfig vcfg;
    bool loadedTagYaml = false;

    if (!m_cfg.calibYamlPath.isEmpty()) {
        if (m_cfg.hasVisionConfigOverride) {
            TagPoseEstimator baseEst;
            if (!baseEst.loadConfig(m_cfg.visionConfigPath.toStdString(), &err)) {
                logLine("ERROR", QString("Lỗi nạp vision config YAML: %1").arg(QString::fromStdString(err)));
                return false;
            }
            vcfg = baseEst.config();
            loadedTagYaml = true;
        } else {
            // Khởi tạo mặc định sạch cho chế độ dùng trực tiếp file calib webcam
            vcfg.dictionaryName = (m_cfg.mode == "webcam") ? "DICT_4X4_50" : "DICT_APRILTAG_36h11";
            vcfg.cornerRefinement = "auto";
            vcfg.mount = (m_cfg.mode == "webcam") ? CameraMount::FrontWebcam : CameraMount::Downward;
            vcfg.validTagId = (m_cfg.mode == "webcam") ? 10 : 0;
            vcfg.tagSizeM = (m_cfg.mode == "webcam") ? 0.12f : 0.40f;
            vcfg.camOffsetXFrdM = 0.0f;
            vcfg.camOffsetYFrdM = 0.0f;
            vcfg.camOffsetZFrdM = (m_cfg.mode == "webcam") ? 0.0f : 0.05f;
        }

        CameraCalibration calib;
        if (!YamlCalibrationLoader::load(m_cfg.calibYamlPath.toStdString(), calib, &err)) {
            logLine("ERROR", QString("Lỗi nạp file calib YAML (%1): %2")
                                 .arg(m_cfg.calibYamlPath)
                                 .arg(QString::fromStdString(err)));
            return false;
        }
        vcfg.imageWidth = calib.imageWidth;
        vcfg.imageHeight = calib.imageHeight;
        vcfg.cameraMatrix = calib.cameraMatrix;
        vcfg.distCoeffs = calib.distCoeffs;
        vcfg.reprojectionError = calib.reprojectionError;
    } else {
        TagPoseEstimator baseEst;
        if (!baseEst.loadConfig(m_cfg.visionConfigPath.toStdString(), &err)) {
            logLine("ERROR", QString("Lỗi nạp vision config YAML (%1): %2")
                                 .arg(m_cfg.visionConfigPath)
                                 .arg(QString::fromStdString(err)));
            return false;
        }
        vcfg = baseEst.config();
        loadedTagYaml = true;
    }

    // Áp dụng ghi đè từ CLI
    if (!m_cfg.mountOverride.isEmpty()) {
        if (!FrameTransformer::parseMount(m_cfg.mountOverride.toStdString(), vcfg.mount)) {
            logLine("ERROR", QString("Tham số --mount không hợp lệ: %1 (chỉ hỗ trợ downward | front_webcam)")
                                 .arg(m_cfg.mountOverride));
            return false;
        }
    } else if (!loadedTagYaml) {
        vcfg.mount = (m_cfg.mode == "webcam") ? CameraMount::FrontWebcam : CameraMount::Downward;
    }

    if (!m_cfg.dictOverride.isEmpty()) {
        vcfg.dictionaryName = m_cfg.dictOverride.toStdString();
    } else if (m_cfg.mode == "webcam" && !loadedTagYaml) {
        vcfg.dictionaryName = "DICT_4X4_50";
    }

    if (!m_cfg.refineOverride.isEmpty()) {
        vcfg.cornerRefinement = m_cfg.refineOverride.toStdString();
    }

    if (m_cfg.hasTargetIdOverride || m_cfg.hasMarkerSizeOverride || vcfg.validTags.empty()) {
        const int targetId = m_cfg.hasTargetIdOverride ? m_cfg.targetIdOverride : vcfg.validTagId;
        const float markerSizeM = m_cfg.hasMarkerSizeOverride ? m_cfg.markerSizeOverrideM : vcfg.tagSizeM;
        vcfg.validTagId = targetId;
        vcfg.tagSizeM = markerSizeM;
        vcfg.validTags = {ValidTagSpec{targetId, markerSizeM, 0.0f, 0.0f}};
    }

    if (!m_estimator.configure(vcfg, &err)) {
        logLine("ERROR", QString("Lỗi cấu hình TagPoseEstimator: %1").arg(QString::fromStdString(err)));
        return false;
    }

    const auto &activeCfg = m_estimator.config();
    QStringList tagDesc;
    for (const auto &spec : activeCfg.validTags) {
        tagDesc << QString("ID=%1(%2m)").arg(spec.id).arg(spec.sizeM, 0, 'f', 3);
    }
    logLine("VISION",
            QString("Config: res=%1x%2 | dict=%3 | refine=%4 | mount=%5 | valid_tags=[%6] | mirror_preview=%7")
                .arg(activeCfg.imageWidth)
                .arg(activeCfg.imageHeight)
                .arg(QString::fromStdString(activeCfg.dictionaryName))
                .arg(QString::fromStdString(m_estimator.activeRefinementName()))
                .arg(QString::fromStdString(FrameTransformer::mountName(activeCfg.mount)))
                .arg(tagDesc.join(", "))
                .arg(m_cfg.mirrorPreview ? "ON" : "OFF"));
    if (activeCfg.reprojectionError >= 0.0) {
        logLine("VISION",
                QString("Calib RMS Reprojection Error: %1 px%2")
                    .arg(activeCfg.reprojectionError, 0, 'f', 4)
                    .arg(activeCfg.reprojectionError >= 0.5 ? " [WARNING >= 0.5 px]" : ""));
    }

    if (m_cfg.mode == "video") {
        m_camera = std::make_unique<VideoFileCamera>(m_cfg.videoFilePath.toStdString());
    } else if (m_cfg.mode == "webcam") {
        m_camera = std::make_unique<WebcamCamera>(
            m_cfg.camIndex, activeCfg.imageWidth, activeCfg.imageHeight);
    } else {
        m_camera = std::make_unique<GzTransportCamera>(activeCfg.gzCameraTopic);
    }

    if (!m_camera->open(&err)) {
        logLine("ERROR", QString("Không thể mở nguồn ảnh: %1").arg(QString::fromStdString(err)));
        return false;
    }
    logLine("VISION", QString("Đã mở nguồn ảnh: %1").arg(QString::fromStdString(m_camera->sourceName())));

    // Ở chế độ Mirror (B1), mở thêm luồng camera bụng drone Gazebo để hiển thị cạnh nhau (hoặc ghi video khi --save)
    if (!m_cfg.visionOnly && m_cfg.controlMode == "webcam_mirror" && (!m_cfg.headless || m_cfg.saveVideo)) {
        std::string gzErr;
        m_gzPreviewCam = std::make_unique<GzTransportCamera>(activeCfg.gzCameraTopic);
        if (m_gzPreviewCam->open(&gzErr)) {
            logLine("VISION", QString("Đã đăng ký preview camera bụng drone Gazebo: %1")
                                  .arg(QString::fromStdString(activeCfg.gzCameraTopic)));
        } else {
            logLine("WARN", QString("Chưa subscribe được preview Gazebo (%1): %2")
                                .arg(QString::fromStdString(activeCfg.gzCameraTopic))
                                .arg(QString::fromStdString(gzErr)));
            m_gzPreviewCam.reset();
        }
    }

    if (m_cfg.visionOnly) {
        m_visionLogTimer.start();
        enterState(State::VISION_ONLY_LOOP);
        m_controlTimer->start(m_cfg.mode == "video" ? 25 : 33);
        return true;
    }

    if (m_cfg.mode == "video") {
        enterState(State::VIDEO_OFFLINE_LOOP);
        m_controlTimer->start(25);
        return true;
    }

    QString qerr;
    if (!m_mav->startListening(m_cfg.listenPort, &qerr)) {
        logLine("ERROR", QString("Không thể mở cổng UDP %1: %2").arg(m_cfg.listenPort).arg(qerr));
        return false;
    }
    logLine("INFO", QString("[UDP] Đang lắng nghe MAVLink 2 trên 0.0.0.0:%1").arg(m_cfg.listenPort));

    enterState(State::WAIT_HEARTBEAT);
    m_controlTimer->start(50); // 20 Hz
    m_logTimer->start(500);    // 2 Hz
    return true;
}

void PrecLandController::logLine(const QString &level, const QString &msg) {
    const QString ts = QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss.zzz");
    const QString line = QString("[%1] [%2] %3").arg(ts, level, msg);
    std::cout << line.toStdString() << std::endl;
    if (m_logFile.isOpen()) {
        m_logStream << line << "\n";
        m_logStream.flush();
    }
}

void PrecLandController::printVisionOnlySummary() {
    m_visionSummaryPrinted = true;
    logLine("RESULT", "==========================================================================");
    logLine("RESULT", QString(" TỔNG KẾT VISION-ONLY [%1] (source=%2, dict=%3, refine=%4)")
                          .arg(m_cfg.caseName)
                          .arg(m_cfg.mode)
                          .arg(QString::fromStdString(m_estimator.config().dictionaryName))
                          .arg(QString::fromStdString(m_estimator.activeRefinementName())));
    logLine("RESULT", QString(" Tổng số frame đã xử lý : %1").arg(m_totalFramesProcessed));
    logLine("RESULT", QString(" valid (tag hợp lệ)     : %1 (ID=%2)")
                          .arg(m_validTagFrames)
                          .arg(m_estimator.config().validTagId));
    logLine("RESULT", QString(" lost (mất/bỏ qua tag)  : %1").arg(m_missingTagFrames));
    logLine("RESULT", QString(" rejected_wrong_id      : %1").arg(m_rejectedWrongIdTotal));
    logLine("RESULT", "==========================================================================");
}

void PrecLandController::enterState(State next) {
    m_state = next;
    m_stageTimer.restart();
    m_lastCmdTx.invalidate();

    switch (next) {
    case State::VISION_ONLY_LOOP:
        logLine("STAGE", "[VISION-ONLY] Bắt đầu nhận diện + ước lượng tư thế 3D (KHÔNG kết nối UDP MAVLink). Nhấn Q/ESC hoặc Ctrl+C để thoát.");
        break;
    case State::VIDEO_OFFLINE_LOOP:
        logLine("STAGE", "[VIDEO] Bắt đầu kiểm thử nhận diện marker, lọc sai ID và solvePnP trên video mẫu...");
        break;
    case State::WEBCAM_MIRROR_LOOP:
        m_mirrorController.reset();
        m_lastMirrorSetpoint = m_mirrorController.lastSetpoint();
        m_visionLogTimer.start();
        logLine("STAGE", "[B1: WEBCAM_MIRROR] Điều khiển vị trí drone Gazebo theo tư thế 4-DoF camera so với marker! (H=HomeHover, Q/ESC=Thoát)");
        break;
    case State::WAIT_HEARTBEAT:
        logLine("STAGE", "[0] Đang chờ kết nối HEARTBEAT từ ArduCopter SITL...");
        break;
    case State::WAIT_EKF_AND_PARAMS:
        logLine("STAGE", "[1] Đang chờ GPS 3D Fix, EKF hội tụ, luồng ảnh Camera và tham số...");
        break;
    case State::SET_MODE_GUIDED:
        logLine("STAGE", "[2] Chuyển sang chế độ GUIDED...");
        break;
    case State::ARM_MOTORS:
        logLine("STAGE", "[3] Gửi lệnh ARM động cơ...");
        break;
    case State::TAKEOFF:
        m_takeoffCmdSent = false;
        logLine("STAGE", QString("[4] Cất cánh (TAKEOFF) lên độ cao %1 m...").arg(m_cfg.takeoffAltM, 0, 'f', 1));
        break;
    case State::FLY_TO_START_OFFSET:
        logLine("STAGE",
                QString("[5] Bay tiếp cận điểm lệch tâm trước khi hạ cánh: North=%1 m, East=%2 m, Alt=%3 m")
                    .arg(m_cfg.startNorthM, 0, 'f', 2)
                    .arg(m_cfg.startEastM, 0, 'f', 2)
                    .arg(m_cfg.takeoffAltM, 0, 'f', 1));
        break;
    case State::PRE_LAND_TARGET_LOCK:
        m_targetStreamEnabled = true;
        m_yawAligner.reset();
        m_preLandTargetYawRad = m_mav->telemetry().yawRad;
        m_yawAligned = false;
        m_yawAlignTimeoutLogged = false;
        logLine("STAGE", m_cfg.alignYaw
                             ? "[6] Khóa mục tiêu & căn hướng Yaw vòng kín (Phương án A) trước khi chuyển LAND..."
                             : "[6] Bắt đầu phát luồng LANDING_TARGET (MAV_FRAME_BODY_FRD) để EKF khóa mục tiêu...");
        break;
    case State::SET_MODE_LAND:
        logLine("STAGE", "[7] Chuyển sang chế độ LAND — bắt đầu quá trình Hạ cánh Chính xác!");
        break;
    case State::LAND_TRACKING:
        logLine("STAGE", "[8] Đang theo dõi quỹ đạo bám mục tiêu trong LAND mode...");
        break;
    case State::DONE:
        break;
    }
}

void PrecLandController::onAutopilotConnected(uint8_t sysId, uint8_t compId, const QString &addrPort) {
    logLine("INFO", QString("[HEARTBEAT] Đã kết nối Autopilot (sys=%1, comp=%2) tại %3")
                        .arg(sysId)
                        .arg(compId)
                        .arg(addrPort));
    m_mav->requestTelemetryStreams();
    if (m_cfg.plndStrictOverride >= 0) {
        m_mav->sendParamSet("PLND_STRICT", static_cast<float>(m_cfg.plndStrictOverride));
    }
}

void PrecLandController::onModeChanged(uint32_t oldMode, uint32_t newMode) {
    logLine("HEARTBEAT", QString("Đổi Flight Mode: %1 -> %2")
                             .arg(MavlinkNode::modeName(oldMode))
                             .arg(MavlinkNode::modeName(newMode)));
}

void PrecLandController::onArmedChanged(bool armed) {
    logLine("HEARTBEAT", QString("Trạng thái động cơ: %1").arg(armed ? "ARMED" : "DISARMED"));
}

void PrecLandController::onCommandAck(uint16_t command, uint8_t result) {
    if (command != MAV_CMD_SET_MESSAGE_INTERVAL) {
        logLine("ACK", QString("%1 -> %2")
                           .arg(MavlinkNode::commandName(command))
                           .arg(MavlinkNode::ackResultName(result)));
    }
}

void PrecLandController::onStatusText(uint8_t /*severity*/, const QString &text) {
    const bool isPlnd = text.contains("PrecLand", Qt::CaseInsensitive) ||
                        text.contains("Plnd", Qt::CaseInsensitive);
    logLine(isPlnd ? "PRECLAND" : "SITL", text);

    if (text.contains("PrecLand: Target Found", Qt::CaseInsensitive)) {
        m_sawTargetFound = true;
    }
    if (text.contains("PrecLand: Init Complete", Qt::CaseInsensitive)) {
        m_sawInitComplete = true;
    }
    if (text.contains("PrecLand: Target Lost", Qt::CaseInsensitive)) {
        m_sawTargetLost = true;
    }
    if (text.contains("PrecLand: Retrying", Qt::CaseInsensitive)) {
        m_sawRetrying = true;
    }
    if (text.contains("PrecLand: Retry Completed", Qt::CaseInsensitive)) {
        m_sawRetryCompleted = true;
    }
    if (text.contains("PrecLand: Failsafe Measures", Qt::CaseInsensitive)) {
        if (!m_sawFailsafeMeasures && m_targetCutTriggered) {
            m_sawFailsafeMeasures = true;
            m_failsafeTimer.start();
        }
    }
}

void PrecLandController::onParamValue(const QString &paramId, float value) {
    if (paramId == "PLND_STRICT") {
        logLine("PARAM", QString("SITL xác nhận PLND_STRICT = %1").arg(static_cast<int>(std::round(value))));
        if (m_cfg.plndStrictOverride >= 0 &&
            static_cast<int>(std::round(value)) == m_cfg.plndStrictOverride) {
            m_strictParamConfirmed = true;
        }
    }
}

void PrecLandController::processVisionOnlyTick() {
    if (!m_camera) {
        failAndExit("Camera chưa được khởi tạo!");
        return;
    }

    cv::Mat frame;
    uint64_t tsUsec = 0;
    if (!m_camera->grabFrame(frame, tsUsec)) {
        if (m_camera->isEndOfStream()) {
            m_controlTimer->stop();
            printVisionOnlySummary();
            QCoreApplication::exit(0);
        }
        return;
    }

    const bool needOverlay = (!m_cfg.headless) || m_cfg.saveVideo || (!m_cfg.saveSnapshotPath.isEmpty() && !m_snapshotSaved);
    TagDetectionResult det = m_estimator.estimate(frame, tsUsec, needOverlay, m_cfg.mirrorPreview);

    ++m_totalFramesProcessed;
    m_rejectedWrongIdTotal += det.rejectedWrongIdCount;

    const bool isValidPose = det.detected && det.targetFrd.valid;
    double tapeErrMm = 0.0;
    double tapeErrPct = 0.0;
    const bool hasTapeCheck = isValidPose && (m_cfg.refDistM > 0.0f);
    if (hasTapeCheck) {
        tapeErrMm = (static_cast<double>(det.targetFrd.distanceM) - static_cast<double>(m_cfg.refDistM)) * 1000.0;
        tapeErrPct = 100.0 * (static_cast<double>(det.targetFrd.distanceM) - static_cast<double>(m_cfg.refDistM)) /
                     static_cast<double>(m_cfg.refDistM);
    }

    if (isValidPose) {
        ++m_validTagFrames;
        m_lastTarget = det.targetFrd;
        if (det.reprojErrorPx >= 0.0) {
            pushWindow(m_recentReprojPx, det.reprojErrorPx);
        }
        pushWindow(m_recentDistM, static_cast<double>(det.targetFrd.distanceM));

        if (!m_cfg.saveSnapshotPath.isEmpty() && !m_snapshotSaved &&
            (det.rejectedWrongIdCount > 0 || m_validTagFrames >= 25)) {
            QFileInfo fi(m_cfg.saveSnapshotPath);
            QDir().mkpath(fi.absolutePath());
            if (cv::imwrite(m_cfg.saveSnapshotPath.toStdString(), det.debugImage)) {
                m_snapshotSaved = true;
                logLine("VISION", QString("Đã lưu ảnh debug overlay tại: %1").arg(m_cfg.saveSnapshotPath));
            }
        }
    } else {
        ++m_missingTagFrames;
        m_lastTarget.valid = false;
    }

    // In log ở tần suất 5–10 Hz (~6.7 Hz)
    if (!m_visionLogTimer.isValid() || m_visionLogTimer.elapsed() >= kVisionLogIntervalMs ||
        m_totalFramesProcessed == 1) {
        m_visionLogTimer.restart();
        if (isValidPose) {
            QString reprojStr = (det.reprojErrorPx >= 0.0)
                                    ? QString("reproj_px=%1").arg(det.reprojErrorPx, 0, 'f', 2)
                                    : QString("reproj_px=N/A");
            QString tapeStr;
            if (hasTapeCheck) {
                tapeStr = QString(" | tape_err=%1mm(%2%)")
                              .arg(tapeErrMm, 0, 'f', 1)
                              .arg(tapeErrPct, 0, 'f', 1);
            }
            QString rpyStr;
            if (det.orientationFrd.valid) {
                rpyStr = QString(" | RPY=(R=%1, P=%2, Y=%3) deg")
                             .arg(det.orientationFrd.rollDeg >= 0.0 ? "+" + QString::number(det.orientationFrd.rollDeg, 'f', 1)
                                                                    : QString::number(det.orientationFrd.rollDeg, 'f', 1))
                             .arg(det.orientationFrd.pitchDeg >= 0.0 ? "+" + QString::number(det.orientationFrd.pitchDeg, 'f', 1)
                                                                     : QString::number(det.orientationFrd.pitchDeg, 'f', 1))
                             .arg(det.orientationFrd.yawDeg >= 0.0 ? "+" + QString::number(det.orientationFrd.yawDeg, 'f', 1)
                                                                   : QString::number(det.orientationFrd.yawDeg, 'f', 1));
            }
            m_lastPoseLogLine =
                QString("STATUS=VALID | ID=%1 | valid=%2 lost=%3 rejected_wrong_id=%4 | %5 | "
                        "tvec=(%6, %7, %8) m | BODY_FRD=(Xf=%9, Yr=%10, Zd=%11, dist=%12) m%13%14")
                    .arg(det.validTagId)
                    .arg(m_validTagFrames)
                    .arg(m_missingTagFrames)
                    .arg(m_rejectedWrongIdTotal)
                    .arg(reprojStr)
                    .arg(det.poseCam.xCamM, 0, 'f', 3)
                    .arg(det.poseCam.yCamM, 0, 'f', 3)
                    .arg(det.poseCam.zCamM, 0, 'f', 3)
                    .arg(det.targetFrd.xFwdM, 0, 'f', 3)
                    .arg(det.targetFrd.yRightM, 0, 'f', 3)
                    .arg(det.targetFrd.zDownM, 0, 'f', 3)
                    .arg(det.targetFrd.distanceM, 0, 'f', 3)
                    .arg(rpyStr)
                    .arg(tapeStr);
            logLine("POSE", m_lastPoseLogLine);
        } else {
            // TUYỆT ĐỐI KHÔNG xuất (0, 0, 0) khi mất thẻ hoặc pose không hợp lệ
            m_lastPoseLogLine =
                QString("STATUS=LOST | valid=%1 lost=%2 rejected_wrong_id=%3 | pose=NONE")
                    .arg(m_validTagFrames)
                    .arg(m_missingTagFrames)
                    .arg(m_rejectedWrongIdTotal);
            logLine("POSE", m_lastPoseLogLine);
        }
    }

    if ((!m_cfg.headless || m_cfg.saveVideo) && !det.debugImage.empty()) {
        // Thanh log sai số & độ ổn định ở mép dưới cửa sổ
        const int barH = 48;
        const int barY = det.debugImage.rows - barH - 6;
        const int barW = std::max(220, det.debugImage.cols - 16);
        drawSemiTransparentBar(det.debugImage, cv::Rect(8, barY, barW, barH), 0.68);

        const double avgReproj = windowMean(m_recentReprojPx);
        const double jitterMm = windowStd(m_recentDistM) * 1000.0;
        char statLine[224];
        if (det.reprojErrorPx >= 0.0 && avgReproj >= 0.0) {
            std::snprintf(statLine, sizeof(statLine),
                          "valid=%d lost=%d wrong=%d | Reproj(cur/avg)=%.2f/%.2f px | Jitter(%zuf)=%.1f mm",
                          m_validTagFrames, m_missingTagFrames, m_rejectedWrongIdTotal,
                          det.reprojErrorPx, avgReproj, m_recentDistM.size(), jitterMm);
        } else if (avgReproj >= 0.0) {
            std::snprintf(statLine, sizeof(statLine),
                          "valid=%d lost=%d wrong=%d | Reproj(avg)=%.2f px | Jitter(%zuf)=%.1f mm",
                          m_validTagFrames, m_missingTagFrames, m_rejectedWrongIdTotal,
                          avgReproj, m_recentDistM.size(), jitterMm);
        } else {
            std::snprintf(statLine, sizeof(statLine),
                          "valid=%d lost=%d wrong=%d | Reproj=N/A | Jitter=N/A",
                          m_validTagFrames, m_missingTagFrames, m_rejectedWrongIdTotal);
        }
        cv::putText(det.debugImage, statLine, cv::Point(14, barY + 19),
                    cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(225, 225, 225), 1);

        if (hasTapeCheck) {
            const double absPct = std::fabs(tapeErrPct);
            const char *verdict = (absPct <= 3.0) ? "PASS<=3%" : ((absPct <= 5.0) ? "FAIR<=5%" : "HIGH>5%");
            const cv::Scalar color = (absPct <= 3.0)
                                         ? cv::Scalar(0, 255, 0)
                                         : ((absPct <= 5.0) ? cv::Scalar(0, 220, 255) : cv::Scalar(0, 100, 255));
            char tapeLine[224];
            std::snprintf(tapeLine, sizeof(tapeLine),
                          "TAPE CHECK (ref=%.3fm): Dist=%.3fm | Err=%+.1f mm (%+.1f%%) [%s]",
                          m_cfg.refDistM, det.targetFrd.distanceM, tapeErrMm, tapeErrPct, verdict);
            cv::putText(det.debugImage, tapeLine, cv::Point(14, barY + 39),
                        cv::FONT_HERSHEY_SIMPLEX, 0.40, color, 1);
        } else {
            std::string logPreview = "[POSE] " + m_lastPoseLogLine.toStdString();
            const size_t maxChars = static_cast<size_t>(std::max(40, (barW - 16) / 7));
            if (logPreview.size() > maxChars) {
                logPreview = logPreview.substr(0, maxChars - 3) + "...";
            }
            cv::putText(det.debugImage, logPreview, cv::Point(14, barY + 39),
                        cv::FONT_HERSHEY_SIMPLEX, 0.37, cv::Scalar(180, 230, 255), 1);
        }

        recordFrameIfEnabled(det.debugImage);

        if (!m_cfg.headless) {
            cv::imshow("Wing Delivery — Vision Pose Debug", det.debugImage);
            const int key = cv::waitKey(1) & 0xFF;
            if (key == 'q' || key == 'Q' || key == 27) {
                m_controlTimer->stop();
                printVisionOnlySummary();
                QCoreApplication::exit(0);
            }
        }
    }
}

void PrecLandController::processVisionFrame(bool allowSendMavlink) {
    if (!m_camera) {
        return;
    }

    cv::Mat frame;
    uint64_t tsUsec = 0;
    if (!m_camera->grabFrame(frame, tsUsec)) {
        return;
    }

    const bool needOverlay = (!m_cfg.headless) || m_cfg.saveVideo || (!m_cfg.saveSnapshotPath.isEmpty() && !m_snapshotSaved);
    TagDetectionResult det = m_estimator.estimate(frame, tsUsec, needOverlay, m_cfg.mirrorPreview);

    ++m_totalFramesProcessed;
    m_rejectedWrongIdTotal += det.rejectedWrongIdCount;

    if (det.detected && det.targetFrd.valid) {
        ++m_validTagFrames;
        m_lastTarget = det.targetFrd;
        if (m_cfg.alignYaw && m_state == State::PRE_LAND_TARGET_LOCK) {
            const auto ys = m_yawAligner.update(det, m_mav->telemetry().yawRad);
            if (ys.hasMeasurement) {
                m_preLandTargetYawRad = static_cast<float>(ys.targetDroneYawRad);
            }
            if (ys.aligned && !m_yawAligned) {
                m_yawAligned = true;
                logLine("YAW_ALIGN",
                        QString("Đã căn thẳng hướng Yaw! marker_yaw=%1 deg (tol=%2 deg)")
                            .arg(ys.filteredMarkerYawDeg, 0, 'f', 1)
                            .arg(m_cfg.yawToleranceDeg, 0, 'f', 1));
            }
        }
        if (det.validTagId != m_lastActiveTagId) {
            logLine("VISION", QString("Khóa tag hợp lệ: ID=%1 (Alt=%2 m, Dist=%3 m)")
                                  .arg(det.validTagId)
                                  .arg(-m_mav->telemetry().downM, 0, 'f', 2)
                                  .arg(det.targetFrd.distanceM, 0, 'f', 2));
            m_lastActiveTagId = det.validTagId;
        }
        if (allowSendMavlink) {
            m_mav->sendLandingTargetBodyFRD(det.targetFrd);
        }

        if (!m_cfg.saveSnapshotPath.isEmpty() && !m_snapshotSaved &&
            (det.rejectedWrongIdCount > 0 || m_validTagFrames >= 25)) {
            QFileInfo fi(m_cfg.saveSnapshotPath);
            QDir().mkpath(fi.absolutePath());
            if (cv::imwrite(m_cfg.saveSnapshotPath.toStdString(), det.debugImage)) {
                m_snapshotSaved = true;
                logLine("VISION", QString("Đã lưu ảnh debug overlay tại: %1 (rejected_wrong_id=%2)")
                                      .arg(m_cfg.saveSnapshotPath)
                                      .arg(det.rejectedWrongIdCount));
            }
        }
    } else {
        ++m_missingTagFrames;
        m_lastTarget.valid = false;
    }

    if ((!m_cfg.headless || m_cfg.saveVideo) && !det.debugImage.empty()) {
        recordFrameIfEnabled(det.debugImage);
        if (!m_cfg.headless) {
            cv::imshow("Wing Delivery — Precision Landing Debug", det.debugImage);
            cv::waitKey(1);
        }
    }
}

void PrecLandController::processWebcamMirrorTick() {
    if (!m_camera) {
        failAndExit("Camera chưa được khởi tạo!");
        return;
    }

    // Luôn lấy khung hình mới nhất từ camera bụng drone trong Gazebo
    if (m_gzPreviewCam) {
        cv::Mat gzRaw;
        uint64_t gzTs = 0;
        if (m_gzPreviewCam->grabFrame(gzRaw, gzTs) && !gzRaw.empty()) {
            m_lastGzPreviewBgr = std::move(gzRaw);
        }
    }

    cv::Mat frame;
    uint64_t tsUsec = 0;
    if (m_camera->grabFrame(frame, tsUsec)) {
        const bool needOverlay = (!m_cfg.headless) || m_cfg.saveVideo;
        TagDetectionResult det = m_estimator.estimate(frame, tsUsec, needOverlay, m_cfg.mirrorPreview);

        ++m_totalFramesProcessed;
        m_rejectedWrongIdTotal += det.rejectedWrongIdCount;
        if (det.detected && det.targetFrd.valid) {
            ++m_validTagFrames;
        } else {
            ++m_missingTagFrames;
        }

        m_lastMirrorSetpoint = m_mirrorController.update(det);

        if ((!m_cfg.headless || m_cfg.saveVideo) && !det.debugImage.empty()) {
            const int panelW = det.debugImage.cols;
            const int panelH = det.debugImage.rows;
            const int barH = 48;
            const int barY = panelH - barH - 6;
            const int barW = std::max(220, panelW - 16);
            drawSemiTransparentBar(det.debugImage, cv::Rect(8, barY, barW, barH), 0.70);

            const auto &sp = m_lastMirrorSetpoint;
            const auto &cm = sp.camInMarker;
            const auto &tel = m_mav->telemetry();
            char l1[224];
            char l2[224];
            if (!sp.holdingLastPose && cm.valid) {
                std::snprintf(l1, sizeof(l1),
                              "MIRROR TRACK | CAM_IN_MARK: N=%+.2f E=%+.2f Z=%.2f Yaw=%+.1fd",
                              cm.xNorthM, cm.yEastM, cm.zHeightM, cm.yawDeg);
            } else {
                std::snprintf(l1, sizeof(l1),
                              "MIRROR HOLD_LAST (lost/high-reproj) | valid=%d lost=%d",
                              m_validTagFrames, m_missingTagFrames);
            }
            std::snprintf(l2, sizeof(l2),
                          "GAZEBO CMD: N=%+.2f E=%+.2f Alt=%.2fm Yaw=%+.1fd | H=Home Q=Quit",
                          sp.northM, sp.eastM, -sp.downM, sp.yawRad * 57.2957795f);
            cv::putText(det.debugImage, l1, cv::Point(14, barY + 19), cv::FONT_HERSHEY_SIMPLEX, 0.40,
                        sp.holdingLastPose ? cv::Scalar(0, 180, 255) : cv::Scalar(0, 255, 0), 1);
            cv::putText(det.debugImage, l2, cv::Point(14, barY + 39), cv::FONT_HERSHEY_SIMPLEX, 0.40,
                        cv::Scalar(255, 235, 160), 1);

            // Khung bên phải: camera bụng drone Gazebo nhìn xuống mặt đất
            cv::Mat rightPanel;
            if (!m_lastGzPreviewBgr.empty()) {
                cv::resize(m_lastGzPreviewBgr, rightPanel, cv::Size(panelW, panelH), 0.0, 0.0, cv::INTER_AREA);
            } else {
                rightPanel = cv::Mat(panelH, panelW, CV_8UC3, cv::Scalar(28, 28, 32));
                const std::string waitText = "Waiting for Gazebo /downward_camera/image...";
                int baseline = 0;
                const cv::Size txtSz = cv::getTextSize(waitText, cv::FONT_HERSHEY_SIMPLEX, 0.55, 1, &baseline);
                cv::putText(rightPanel, waitText,
                            cv::Point((panelW - txtSz.width) / 2, (panelH + txtSz.height) / 2),
                            cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(180, 200, 220), 1);
            }

            // Chữ thập tâm ảnh camera bụng drone
            const int rcx = panelW / 2;
            const int rcy = panelH / 2;
            cv::line(rightPanel, cv::Point(rcx - 14, rcy), cv::Point(rcx + 14, rcy), cv::Scalar(0, 255, 255), 1);
            cv::line(rightPanel, cv::Point(rcx, rcy - 14), cv::Point(rcx, rcy + 14), cv::Scalar(0, 255, 255), 1);

            // HUD trạng thái drone trên khung phải
            drawSemiTransparentBar(rightPanel, cv::Rect(8, 8, std::max(220, panelW - 16), 68), 0.70);
            char r1[192];
            char r2[192];
            char r3[192];
            std::snprintf(r1, sizeof(r1), "GAZEBO DRONE DOWNWARD CAM (%s)",
                          m_estimator.config().gzCameraTopic.c_str());
            std::snprintf(r2, sizeof(r2), "DRONE: N=%+.2fm  E=%+.2fm  Alt=%.2fm  Yaw=%+.1fd",
                          tel.northM, tel.eastM, -tel.downM, tel.yawRad * 57.2957795f);
            std::snprintf(r3, sizeof(r3), "MODE=%s | %s | CMD=(N%+.2f E%+.2f Alt%.2f)",
                          MavlinkNode::modeName(tel.customMode).toStdString().c_str(),
                          sp.holdingLastPose ? "HOLD_LAST" : "TRACK",
                          sp.northM, sp.eastM, -sp.downM);
            cv::putText(rightPanel, r1, cv::Point(14, 27), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(220, 220, 220), 1);
            cv::putText(rightPanel, r2, cv::Point(14, 48), cv::FONT_HERSHEY_SIMPLEX, 0.42, cv::Scalar(180, 255, 180), 1);
            cv::putText(rightPanel, r3, cv::Point(14, 69), cv::FONT_HERSHEY_SIMPLEX, 0.41,
                        sp.holdingLastPose ? cv::Scalar(0, 180, 255) : cv::Scalar(0, 255, 0), 1);

            // Ghép 2 khung hình cạnh nhau trong 1 cửa sổ duy nhất
            const int sepW = 2;
            cv::Mat combined(panelH, panelW * 2 + sepW, CV_8UC3, cv::Scalar(200, 200, 200));
            det.debugImage.copyTo(combined(cv::Rect(0, 0, panelW, panelH)));
            rightPanel.copyTo(combined(cv::Rect(panelW + sepW, 0, panelW, panelH)));

            recordFrameIfEnabled(combined);

            if (!m_cfg.headless) {
                cv::imshow("Week 7 — Webcam ArUco (Left) | Gazebo Drone Downward Cam (Right)", combined);
                const int key = cv::waitKey(1) & 0xFF;
                if (key == 'h' || key == 'H') {
                    m_mirrorController.setHomeHover();
                    m_lastMirrorSetpoint = m_mirrorController.lastSetpoint();
                    logLine("MIRROR", "Đã nhấn H: đưa setpoint về Home Hover (0, 0, baseAlt, 0).");
                } else if (key == 'q' || key == 'Q' || key == 27) {
                    logLine("INFO", "Người dùng thoát chế độ WEBCAM_MIRROR.");
                    m_controlTimer->stop();
                    QCoreApplication::exit(0);
                    return;
                }
            }
        }
    }

    // Luôn phát setpoint ở 20 Hz để giữ GUIDED ổn định (dù có mất thẻ tạm thời)
    if (m_lastMirrorSetpoint.valid) {
        m_mav->sendPositionSetpointLocalNed(
            m_lastMirrorSetpoint.northM,
            m_lastMirrorSetpoint.eastM,
            m_lastMirrorSetpoint.downM,
            m_lastMirrorSetpoint.yawRad);
    }

    if (!m_visionLogTimer.isValid() || m_visionLogTimer.elapsed() >= kVisionLogIntervalMs) {
        m_visionLogTimer.restart();
        const auto &sp = m_lastMirrorSetpoint;
        const auto &cm = sp.camInMarker;
        const auto &tel = m_mav->telemetry();
        logLine("MIRROR",
                QString("STATE=%1 | CAM_IN_MARK=(N=%2, E=%3, Z=%4, Y=%5d) | "
                        "CMD=(N=%6, E=%7, Alt=%8, Y=%9d) | DRONE=(N=%10, E=%11, Alt=%12, Y=%13d)")
                    .arg(sp.holdingLastPose ? "HOLD_LAST" : "TRACK")
                    .arg(cm.xNorthM, 0, 'f', 2)
                    .arg(cm.yEastM, 0, 'f', 2)
                    .arg(cm.zHeightM, 0, 'f', 2)
                    .arg(cm.yawDeg, 0, 'f', 1)
                    .arg(sp.northM, 0, 'f', 2)
                    .arg(sp.eastM, 0, 'f', 2)
                    .arg(-sp.downM, 0, 'f', 2)
                    .arg(sp.yawRad * 57.2957795f, 0, 'f', 1)
                    .arg(tel.northM, 0, 'f', 2)
                    .arg(tel.eastM, 0, 'f', 2)
                    .arg(-tel.downM, 0, 'f', 2)
                    .arg(tel.yawRad * 57.2957795f, 0, 'f', 1));
    }
}

void PrecLandController::onControlTick() {
    if (m_state == State::VISION_ONLY_LOOP) {
        processVisionOnlyTick();
        return;
    }

    if (m_state == State::VIDEO_OFFLINE_LOOP) {
        if (!m_camera) {
            failAndExit("Camera chưa được khởi tạo!");
            return;
        }
        cv::Mat frame;
        uint64_t tsUsec = 0;
        if (!m_camera->grabFrame(frame, tsUsec)) {
            if (m_camera->isEndOfStream()) {
                logLine("RESULT", "==========================================================================");
                logLine("RESULT", QString(" HOÀN THÀNH KIỂM THỬ VIDEO MẪU [%1]").arg(m_cfg.caseName));
                logLine("RESULT", QString(" Tổng số frame đã xử lý : %1").arg(m_totalFramesProcessed));
                logLine("RESULT", QString(" Frame có tag hợp lệ    : %1 (ID=%2)")
                                      .arg(m_validTagFrames)
                                      .arg(m_estimator.config().validTagId));
                logLine("RESULT", QString(" Frame mất/bỏ qua tag   : %1").arg(m_missingTagFrames));
                logLine("RESULT", QString(" Tổng lần loại tag sai  : %1 (ID != %2)")
                                      .arg(m_rejectedWrongIdTotal)
                                      .arg(m_estimator.config().validTagId));
                logLine("RESULT", "==========================================================================");
                m_controlTimer->stop();
                QCoreApplication::exit(m_validTagFrames > 0 ? 0 : 1);
            }
            return;
        }

        const bool needOverlay = (!m_cfg.headless) || (!m_cfg.saveSnapshotPath.isEmpty() && !m_snapshotSaved);
        const TagDetectionResult det = m_estimator.estimate(frame, tsUsec, needOverlay, m_cfg.mirrorPreview);
        ++m_totalFramesProcessed;
        m_rejectedWrongIdTotal += det.rejectedWrongIdCount;

        if (det.detected && det.targetFrd.valid) {
            ++m_validTagFrames;
            if (!m_cfg.saveSnapshotPath.isEmpty() && !m_snapshotSaved && det.rejectedWrongIdCount > 0) {
                QFileInfo fi(m_cfg.saveSnapshotPath);
                QDir().mkpath(fi.absolutePath());
                if (cv::imwrite(m_cfg.saveSnapshotPath.toStdString(), det.debugImage)) {
                    m_snapshotSaved = true;
                    logLine("VISION", QString("Đã lưu ảnh minh họa lọc tag tại: %1").arg(m_cfg.saveSnapshotPath));
                }
            }
        } else {
            ++m_missingTagFrames;
        }

        if (m_totalFramesProcessed == 1 || m_totalFramesProcessed == 30 ||
            m_totalFramesProcessed == 65 || m_totalFramesProcessed == 110 ||
            m_totalFramesProcessed == 145) {
            if (det.detected) {
                logLine("VIDEO",
                        QString("Frame #%1: VALID ID=%2 | IgnoredWrongID=%3 | CAM=(%4, %5, %6) | BODY_FRD=(Xf=%7, Yr=%8, Zd=%9 m)")
                            .arg(m_totalFramesProcessed)
                            .arg(det.validTagId)
                            .arg(det.rejectedWrongIdCount)
                            .arg(det.poseCam.xCamM, 0, 'f', 2)
                            .arg(det.poseCam.yCamM, 0, 'f', 2)
                            .arg(det.poseCam.zCamM, 0, 'f', 2)
                            .arg(det.targetFrd.xFwdM, 0, 'f', 2)
                            .arg(det.targetFrd.yRightM, 0, 'f', 2)
                            .arg(det.targetFrd.zDownM, 0, 'f', 2));
            } else {
                logLine("VIDEO",
                        QString("Frame #%1: NO VALID TAG (IgnoredWrongID=%2) -> BỎ QUA, không gửi LANDING_TARGET")
                            .arg(m_totalFramesProcessed)
                            .arg(det.rejectedWrongIdCount));
            }
        }

        if (!m_cfg.headless && !det.debugImage.empty()) {
            cv::imshow("Wing Delivery — Video Test", det.debugImage);
            cv::waitKey(1);
        }
        return;
    }

    const VehicleTelemetry &tel = m_mav->telemetry();

    if (tel.hasAutopilot && m_mav->secondsSinceLastHeartbeat() > m_cfg.heartbeatTimeoutSec) {
        failAndExit(QString("Mất HEARTBEAT từ SITL quá %1 s!")
                        .arg(m_mav->secondsSinceLastHeartbeat(), 0, 'f', 2));
        return;
    }

    const double stageSec = m_stageTimer.elapsed() / 1000.0;
    if (m_state != State::DONE && m_state != State::WEBCAM_MIRROR_LOOP && stageSec > m_cfg.stageTimeoutSec) {
        failAndExit(QString("Quá thời gian chờ (%1 s) tại trạng thái %2")
                        .arg(m_cfg.stageTimeoutSec, 0, 'f', 1)
                        .arg(static_cast<int>(m_state)));
        return;
    }

    if (m_state == State::WEBCAM_MIRROR_LOOP) {
        processWebcamMirrorTick();
        return;
    }

    if (m_targetStreamEnabled && !m_targetCutTriggered) {
        processVisionFrame(true);
    }

    switch (m_state) {
    case State::WAIT_HEARTBEAT:
        if (tel.hasAutopilot) {
            enterState(State::WAIT_EKF_AND_PARAMS);
        }
        break;

    case State::WAIT_EKF_AND_PARAMS: {
        if (!m_strictParamConfirmed && (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 1000)) {
            m_mav->sendParamSet("PLND_STRICT", static_cast<float>(m_cfg.plndStrictOverride));
            m_lastCmdTx.restart();
        }
        if (m_camera && m_cfg.mode == "webcam" && !m_camera->hasReceivedAnyFrame()) {
            processVisionFrame(false);
        }
        const bool camReady = (m_camera && m_camera->hasReceivedAnyFrame());
        if (tel.gpsFixType >= 3 && tel.ekfHorizAbs && tel.hasLocalPos && tel.hasAttitude &&
            m_strictParamConfirmed && camReady) {
            logLine("INFO", QString("EKF, GPS & Camera sẵn sàng (fix=%1, sats=%2, rf=%3 m)")
                                .arg(tel.gpsFixType)
                                .arg(tel.gpsSatellites)
                                .arg(tel.rangefinderM, 0, 'f', 2));
            enterState(State::SET_MODE_GUIDED);
        }
        break;
    }

    case State::SET_MODE_GUIDED:
        if (tel.customMode == kModeGuided) {
            enterState(State::ARM_MOTORS);
            break;
        }
        if (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 1500) {
            m_mav->sendSetMode(kModeGuided);
            m_lastCmdTx.restart();
        }
        break;

    case State::ARM_MOTORS:
        if (tel.isArmed) {
            enterState(State::TAKEOFF);
            break;
        }
        if (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 2000) {
            m_mav->sendArm(true);
            m_lastCmdTx.restart();
        }
        break;

    case State::TAKEOFF: {
        if (!m_takeoffCmdSent) {
            m_mav->sendTakeoff(m_cfg.takeoffAltM);
            m_takeoffCmdSent = true;
        }
        const float alt = -tel.downM;
        if (alt >= m_cfg.takeoffAltM - 0.5f) {
            logLine("INFO", QString("Đã đạt độ cao cất cánh: Alt = %1 m").arg(alt, 0, 'f', 2));
            if (m_cfg.controlMode == "webcam_mirror") {
                enterState(State::WEBCAM_MIRROR_LOOP);
            } else {
                enterState(State::FLY_TO_START_OFFSET);
            }
        }
        break;
    }

    case State::FLY_TO_START_OFFSET: {
        const float targetDown = -std::abs(m_cfg.takeoffAltM);
        if (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 400) {
            m_mav->sendPositionSetpointLocalNed(m_cfg.startNorthM, m_cfg.startEastM, targetDown);
            m_lastCmdTx.restart();
        }
        const float errN = m_cfg.startNorthM - tel.northM;
        const float errE = m_cfg.startEastM - tel.eastM;
        const float errD = targetDown - tel.downM;
        const float dist3d = std::sqrt(errN * errN + errE * errE + errD * errD);
        const float speedXy = std::hypot(tel.vnMps, tel.veMps);

        if (dist3d <= 0.40f && speedXy <= 0.30f) {
            logLine("INFO",
                    QString("Đã ổn định tại vị trí lệch tâm: Pos=(N=%1, E=%2, Alt=%3 m), Yaw=%4 deg")
                        .arg(tel.northM, 0, 'f', 2)
                        .arg(tel.eastM, 0, 'f', 2)
                        .arg(-tel.downM, 0, 'f', 2)
                        .arg(tel.yawRad * 180.0f / static_cast<float>(M_PI), 0, 'f', 1));
            enterState(State::PRE_LAND_TARGET_LOCK);
        }
        break;
    }

    case State::PRE_LAND_TARGET_LOCK: {
        const float cmdYaw = m_cfg.alignYaw ? m_preLandTargetYawRad : 0.0f;
        if (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 300) {
            m_mav->sendPositionSetpointLocalNed(m_cfg.startNorthM, m_cfg.startEastM, -std::abs(m_cfg.takeoffAltM), cmdYaw);
            m_lastCmdTx.restart();
        }
        const bool lockReady = (m_sawInitComplete || stageSec >= 5.0);
        const bool yawTimedOut = (stageSec >= m_cfg.yawAlignTimeoutSec);
        if (m_cfg.alignYaw && !m_yawAligned && yawTimedOut && !m_yawAlignTimeoutLogged) {
            m_yawAlignTimeoutLogged = true;
            logLine("YAW_ALIGN", QString("Hết thời gian căn Yaw (%1 s), chuyển tiếp sang LAND với góc hiện tại.")
                                     .arg(m_cfg.yawAlignTimeoutSec, 0, 'f', 1));
        }
        const bool yawReady = (!m_cfg.alignYaw) || m_yawAligned || yawTimedOut;

        if (lockReady && yawReady) {
            if (!m_capturedInitialTarget && m_lastTarget.valid) {
                m_capturedInitialTarget = true;
                m_initialOffsetTarget = m_lastTarget;
                logLine("BODY_FRD",
                        QString("Vector mục tiêu chuẩn hóa lúc bắt đầu LAND (hệ BODY_FRD): "
                                "X_Fwd=%1 m, Y_Right=%2 m, Z_Down=%3 m, distance=%4 m (position_valid=1)")
                            .arg(m_initialOffsetTarget.xFwdM, 0, 'f', 2)
                            .arg(m_initialOffsetTarget.yRightM, 0, 'f', 2)
                            .arg(m_initialOffsetTarget.zDownM, 0, 'f', 2)
                            .arg(m_initialOffsetTarget.distanceM, 0, 'f', 2));
            }
            enterState(State::SET_MODE_LAND);
        }
        break;
    }

    case State::SET_MODE_LAND:
        if (tel.customMode == kModeLand) {
            enterState(State::LAND_TRACKING);
            break;
        }
        if (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 1500) {
            m_mav->sendSetMode(kModeLand);
            m_lastCmdTx.restart();
        }
        break;

    case State::LAND_TRACKING: {
        const float alt = -tel.downM;

        if (m_cfg.cutTargetAltM > 0.0f && !m_targetCutTriggered && alt <= m_cfg.cutTargetAltM) {
            m_targetCutTriggered = true;
            m_targetStreamEnabled = false;
            m_altAtCutM = alt;
            m_minAltAfterCutBeforeRetryM = alt;
            m_maxAltDuringRetryM = alt;
            logLine("CUT_TARGET",
                    QString(">>> ĐÃ NGẮT HOÀN TOÀN LUỒNG LANDING_TARGET (GIẢ LẬP MẤT TAG) TẠI Alt = %1 m! <<<")
                        .arg(alt, 0, 'f', 2));
        }

        if (m_targetCutTriggered) {
            if (!m_sawRetrying && alt < m_minAltAfterCutBeforeRetryM) {
                m_minAltAfterCutBeforeRetryM = alt;
            }
            if (m_sawRetrying && alt > m_maxAltDuringRetryM) {
                m_maxAltDuringRetryM = alt;
            }
        }

        if (!tel.isArmed && alt <= 0.5f) {
            finishSuccess("LANDED_DISARMED");
            return;
        }

        if (m_targetCutTriggered && m_sawFailsafeMeasures &&
            m_failsafeTimer.isValid() && m_failsafeTimer.elapsed() >= 11000) {
            if (tel.isArmed && alt >= 1.5f && std::abs(tel.vdMps) <= 0.20f) {
                logLine("PRECLAND",
                        QString("Xác nhận hành vi PLND_STRICT=2 (VERY_STRICT): Hover giữ Alt=%1 m (Vz=%2 m/s)!")
                            .arg(alt, 0, 'f', 2)
                            .arg(-tel.vdMps, 0, 'f', 2));
                finishSuccess("HOVER_HOLD_VERY_STRICT");
                return;
            }
        }
        break;
    }

    case State::VISION_ONLY_LOOP:
    case State::VIDEO_OFFLINE_LOOP:
    case State::WEBCAM_MIRROR_LOOP:
    case State::DONE:
        break;
    }
}

void PrecLandController::onTelemetryLogTick() {
    const VehicleTelemetry &tel = m_mav->telemetry();
    if (!tel.hasLocalPos || m_state == State::DONE ||
        m_state == State::VIDEO_OFFLINE_LOOP ||
        m_state == State::VISION_ONLY_LOOP ||
        m_state == State::WEBCAM_MIRROR_LOOP) {
        return;
    }

    if (m_state == State::FLY_TO_START_OFFSET ||
        m_state == State::PRE_LAND_TARGET_LOCK ||
        m_state == State::LAND_TRACKING) {
        const float alt = -tel.downM;
        const float errN = tel.northM - m_cfg.padNorthM;
        const float errE = tel.eastM - m_cfg.padEastM;
        const float errHoriz = std::hypot(errN, errE);

        if (m_targetStreamEnabled && !m_targetCutTriggered && m_lastTarget.valid) {
            logLine("TRACK",
                    QString("[Mode=%1] NED=(%2, %3, Alt=%4 m) | ErrXY=%5 m | FRD_tx=(Xf=%6, Yr=%7, Zd=%8 m)")
                        .arg(MavlinkNode::modeName(tel.customMode))
                        .arg(tel.northM, 0, 'f', 2)
                        .arg(tel.eastM, 0, 'f', 2)
                        .arg(alt, 0, 'f', 2)
                        .arg(errHoriz, 0, 'f', 2)
                        .arg(m_lastTarget.xFwdM, 0, 'f', 2)
                        .arg(m_lastTarget.yRightM, 0, 'f', 2)
                        .arg(m_lastTarget.zDownM, 0, 'f', 2));
        } else {
            logLine("TRACK",
                    QString("[Mode=%1 | Stream=%2] NED=(%3, %4, Alt=%5 m) | Vd=%6 m/s | ErrXY=%7 m")
                        .arg(MavlinkNode::modeName(tel.customMode))
                        .arg(m_targetCutTriggered ? "CUT" : "OFF")
                        .arg(tel.northM, 0, 'f', 2)
                        .arg(tel.eastM, 0, 'f', 2)
                        .arg(alt, 0, 'f', 2)
                        .arg(tel.vdMps, 0, 'f', 2)
                        .arg(errHoriz, 0, 'f', 2));
        }
    }
}

void PrecLandController::finishSuccess(const QString &outcome) {
    enterState(State::DONE);
    m_controlTimer->stop();
    m_logTimer->stop();

    const VehicleTelemetry &tel = m_mav->telemetry();
    const float errN = tel.northM - m_cfg.padNorthM;
    const float errE = tel.eastM - m_cfg.padEastM;
    const float errHoriz = std::hypot(errN, errE);
    const float finalAlt = -tel.downM;

    logLine("RESULT", "==========================================================================");
    logLine("RESULT", QString(" KẾT QUẢ CA KIỂM THỬ [%1]: %2 (Thời gian: %3 s)")
                          .arg(m_cfg.caseName)
                          .arg(outcome)
                          .arg(m_totalTimer.elapsed() / 1000.0, 0, 'f', 1));
    logLine("RESULT",
            QString(" Vị trí cuối: North=%1 m, East=%2 m, Alt=%3 m | Sai số ngang e_xy = %4 m (%5)")
                .arg(tel.northM, 0, 'f', 3)
                .arg(tel.eastM, 0, 'f', 3)
                .arg(finalAlt, 0, 'f', 2)
                .arg(errHoriz, 0, 'f', 3)
                .arg(errHoriz <= 0.30f ? "PASS <= 0.30m" : "OVER 0.30m"));
    logLine("RESULT",
            QString(" Gói LANDING_TARGET gửi: %1 | Events: Found=%2, InitOK=%3, Lost=%4, Retry=%5, Failsafe=%6")
                .arg(m_mav->landingTargetSentCount())
                .arg(m_sawTargetFound ? "YES" : "NO")
                .arg(m_sawInitComplete ? "YES" : "NO")
                .arg(m_sawTargetLost ? "YES" : "NO")
                .arg(m_sawRetrying ? "YES" : "NO")
                .arg(m_sawFailsafeMeasures ? "YES" : "NO"));
    logLine("RESULT",
            QString(" Thống kê OpenCV: ValidFrames=%1 | MissingFrames=%2 | RejectedWrongID=%3")
                .arg(m_validTagFrames)
                .arg(m_missingTagFrames)
                .arg(m_rejectedWrongIdTotal));
    if (m_targetCutTriggered) {
        logLine("RESULT",
                QString(" Thống kê cắt Target: Alt_cut=%1 m -> MinAlt_trước_retry=%2 m -> MaxAlt_leo_lại=%3 m")
                    .arg(m_altAtCutM, 0, 'f', 2)
                    .arg(m_minAltAfterCutBeforeRetryM, 0, 'f', 2)
                    .arg(m_maxAltDuringRetryM, 0, 'f', 2));
    }
    logLine("RESULT", "==========================================================================");

    writeCsvRow(outcome, errN, errE, errHoriz, finalAlt);
    QCoreApplication::exit(0);
}

void PrecLandController::writeCsvRow(const QString &outcome,
                                     float finalErrNorthM,
                                     float finalErrEastM,
                                     float finalErrHorizM,
                                     float finalAltM) {
    if (m_cfg.csvSummaryPath.isEmpty()) {
        return;
    }
    QFileInfo fi(m_cfg.csvSummaryPath);
    QDir().mkpath(fi.absolutePath());
    const bool writeHeader = !fi.exists() || fi.size() == 0;

    QFile csv(m_cfg.csvSummaryPath);
    if (!csv.open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text)) {
        return;
    }
    QTextStream ts(&csv);
    if (writeHeader) {
        ts << "case_name,mode,start_north_m,start_east_m,init_frd_x_m,init_frd_y_m,"
              "cut_alt_m,plnd_strict,outcome,final_err_n_m,final_err_e_m,final_err_xy_m,"
              "final_alt_m,saw_found,saw_init,saw_lost,saw_retry,saw_failsafe,retry_climb_m,"
              "valid_frames,missing_frames,rejected_wrong_id,pass_030m\n";
    }
    const float retryClimb = (m_targetCutTriggered && m_sawRetrying)
                                 ? (m_maxAltDuringRetryM - m_minAltAfterCutBeforeRetryM)
                                 : 0.0f;
    const QString passStr = (m_cfg.cutTargetAltM > 0.0f)
                                ? (m_sawTargetLost && m_sawRetrying ? "PASS" : "FAIL")
                                : (finalErrHorizM <= 0.30f ? "PASS" : "FAIL");
    ts << m_cfg.caseName << ","
       << m_cfg.mode << ","
       << QString::number(m_cfg.startNorthM, 'f', 2) << ","
       << QString::number(m_cfg.startEastM, 'f', 2) << ","
       << QString::number(m_initialOffsetTarget.xFwdM, 'f', 2) << ","
       << QString::number(m_initialOffsetTarget.yRightM, 'f', 2) << ","
       << QString::number(m_cfg.cutTargetAltM, 'f', 1) << ","
       << m_cfg.plndStrictOverride << ","
       << outcome << ","
       << QString::number(finalErrNorthM, 'f', 3) << ","
       << QString::number(finalErrEastM, 'f', 3) << ","
       << QString::number(finalErrHorizM, 'f', 3) << ","
       << QString::number(finalAltM, 'f', 2) << ","
       << (m_sawTargetFound ? 1 : 0) << ","
       << (m_sawInitComplete ? 1 : 0) << ","
       << (m_sawTargetLost ? 1 : 0) << ","
       << (m_sawRetrying ? 1 : 0) << ","
       << (m_sawFailsafeMeasures ? 1 : 0) << ","
       << QString::number(retryClimb, 'f', 2) << ","
       << m_validTagFrames << ","
       << m_missingTagFrames << ","
       << m_rejectedWrongIdTotal << ","
       << passStr << "\n";
}

void PrecLandController::failAndExit(const QString &reason) {
    m_state = State::DONE;
    m_controlTimer->stop();
    m_logTimer->stop();
    logLine("ERROR", "==========================================================================");
    logLine("ERROR", QString(" [THẤT BẠI] %1").arg(reason));
    logLine("ERROR", "==========================================================================");
    QCoreApplication::exit(1);
}

} // namespace precland
