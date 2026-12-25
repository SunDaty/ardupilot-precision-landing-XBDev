#include "PrecLandController.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>

#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>

#include <cmath>
#include <iostream>

namespace precland {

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
    if (!m_cfg.headless) {
        cv::destroyAllWindows();
    }
    if (m_logFile.isOpen()) {
        m_logStream.flush();
        m_logFile.close();
    }
}

bool PrecLandController::start() {
    if (m_cfg.mode != "video" && m_cfg.mode != "gazebo") {
        logLine("ERROR", QString("Chế độ không hợp lệ cho Tuần 6: %1 (chỉ hỗ trợ video | gazebo)").arg(m_cfg.mode));
        return false;
    }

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
    logLine("INFO", QString(" WEEK 6 PRECISION LANDING APP — CASE: %1 (mode=%2, headless=%3)")
                        .arg(m_cfg.caseName)
                        .arg(m_cfg.mode)
                        .arg(m_cfg.headless ? "true" : "false"));
    logLine("INFO",
            QString(" StartNED=(%1, %2) m | PadNED=(%3, %4) m | Alt=%5 m | CutAlt=%6 m | YawAlignAlt=%7 m | StrictOverride=%8")
                .arg(m_cfg.startNorthM, 0, 'f', 2)
                .arg(m_cfg.startEastM, 0, 'f', 2)
                .arg(m_cfg.padNorthM, 0, 'f', 2)
                .arg(m_cfg.padEastM, 0, 'f', 2)
                .arg(m_cfg.takeoffAltM, 0, 'f', 1)
                .arg(m_cfg.cutTargetAltM, 0, 'f', 1)
                .arg(m_cfg.yawAlignAltM, 0, 'f', 1)
                .arg(m_cfg.plndStrictOverride));
    logLine("INFO", "==========================================================================");

    std::string err;
    if (!m_estimator.loadConfig(m_cfg.visionConfigPath.toStdString(), &err)) {
        logLine("ERROR", QString("Lỗi nạp vision config YAML: %1").arg(QString::fromStdString(err)));
        return false;
    }
    const auto &vcfg = m_estimator.config();
    QStringList tagDesc;
    for (const auto &spec : vcfg.validTags) {
        tagDesc << QString("ID=%1(%.2fm)").arg(spec.id).replace("%.2fm", QString::number(spec.sizeM, 'f', 2) + "m");
    }
    logLine("VISION",
            QString("Đã nạp YAML: dict=%1, valid_tags=[%2], topic=%3")
                .arg(QString::fromStdString(vcfg.dictionaryName))
                .arg(tagDesc.join(", "))
                .arg(QString::fromStdString(vcfg.gzCameraTopic)));

    if (m_cfg.mode == "video") {
        m_camera = std::make_unique<VideoFileCamera>(m_cfg.videoFilePath.toStdString());
    } else {
        m_camera = std::make_unique<GzTransportCamera>(vcfg.gzCameraTopic);
    }

    if (!m_camera->open(&err)) {
        logLine("ERROR", QString("Không thể mở nguồn ảnh: %1").arg(QString::fromStdString(err)));
        return false;
    }
    logLine("VISION", QString("Đã mở nguồn ảnh: %1").arg(QString::fromStdString(m_camera->sourceName())));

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

void PrecLandController::enterState(State next) {
    m_state = next;
    m_stageTimer.restart();
    m_lastCmdTx.invalidate();

    switch (next) {
    case State::VIDEO_OFFLINE_LOOP:
        logLine("STAGE", "[VIDEO] Bắt đầu kiểm thử nhận diện AprilTag, lọc sai ID và solvePnP trên video mẫu...");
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
        logLine("STAGE", "[6] Bắt đầu phát luồng LANDING_TARGET (OpenCV AprilTag Gazebo, MAV_FRAME_BODY_FRD) để EKF khóa mục tiêu...");
        break;
    case State::ALIGN_YAW_GUIDED: {
        const VehicleTelemetry &tel = m_mav->telemetry();
        const bool alignAtStart = (m_cfg.yawAlignAltM == 0.0f) ||
                                  (m_cfg.takeoffAltM <= m_cfg.yawAlignAltM + 0.5f);
        if (alignAtStart) {
            m_yawHoldN = m_cfg.startNorthM;
            m_yawHoldE = m_cfg.startEastM;
            m_yawHoldDown = -std::abs(m_cfg.takeoffAltM);
        } else {
            m_yawHoldN = tel.northM;
            m_yawHoldE = tel.eastM;
            m_yawHoldDown = std::min(tel.downM, -2.0f);
        }
        m_targetYawLocked = false;
        m_yawStableTimer.invalidate();
        m_yawTrimTimer.invalidate();
        m_targetStreamEnabled = true;
        logLine("STAGE", QString("[6B] Giữ/Chuyển GUIDED tại (N=%1, E=%2, Alt=%3 m) để khóa góc Yaw mũi Drone khớp với hướng AprilTag...")
                             .arg(m_yawHoldN, 0, 'f', 2)
                             .arg(m_yawHoldE, 0, 'f', 2)
                             .arg(-m_yawHoldDown, 0, 'f', 2));
        break;
    }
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
        // Chỉ khởi chạy đồng hồ failsafe sau khi thực sự cắt target để tránh dừng sớm khi mới vào LAND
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

void PrecLandController::processVisionFrame(bool allowSendMavlink) {
    if (!m_camera) {
        return;
    }

    cv::Mat frame;
    uint64_t tsUsec = 0;
    if (!m_camera->grabFrame(frame, tsUsec)) {
        return;
    }

    const bool needOverlay = (!m_cfg.headless) || (!m_cfg.saveSnapshotPath.isEmpty() && !m_snapshotSaved);
    const TagDetectionResult det = m_estimator.estimate(frame, tsUsec, needOverlay);

    ++m_totalFramesProcessed;
    m_rejectedWrongIdTotal += det.rejectedWrongIdCount;

    if (det.detected && det.targetFrd.valid) {
        ++m_validTagFrames;
        m_lastTarget = det.targetFrd;
        if (det.hasTagYaw) {
            m_hasLatestTagYaw = true;
            m_latestTagYawErrRad = det.tagYawErrRad;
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
        m_hasLatestTagYaw = false;
    }

    if (!m_cfg.headless && !det.debugImage.empty()) {
        cv::imshow("Week 6 — Precision Landing AprilTag Debug", det.debugImage);
        cv::waitKey(1);
    }
}

void PrecLandController::onControlTick() {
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
        const TagDetectionResult det = m_estimator.estimate(frame, tsUsec, needOverlay);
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
            cv::imshow("Week 6 — Video Test", det.debugImage);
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
    if (m_state != State::DONE && stageSec > m_cfg.stageTimeoutSec) {
        failAndExit(QString("Quá thời gian chờ (%1 s) tại trạng thái %2")
                        .arg(m_cfg.stageTimeoutSec, 0, 'f', 1)
                        .arg(static_cast<int>(m_state)));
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
        const bool camReady = (m_camera && m_camera->hasReceivedAnyFrame());
        if (tel.gpsFixType >= 3 && tel.ekfHorizAbs && tel.hasLocalPos && tel.hasAttitude &&
            m_strictParamConfirmed && camReady) {
            logLine("INFO", QString("EKF, GPS & Camera Gazebo sẵn sàng (fix=%1, sats=%2, rf=%3 m)")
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
            enterState(State::FLY_TO_START_OFFSET);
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
        if (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 500) {
            m_mav->sendPositionSetpointLocalNed(m_cfg.startNorthM, m_cfg.startEastM, -std::abs(m_cfg.takeoffAltM));
            m_lastCmdTx.restart();
        }
        if (m_sawInitComplete || stageSec >= 5.0) {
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
            const bool shouldAlignNow = !m_yawAligned &&
                                        m_cfg.yawAlignAltM >= 0.0f &&
                                        m_cfg.cutTargetAltM <= 0.0f &&
                                        (m_cfg.yawAlignAltM == 0.0f ||
                                         m_cfg.takeoffAltM <= m_cfg.yawAlignAltM + 0.5f);
            if (shouldAlignNow) {
                enterState(State::ALIGN_YAW_GUIDED);
            } else {
                enterState(State::SET_MODE_LAND);
            }
        }
        break;
    }

    case State::ALIGN_YAW_GUIDED: {
        if (tel.customMode != kModeGuided) {
            if (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 1000) {
                m_mav->sendSetMode(kModeGuided);
                m_lastCmdTx.restart();
            }
            break;
        }

        const bool nearlyLevel = (std::abs(tel.rollRad) < 0.21f && std::abs(tel.pitchRad) < 0.21f);
        const bool verticallySettled = (std::abs(tel.vdMps) < 0.45f || stageSec >= 1.5);
        constexpr float kRadToDeg = 180.0f / static_cast<float>(M_PI);

        if (nearlyLevel && verticallySettled && m_hasLatestTagYaw) {
            if (!m_targetYawLocked) {
                m_targetYawRad = wrapPi(tel.yawRad + m_latestTagYawErrRad);
                m_targetYawLocked = true;
                m_yawTrimTimer.restart();
                logLine("YAW",
                        QString("Đo góc lệch tag: TagYawErr=%1 deg -> Đặt TargetYawNED=%2 deg (DroneYaw hiện tại=%3 deg)")
                            .arg(m_latestTagYawErrRad * kRadToDeg, 0, 'f', 1)
                            .arg(m_targetYawRad * kRadToDeg, 0, 'f', 1)
                            .arg(tel.yawRad * kRadToDeg, 0, 'f', 1));
            } else {
                const float cmdDiffDeg = std::abs(wrapPi(m_targetYawRad - tel.yawRad)) * kRadToDeg;
                const float tagErrDeg = std::abs(m_latestTagYawErrRad) * kRadToDeg;
                if (cmdDiffDeg < 4.0f && tagErrDeg > 1.5f &&
                    (!m_yawTrimTimer.isValid() || m_yawTrimTimer.elapsed() >= 400)) {
                    m_targetYawRad = wrapPi(m_targetYawRad + 0.25f * m_latestTagYawErrRad);
                    m_yawTrimTimer.restart();
                }
            }
        }

        if (!m_lastCmdTx.isValid() || m_lastCmdTx.elapsed() >= 200) {
            const float cmdYaw = m_targetYawLocked ? m_targetYawRad : tel.yawRad;
            m_mav->sendPositionSetpointLocalNed(m_yawHoldN, m_yawHoldE, m_yawHoldDown, cmdYaw);
            m_lastCmdTx.restart();
        }

        if (m_targetYawLocked) {
            const float yawDiffDeg = std::abs(wrapPi(m_targetYawRad - tel.yawRad)) * kRadToDeg;
            const float tagErrDeg = m_hasLatestTagYaw
                                        ? std::abs(m_latestTagYawErrRad) * kRadToDeg
                                        : yawDiffDeg;
            if (yawDiffDeg <= 2.5f && tagErrDeg <= 2.5f) {
                if (!m_yawStableTimer.isValid()) {
                    m_yawStableTimer.start();
                } else if (m_yawStableTimer.elapsed() >= 500) {
                    m_yawAligned = true;
                    logLine("YAW",
                            QString("Đã khóa góc Yaw khớp tag! DroneYaw=%1 deg, TagYawErr=%2 deg -> Chuyển sang LAND!")
                                .arg(tel.yawRad * kRadToDeg, 0, 'f', 1)
                                .arg((m_hasLatestTagYaw ? m_latestTagYawErrRad : 0.0f) * kRadToDeg, 0, 'f', 1));
                    enterState(State::SET_MODE_LAND);
                    return;
                }
            } else {
                m_yawStableTimer.invalidate();
            }
        }

        if (stageSec >= 12.0) {
            m_yawAligned = true;
            logLine("WARN",
                    QString("[YAW] Hết 12s khóa Yaw (DroneYaw=%1 deg, TagYawErr=%2 deg) -> Tiếp tục chuyển sang LAND")
                        .arg(tel.yawRad * kRadToDeg, 0, 'f', 1)
                        .arg((m_hasLatestTagYaw ? m_latestTagYawErrRad : 0.0f) * kRadToDeg, 0, 'f', 1));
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

        if (!m_yawAligned && m_cfg.yawAlignAltM > 0.0f &&
            m_cfg.cutTargetAltM <= 0.0f && !m_targetCutTriggered &&
            tel.isArmed && alt <= m_cfg.yawAlignAltM) {
            logLine("YAW",
                    QString("Đạt độ cao khóa Yaw (Alt=%1 m <= %2 m) -> Tạm chuyển GUIDED để xoay mũi khớp tag...")
                        .arg(alt, 0, 'f', 2)
                        .arg(m_cfg.yawAlignAltM, 0, 'f', 1));
            enterState(State::ALIGN_YAW_GUIDED);
            return;
        }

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

    case State::VIDEO_OFFLINE_LOOP:
    case State::DONE:
        break;
    }
}

void PrecLandController::onTelemetryLogTick() {
    const VehicleTelemetry &tel = m_mav->telemetry();
    if (!tel.hasLocalPos || m_state == State::DONE || m_state == State::VIDEO_OFFLINE_LOOP) {
        return;
    }

    if (m_state == State::FLY_TO_START_OFFSET ||
        m_state == State::PRE_LAND_TARGET_LOCK ||
        m_state == State::ALIGN_YAW_GUIDED ||
        m_state == State::LAND_TRACKING) {
        const float alt = -tel.downM;
        const float errN = tel.northM - m_cfg.padNorthM;
        const float errE = tel.eastM - m_cfg.padEastM;
        const float errHoriz = std::hypot(errN, errE);
        const float yawDeg = tel.yawRad * 180.0f / static_cast<float>(M_PI);

        if (m_targetStreamEnabled && !m_targetCutTriggered && m_lastTarget.valid) {
            logLine("TRACK",
                    QString("[Mode=%1] NED=(%2, %3, Alt=%4 m) | Yaw=%5 deg | ErrXY=%6 m | FRD_tx=(Xf=%7, Yr=%8, Zd=%9 m)")
                        .arg(MavlinkNode::modeName(tel.customMode))
                        .arg(tel.northM, 0, 'f', 2)
                        .arg(tel.eastM, 0, 'f', 2)
                        .arg(alt, 0, 'f', 2)
                        .arg(yawDeg, 0, 'f', 1)
                        .arg(errHoriz, 0, 'f', 2)
                        .arg(m_lastTarget.xFwdM, 0, 'f', 2)
                        .arg(m_lastTarget.yRightM, 0, 'f', 2)
                        .arg(m_lastTarget.zDownM, 0, 'f', 2));
        } else {
            logLine("TRACK",
                    QString("[Mode=%1 | Stream=%2] NED=(%3, %4, Alt=%5 m) | Yaw=%6 deg | Vd=%7 m/s | ErrXY=%8 m")
                        .arg(MavlinkNode::modeName(tel.customMode))
                        .arg(m_targetCutTriggered ? "CUT" : "OFF")
                        .arg(tel.northM, 0, 'f', 2)
                        .arg(tel.eastM, 0, 'f', 2)
                        .arg(alt, 0, 'f', 2)
                        .arg(yawDeg, 0, 'f', 1)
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
            QString(" Vị trí cuối: North=%1 m, East=%2 m, Alt=%3 m, Yaw=%4 deg | Sai số ngang e_xy = %5 m (%6)")
                .arg(tel.northM, 0, 'f', 3)
                .arg(tel.eastM, 0, 'f', 3)
                .arg(finalAlt, 0, 'f', 2)
                .arg(tel.yawRad * 180.0f / static_cast<float>(M_PI), 0, 'f', 1)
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

float PrecLandController::wrapPi(float rad) {
    return std::atan2(std::sin(rad), std::cos(rad));
}

} // namespace precland
