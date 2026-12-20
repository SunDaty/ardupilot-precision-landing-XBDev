#include "MavlinkOffboardApp.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QNetworkDatagram>

#include <cmath>
#include <iostream>

namespace {
// Bảng mã mode chuẩn của ArduCopter (custom_mode trong HEARTBEAT)
constexpr uint32_t kCopterModeStabilize = 0;
constexpr uint32_t kCopterModeGuided = 4;
constexpr uint32_t kCopterModeRtl = 6;
constexpr uint32_t kCopterModeLand = 9;

// type_mask chuẩn theo tài liệu ArduPilot (Copter Commands in Guided Mode):
// - 0x0DF8 (3576): Chỉ dùng vị trí (x, y, z), bỏ qua vx/vy/vz, afx/afy/afz, yaw, yaw_rate
// - 0x0DC7 (3527): Chỉ dùng vận tốc (vx, vy, vz), bỏ qua x/y/z, afx/afy/afz, yaw, yaw_rate
constexpr uint16_t kTypeMaskPosOnly = 0x0DF8;
constexpr uint16_t kTypeMaskVelOnly = 0x0DC7;
} // namespace

MavlinkOffboardApp::MavlinkOffboardApp(const MissionConfig &cfg, QObject *parent)
    : QObject(parent),
      m_cfg(cfg),
      m_socket(new QUdpSocket(this)),
      m_heartbeatTimer(new QTimer(this)),
      m_controlTimer(new QTimer(this)),
      m_telemetryLogTimer(new QTimer(this)) {
    connect(m_socket, &QUdpSocket::readyRead, this, &MavlinkOffboardApp::onReadyRead);
    connect(m_heartbeatTimer, &QTimer::timeout, this, &MavlinkOffboardApp::onHeartbeatTick);
    connect(m_controlTimer, &QTimer::timeout, this, &MavlinkOffboardApp::onControlTick);
    connect(m_telemetryLogTimer, &QTimer::timeout, this, &MavlinkOffboardApp::onTelemetryLogTick);
}

MavlinkOffboardApp::~MavlinkOffboardApp() {
    if (m_logFile.isOpen()) {
        m_logStream.flush();
        m_logFile.close();
    }
}

bool MavlinkOffboardApp::start() {
    if (!m_cfg.logFilePath.isEmpty()) {
        QFileInfo fi(m_cfg.logFilePath);
        QDir().mkpath(fi.absolutePath());
        m_logFile.setFileName(m_cfg.logFilePath);
        if (m_logFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
            m_logStream.setDevice(&m_logFile);
        }
    }

    m_bootTimer.start();

    logLine("INFO", "======================================================================");
    logLine("INFO", " BẮT ĐẦU ỨNG DỤNG TUẦN 3: C++/Qt + QUdpSocket + QTimer + MAVLink 2");
    logLine("INFO",
            QString(" Cấu hình: UDP port=%1 | Alt=%2m | PosNorth=+%3m | VelEast=+%4m/s (%5s) | StopObserve=%6s | Qt=%7")
                .arg(m_cfg.listenPort)
                .arg(m_cfg.targetAltM, 0, 'f', 1)
                .arg(m_cfg.posNorthOffsetM, 0, 'f', 1)
                .arg(m_cfg.velEastMps, 0, 'f', 1)
                .arg(m_cfg.velStreamDurationSec, 0, 'f', 1)
                .arg(m_cfg.stopObserveDurationSec, 0, 'f', 1)
                .arg(QT_VERSION_STR));
    logLine("INFO", "======================================================================");

    if (!m_socket->bind(QHostAddress::AnyIPv4, m_cfg.listenPort)) {
        logLine("ERROR", QString("Không thể bind QUdpSocket vào cổng %1: %2")
                             .arg(m_cfg.listenPort)
                             .arg(m_socket->errorString()));
        return false;
    }

    logLine("INFO", QString("[UDP] QUdpSocket đang lắng nghe MAVLink 2 tại 0.0.0.0:%1").arg(m_cfg.listenPort));

    enterState(State::WAIT_HEARTBEAT);

    // Khởi động 3 QTimer định kỳ không chặn vòng lặp sự kiện (event loop)
    m_heartbeatTimer->start(1000);   // 1 Hz: gửi HEARTBEAT của app & kiểm tra timeout HEARTBEAT của SITL
    m_controlTimer->start(100);      // 10 Hz: điều phối state machine & gửi luồng setpoint vận tốc/vị trí
    m_telemetryLogTimer->start(500); // 2 Hz: ghi log telemetry chi tiết
    return true;
}

void MavlinkOffboardApp::logLine(const QString &level, const QString &message) {
    const QString ts = QDateTime::currentDateTime().toString("HH:mm:ss.z");
    const QString line = QString("[%1] [%2] %3").arg(ts, level, message);
    std::cout << line.toStdString() << std::endl;
    if (m_logFile.isOpen()) {
        m_logStream << line << "\n";
        m_logStream.flush();
    }
}

void MavlinkOffboardApp::failAndExit(const QString &reason) {
    logLine("ERROR", "======================================================================");
    logLine("ERROR", QString(" [LỖI KỊCH BẢN] %1").arg(reason));
    logLine("ERROR", "======================================================================");
    m_heartbeatTimer->stop();
    m_controlTimer->stop();
    m_telemetryLogTimer->stop();
    QCoreApplication::exit(1);
}

void MavlinkOffboardApp::enterState(State nextState) {
    m_state = nextState;
    m_stageTimer.restart();
    m_lastCommandTx.invalidate();

    switch (nextState) {
    case State::WAIT_HEARTBEAT:
        logLine("STAGE", "[CHẶNG 0] Đang chờ HEARTBEAT từ ArduCopter SITL...");
        break;
    case State::WAIT_EKF_READY:
        logLine("STAGE", "[CHẶNG 1] Đang chờ GPS 3D Fix và EKF khởi tạo LOCAL_POSITION_NED...");
        break;
    case State::SET_MODE_GUIDED:
        logLine("STAGE", "[CHẶNG 2] Gửi COMMAND_LONG (MAV_CMD_DO_SET_MODE) chuyển sang mode GUIDED...");
        break;
    case State::ARM_MOTORS:
        logLine("STAGE", "[CHẶNG 3] Gửi COMMAND_LONG (MAV_CMD_COMPONENT_ARM_DISARM) để ARM động cơ...");
        break;
    case State::TAKEOFF:
        m_takeoffSent = false;
        logLine("STAGE", QString("[CHẶNG 4] Gửi COMMAND_LONG (MAV_CMD_NAV_TAKEOFF) lên độ cao %1 m...")
                             .arg(m_cfg.targetAltM, 0, 'f', 1));
        break;
    case State::SETPOINT_POSITION:
        m_posTargetX = m_originX + m_cfg.posNorthOffsetM;
        m_posTargetY = m_originY;
        m_posTargetZ = -std::abs(m_cfg.targetAltM);
        logLine("STAGE",
                QString("[CHẶNG 5 - SETPOINT VỊ TRÍ] Gửi SET_POSITION_TARGET_LOCAL_NED (frame=LOCAL_NED(1), "
                        "type_mask=0x%1) -> X=%2 m, Y=%3 m, Z=%4 m (Alt=%5 m)")
                    .arg(kTypeMaskPosOnly, 4, 16, QChar('0'))
                    .arg(m_posTargetX, 0, 'f', 2)
                    .arg(m_posTargetY, 0, 'f', 2)
                    .arg(m_posTargetZ, 0, 'f', 2)
                    .arg(m_cfg.targetAltM, 0, 'f', 1));
        break;
    case State::SETPOINT_VELOCITY:
        m_peakVelEast = 0.0f;
        logLine("STAGE",
                QString("[CHẶNG 6 - SETPOINT VẬN TỐC] Phát luồng SET_POSITION_TARGET_LOCAL_NED 10 Hz "
                        "(frame=LOCAL_NED(1), type_mask=0x%1) -> Vx=0.0, Vy=+%2 m/s, Vz=0.0 trong %3 giây...")
                    .arg(kTypeMaskVelOnly, 4, 16, QChar('0'))
                    .arg(m_cfg.velEastMps, 0, 'f', 2)
                    .arg(m_cfg.velStreamDurationSec, 0, 'f', 1));
        break;
    case State::STOP_VELOCITY_OBSERVE:
        m_velAtStopMps = m_localVy;
        m_minSpeedAfterStopMps = 999.0f;
        m_timeToStopSec = -1.0;
        logLine("STAGE",
                QString("[CHẶNG 7 - DỪNG LUỒNG VẬN TỐC] NGỪNG GỬI SET_POSITION_TARGET_LOCAL_NED! "
                        "Vận tốc tại t=0s: Vy=%1 m/s. Quan sát phản ứng GUID_TIMEOUT (mặc định 3.0s) trong %2 giây...")
                    .arg(m_velAtStopMps, 0, 'f', 2)
                    .arg(m_cfg.stopObserveDurationSec, 0, 'f', 1));
        break;
    case State::SET_MODE_LAND:
        logLine("STAGE", "[CHẶNG 8] Gửi COMMAND_LONG (MAV_CMD_DO_SET_MODE) chuyển sang mode LAND...");
        break;
    case State::WAIT_LAND_DISARM:
        logLine("STAGE", "[CHẶNG 9] Đang theo dõi quá trình hạ cánh (LAND) và chờ tự động DISARMED...");
        break;
    case State::DONE:
        logLine("INFO", "======================================================================");
        logLine("INFO",
                QString(" HOÀN THÀNH XUẤT SẮC BÀI THỰC HÀNH TUẦN 3 (Tổng thời gian: %1 s)")
                    .arg(m_bootTimer.elapsed() / 1000.0, 0, 'f', 1));
        logLine("INFO",
                QString(" Thống kê: Đã ghi nhận %1 bản tin COMMAND_ACK | Đỉnh vận tốc Đông Vy=%2 m/s | "
                        "Vận tốc khi ngắt luồng=%3 m/s -> giảm xuống tối thiểu=%4 m/s (dừng hẳn sau t=%5 s kể từ lúc ngắt)")
                    .arg(m_ackCount)
                    .arg(m_peakVelEast, 0, 'f', 2)
                    .arg(m_velAtStopMps, 0, 'f', 2)
                    .arg(m_minSpeedAfterStopMps, 0, 'f', 2)
                    .arg(m_timeToStopSec, 0, 'f', 2));
        logLine("INFO", "======================================================================");
        m_heartbeatTimer->stop();
        m_controlTimer->stop();
        m_telemetryLogTimer->stop();
        QCoreApplication::exit(0);
        break;
    }
}

void MavlinkOffboardApp::onReadyRead() {
    while (m_socket->hasPendingDatagrams()) {
        const QNetworkDatagram dg = m_socket->receiveDatagram();
        const QByteArray payload = dg.data();
        mavlink_message_t msg{};

        for (int i = 0; i < payload.size(); ++i) {
            const uint8_t byte = static_cast<uint8_t>(payload.at(i));
            if (mavlink_parse_char(MAVLINK_COMM_0, byte, &msg, &m_rxStatus)) {
                // Ghi nhận địa chỉ UDP của peer gửi gói tin từ Autopilot
                if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT) {
                    mavlink_heartbeat_t hb{};
                    mavlink_msg_heartbeat_decode(&msg, &hb);
                    if (hb.type != MAV_TYPE_GCS && !m_hasAutopilot) {
                        m_remoteAddr = dg.senderAddress();
                        m_remotePort = static_cast<quint16>(dg.senderPort());
                        m_targetSysId = msg.sysid;
                        m_targetCompId = msg.compid;
                        m_hasAutopilot = true;
                        m_lastHeartbeatRx.start();
                        logLine("INFO",
                                QString("[HEARTBEAT] Đã kết nối Autopilot tại %1:%2 (sysid=%3, compid=%4, "
                                        "type=%5, autopilot=%6, mode=%7, armed=%8)")
                                    .arg(m_remoteAddr.toString())
                                    .arg(m_remotePort)
                                    .arg(m_targetSysId)
                                    .arg(m_targetCompId)
                                    .arg(hb.type)
                                    .arg(hb.autopilot)
                                    .arg(modeName(hb.custom_mode))
                                    .arg((hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) ? "true" : "false"));
                        requestTelemetryStreams();
                    }
                }
                handleMavlinkMessage(msg);
            }
        }
    }
}

void MavlinkOffboardApp::handleMavlinkMessage(const mavlink_message_t &msg) {
    // Chỉ xử lý các bản tin đến từ Autopilot mục tiêu
    if (m_hasAutopilot && msg.sysid != m_targetSysId) {
        return;
    }

    switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
        mavlink_heartbeat_t hb{};
        mavlink_msg_heartbeat_decode(&msg, &hb);
        if (hb.type == MAV_TYPE_GCS) {
            return;
        }
        m_lastHeartbeatRx.restart();
        const uint32_t prevMode = m_currentMode;
        const bool prevArmed = m_isArmed;
        m_currentMode = hb.custom_mode;
        m_isArmed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;

        if (m_state != State::WAIT_HEARTBEAT && prevMode != m_currentMode) {
            logLine("HEARTBEAT", QString("Chuyển chế độ bay được xác nhận qua HEARTBEAT: %1 (%2) -> %3 (%4)")
                                     .arg(modeName(prevMode))
                                     .arg(prevMode)
                                     .arg(modeName(m_currentMode))
                                     .arg(m_currentMode));
        }
        if (m_state != State::WAIT_HEARTBEAT && prevArmed != m_isArmed) {
            logLine("HEARTBEAT", QString("Trạng thái động cơ thay đổi qua HEARTBEAT: armed=%1")
                                     .arg(m_isArmed ? "TRUE (ARMED)" : "FALSE (DISARMED)"));
        }
        break;
    }

    case MAVLINK_MSG_ID_COMMAND_ACK: {
        mavlink_command_ack_t ack{};
        mavlink_msg_command_ack_decode(&msg, &ack);
        ++m_ackCount;
        logLine("COMMAND_ACK",
                QString("Nhận ACK từ (sys=%1, comp=%2): command=%3 (%4) | result=%5 (%6)")
                    .arg(msg.sysid)
                    .arg(msg.compid)
                    .arg(commandName(ack.command))
                    .arg(ack.command)
                    .arg(ackResultName(ack.result))
                    .arg(ack.result));
        break;
    }

    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
        mavlink_local_position_ned_t pos{};
        mavlink_msg_local_position_ned_decode(&msg, &pos);
        m_hasLocalPos = true;
        m_localX = pos.x;
        m_localY = pos.y;
        m_localZ = pos.z;
        m_localVx = pos.vx;
        m_localVy = pos.vy;
        m_localVz = pos.vz;
        break;
    }

    case MAVLINK_MSG_ID_GPS_RAW_INT: {
        mavlink_gps_raw_int_t gps{};
        mavlink_msg_gps_raw_int_decode(&msg, &gps);
        m_gpsFixType = gps.fix_type;
        m_gpsSatellites = gps.satellites_visible;
        break;
    }

    case MAVLINK_MSG_ID_EKF_STATUS_REPORT: {
        mavlink_ekf_status_report_t ekf{};
        mavlink_msg_ekf_status_report_decode(&msg, &ekf);
        m_ekfHorizAbs = (ekf.flags & EKF_POS_HORIZ_ABS) != 0;
        break;
    }

    case MAVLINK_MSG_ID_STATUSTEXT: {
        mavlink_statustext_t st{};
        mavlink_msg_statustext_decode(&msg, &st);
        const QString text = QString::fromLatin1(st.text, strnlen(st.text, sizeof(st.text))).trimmed();
        if (!text.isEmpty()) {
            logLine("SITL", text);
        }
        break;
    }

    default:
        break;
    }
}

void MavlinkOffboardApp::sendMavlinkMessage(const mavlink_message_t &msg) {
    if (!m_hasAutopilot || m_remoteAddr.isNull() || m_remotePort == 0) {
        return;
    }
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    m_socket->writeDatagram(reinterpret_cast<const char *>(buf), len, m_remoteAddr, m_remotePort);
}

void MavlinkOffboardApp::sendCompanionHeartbeat() {
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack(kMySysId,
                               kMyCompId,
                               &msg,
                               MAV_TYPE_ONBOARD_CONTROLLER,
                               MAV_AUTOPILOT_INVALID,
                               0,
                               0,
                               MAV_STATE_ACTIVE);
    sendMavlinkMessage(msg);
}

void MavlinkOffboardApp::sendCommandLong(uint16_t command,
                                         float p1, float p2, float p3, float p4,
                                         float p5, float p6, float p7) {
    mavlink_message_t msg{};
    mavlink_msg_command_long_pack(kMySysId,
                                  kMyCompId,
                                  &msg,
                                  m_targetSysId,
                                  m_targetCompId,
                                  command,
                                  0,
                                  p1, p2, p3, p4, p5, p6, p7);
    sendMavlinkMessage(msg);
}

void MavlinkOffboardApp::requestTelemetryStreams() {
    logLine("INFO", "[TELEMETRY] Gửi MAV_CMD_SET_MESSAGE_INTERVAL đặt tần số 10 Hz cho LOCAL_POSITION_NED, GPS_RAW_INT, EKF_STATUS_REPORT...");
    const uint32_t msgIds[] = {
        MAVLINK_MSG_ID_LOCAL_POSITION_NED,
        MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
        MAVLINK_MSG_ID_GPS_RAW_INT,
        MAVLINK_MSG_ID_EKF_STATUS_REPORT
    };
    for (uint32_t id : msgIds) {
        sendCommandLong(MAV_CMD_SET_MESSAGE_INTERVAL, static_cast<float>(id), 100000.0f);
    }
}

void MavlinkOffboardApp::sendSetModeCommand(uint32_t customMode) {
    // Dùng MAV_CMD_DO_SET_MODE (176) qua COMMAND_LONG để nhận COMMAND_ACK tường minh từ ArduPilot
    sendCommandLong(MAV_CMD_DO_SET_MODE,
                    static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
                    static_cast<float>(customMode));
}

void MavlinkOffboardApp::sendPositionSetpointLocalNed(float xNorth, float yEast, float zDown) {
    mavlink_message_t msg{};
    mavlink_msg_set_position_target_local_ned_pack(
        kMySysId,
        kMyCompId,
        &msg,
        static_cast<uint32_t>(m_bootTimer.elapsed()),
        m_targetSysId,
        m_targetCompId,
        MAV_FRAME_LOCAL_NED,
        kTypeMaskPosOnly,
        xNorth, yEast, zDown,
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f);
    sendMavlinkMessage(msg);
}

void MavlinkOffboardApp::sendVelocitySetpointLocalNed(float vxNorth, float vyEast, float vzDown) {
    mavlink_message_t msg{};
    mavlink_msg_set_position_target_local_ned_pack(
        kMySysId,
        kMyCompId,
        &msg,
        static_cast<uint32_t>(m_bootTimer.elapsed()),
        m_targetSysId,
        m_targetCompId,
        MAV_FRAME_LOCAL_NED,
        kTypeMaskVelOnly,
        0.0f, 0.0f, 0.0f,
        vxNorth, vyEast, vzDown,
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f);
    sendMavlinkMessage(msg);
}

void MavlinkOffboardApp::onHeartbeatTick() {
    if (!m_hasAutopilot) {
        return;
    }
    sendCompanionHeartbeat();

    const double hbAgeSec = m_lastHeartbeatRx.elapsed() / 1000.0;
    if (hbAgeSec > m_cfg.heartbeatTimeoutSec) {
        failAndExit(QString("Mất HEARTBEAT từ Autopilot quá %1 s (ngưỡng: %2 s)!")
                        .arg(hbAgeSec, 0, 'f', 2)
                        .arg(m_cfg.heartbeatTimeoutSec, 0, 'f', 1));
    }
}

void MavlinkOffboardApp::onControlTick() {
    const double stageSec = m_stageTimer.elapsed() / 1000.0;

    if (m_state != State::DONE && m_state != State::SETPOINT_VELOCITY &&
        m_state != State::STOP_VELOCITY_OBSERVE && stageSec > m_cfg.stageTimeoutSec) {
        failAndExit(QString("Quá thời gian chờ (%1 s) tại chặng hiện tại!").arg(m_cfg.stageTimeoutSec, 0, 'f', 1));
        return;
    }

    switch (m_state) {
    case State::WAIT_HEARTBEAT:
        if (m_hasAutopilot) {
            enterState(State::WAIT_EKF_READY);
        }
        break;

    case State::WAIT_EKF_READY:
        if (m_gpsFixType >= 3 && m_ekfHorizAbs && m_hasLocalPos) {
            logLine("INFO", QString("[CHẶNG 1] EKF & GPS sẵn sàng (fix=%1, sats=%2, LOCAL_NED=(%3, %4, %5))")
                                .arg(m_gpsFixType)
                                .arg(m_gpsSatellites)
                                .arg(m_localX, 0, 'f', 2)
                                .arg(m_localY, 0, 'f', 2)
                                .arg(m_localZ, 0, 'f', 2));
            enterState(State::SET_MODE_GUIDED);
        }
        break;

    case State::SET_MODE_GUIDED:
        if (m_currentMode == kCopterModeGuided) {
            logLine("INFO", "[CHẶNG 2] Xác nhận qua HEARTBEAT: Copter đã ở chế độ GUIDED.");
            enterState(State::ARM_MOTORS);
            break;
        }
        if (!m_lastCommandTx.isValid() || m_lastCommandTx.elapsed() >= 1500) {
            sendSetModeCommand(kCopterModeGuided);
            m_lastCommandTx.restart();
        }
        break;

    case State::ARM_MOTORS:
        if (m_isArmed) {
            logLine("INFO", "[CHẶNG 3] Xác nhận qua HEARTBEAT: Động cơ đã ARMED!");
            enterState(State::TAKEOFF);
            break;
        }
        if (!m_lastCommandTx.isValid() || m_lastCommandTx.elapsed() >= 2000) {
            sendCommandLong(MAV_CMD_COMPONENT_ARM_DISARM, 1.0f);
            m_lastCommandTx.restart();
        }
        break;

    case State::TAKEOFF: {
        if (!m_takeoffSent) {
            sendCommandLong(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, m_cfg.targetAltM);
            m_takeoffSent = true;
        }
        const float alt = -m_localZ;
        if (m_hasLocalPos && alt >= (m_cfg.targetAltM - 0.5f)) {
            m_originX = m_localX;
            m_originY = m_localY;
            logLine("INFO", QString("[CHẶNG 4] Telemetry xác nhận TAKEOFF hoàn tất! (Alt=%1 m, Origin=(%2, %3))")
                                .arg(alt, 0, 'f', 2)
                                .arg(m_originX, 0, 'f', 2)
                                .arg(m_originY, 0, 'f', 2));
            enterState(State::SETPOINT_POSITION);
        }
        break;
    }

    case State::SETPOINT_POSITION: {
        if (!m_lastCommandTx.isValid() || m_lastCommandTx.elapsed() >= 500) {
            sendPositionSetpointLocalNed(m_posTargetX, m_posTargetY, m_posTargetZ);
            m_lastCommandTx.restart();
        }
        const float dx = m_posTargetX - m_localX;
        const float dy = m_posTargetY - m_localY;
        const float dz = m_posTargetZ - m_localZ;
        const float dist3d = std::sqrt(dx * dx + dy * dy + dz * dz);
        const float speedXy = std::hypot(m_localVx, m_localVy);

        if (dist3d <= m_cfg.posToleranceM && speedXy <= 0.8f) {
            logLine("INFO",
                    QString("[CHẶNG 5] Telemetry xác nhận SETPOINT VỊ TRÍ ĐẠT ĐÍCH! "
                            "(Thực tế: X=%1 m, Y=%2 m, Alt=%3 m | Sai số 3D=%4 m <= %5 m)")
                        .arg(m_localX, 0, 'f', 2)
                        .arg(m_localY, 0, 'f', 2)
                        .arg(-m_localZ, 0, 'f', 2)
                        .arg(dist3d, 0, 'f', 2)
                        .arg(m_cfg.posToleranceM, 0, 'f', 2));
            enterState(State::SETPOINT_VELOCITY);
        }
        break;
    }

    case State::SETPOINT_VELOCITY: {
        // Phát luồng setpoint vận tốc đều đặn ở tần số 10 Hz (mỗi tick 100 ms)
        sendVelocitySetpointLocalNed(0.0f, m_cfg.velEastMps, 0.0f);
        if (m_localVy > m_peakVelEast) {
            m_peakVelEast = m_localVy;
        }
        if (stageSec >= m_cfg.velStreamDurationSec) {
            logLine("INFO",
                    QString("[CHẶNG 6] Kết thúc %1 s phát luồng vận tốc! Đỉnh Vy đạt được=%2 m/s, vị trí Y=%3 m.")
                        .arg(m_cfg.velStreamDurationSec, 0, 'f', 1)
                        .arg(m_peakVelEast, 0, 'f', 2)
                        .arg(m_localY, 0, 'f', 2));
            enterState(State::STOP_VELOCITY_OBSERVE);
        }
        break;
    }

    case State::STOP_VELOCITY_OBSERVE: {
        // KHÔNG gửi bất kỳ setpoint nào để kiểm chứng phản ứng GUID_TIMEOUT (mặc định 3.0s)
        const float speedXy = std::hypot(m_localVx, m_localVy);
        if (speedXy < m_minSpeedAfterStopMps) {
            m_minSpeedAfterStopMps = speedXy;
        }
        if (m_timeToStopSec < 0.0 && speedXy <= 0.25f) {
            m_timeToStopSec = stageSec;
            logLine("INFO",
                    QString("[CHẶNG 7 - XÁC NHẬN PHANH TỰ ĐỘNG] Tại t=+%1 s sau khi dừng luồng vận tốc: "
                            "Copter đã tự giảm tốc về đứng yên (SpeedXY=%2 m/s, Vy=%3 m/s)!")
                        .arg(stageSec, 0, 'f', 2)
                        .arg(speedXy, 0, 'f', 2)
                        .arg(m_localVy, 0, 'f', 2));
        }
        if (stageSec >= m_cfg.stopObserveDurationSec) {
            enterState(State::SET_MODE_LAND);
        }
        break;
    }

    case State::SET_MODE_LAND:
        if (m_currentMode == kCopterModeLand) {
            logLine("INFO", "[CHẶNG 8] Xác nhận qua HEARTBEAT: Copter đã ở chế độ LAND.");
            enterState(State::WAIT_LAND_DISARM);
            break;
        }
        if (!m_lastCommandTx.isValid() || m_lastCommandTx.elapsed() >= 1500) {
            sendSetModeCommand(kCopterModeLand);
            m_lastCommandTx.restart();
        }
        break;

    case State::WAIT_LAND_DISARM: {
        const float alt = -m_localZ;
        if (!m_isArmed && alt <= 0.5f) {
            logLine("INFO", QString("[CHẶNG 9] Telemetry xác nhận đã CHẠM ĐẤT (Alt=%1 m) và TỰ ĐỘNG DISARMED!")
                                .arg(alt, 0, 'f', 2));
            enterState(State::DONE);
        }
        break;
    }

    case State::DONE:
        break;
    }
}

void MavlinkOffboardApp::onTelemetryLogTick() {
    if (!m_hasLocalPos) {
        if (m_state == State::WAIT_EKF_READY) {
            static int waitCount = 0;
            if (++waitCount % 4 == 0) {
                logLine("TELEMETRY", QString("Đang chờ EKF/GPS (fix=%1, ekf_horiz=%2, local_ned=false)")
                                         .arg(m_gpsFixType)
                                         .arg(m_ekfHorizAbs ? "true" : "false"));
            }
        }
        return;
    }

    const float alt = -m_localZ;
    const float speedXy = std::hypot(m_localVx, m_localVy);
    const double tStage = m_stageTimer.elapsed() / 1000.0;

    // Ghi log dày mỗi 0.5s ở chặng vận tốc và chặng dừng luồng vận tốc; các chặng khác ghi mỗi 1.5s
    static int tickCounter = 0;
    ++tickCounter;

    if (m_state == State::SETPOINT_VELOCITY) {
        logLine("TELEMETRY",
                QString("[VEL STREAM t=+%1s] Pos=(X=%2, Y=%3, Alt=%4 m) | Vel=(Vx=%5, Vy=%6, Vz=%7 m/s) | SpeedXY=%8 m/s")
                    .arg(tStage, 0, 'f', 2)
                    .arg(m_localX, 0, 'f', 2)
                    .arg(m_localY, 0, 'f', 2)
                    .arg(alt, 0, 'f', 2)
                    .arg(m_localVx, 0, 'f', 2)
                    .arg(m_localVy, 0, 'f', 2)
                    .arg(m_localVz, 0, 'f', 2)
                    .arg(speedXy, 0, 'f', 2));
    } else if (m_state == State::STOP_VELOCITY_OBSERVE) {
        logLine("TELEMETRY",
                QString("[STOPPED VEL t=+%1s] Pos=(X=%2, Y=%3, Alt=%4 m) | Vel=(Vx=%5, Vy=%6, Vz=%7 m/s) | SpeedXY=%8 m/s")
                    .arg(tStage, 0, 'f', 2)
                    .arg(m_localX, 0, 'f', 2)
                    .arg(m_localY, 0, 'f', 2)
                    .arg(alt, 0, 'f', 2)
                    .arg(m_localVx, 0, 'f', 2)
                    .arg(m_localVy, 0, 'f', 2)
                    .arg(m_localVz, 0, 'f', 2)
                    .arg(speedXy, 0, 'f', 2));
    } else if (tickCounter % 3 == 0 &&
               (m_state == State::TAKEOFF || m_state == State::SETPOINT_POSITION || m_state == State::WAIT_LAND_DISARM)) {
        logLine("TELEMETRY",
                QString("[Mode=%1 | Armed=%2] Pos=(X=%3, Y=%4, Alt=%5 m) | Vel=(Vx=%6, Vy=%7 m/s)")
                    .arg(modeName(m_currentMode))
                    .arg(m_isArmed ? "true" : "false")
                    .arg(m_localX, 0, 'f', 2)
                    .arg(m_localY, 0, 'f', 2)
                    .arg(alt, 0, 'f', 2)
                    .arg(m_localVx, 0, 'f', 2)
                    .arg(m_localVy, 0, 'f', 2));
    }
}

QString MavlinkOffboardApp::modeName(uint32_t customMode) {
    switch (customMode) {
    case kCopterModeStabilize:
        return "STABILIZE";
    case kCopterModeGuided:
        return "GUIDED";
    case kCopterModeRtl:
        return "RTL";
    case kCopterModeLand:
        return "LAND";
    default:
        return QString("MODE_%1").arg(customMode);
    }
}

QString MavlinkOffboardApp::commandName(uint16_t cmdId) {
    switch (cmdId) {
    case MAV_CMD_DO_SET_MODE:
        return "MAV_CMD_DO_SET_MODE";
    case MAV_CMD_COMPONENT_ARM_DISARM:
        return "MAV_CMD_COMPONENT_ARM_DISARM";
    case MAV_CMD_NAV_TAKEOFF:
        return "MAV_CMD_NAV_TAKEOFF";
    case MAV_CMD_SET_MESSAGE_INTERVAL:
        return "MAV_CMD_SET_MESSAGE_INTERVAL";
    default:
        return QString("CMD_%1").arg(cmdId);
    }
}

QString MavlinkOffboardApp::ackResultName(uint8_t result) {
    switch (result) {
    case MAV_RESULT_ACCEPTED:
        return "MAV_RESULT_ACCEPTED";
    case MAV_RESULT_TEMPORARILY_REJECTED:
        return "MAV_RESULT_TEMPORARILY_REJECTED";
    case MAV_RESULT_DENIED:
        return "MAV_RESULT_DENIED";
    case MAV_RESULT_UNSUPPORTED:
        return "MAV_RESULT_UNSUPPORTED";
    case MAV_RESULT_FAILED:
        return "MAV_RESULT_FAILED";
    case MAV_RESULT_IN_PROGRESS:
        return "MAV_RESULT_IN_PROGRESS";
    default:
        return QString("RESULT_%1").arg(result);
    }
}
