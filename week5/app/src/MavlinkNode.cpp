#include "MavlinkNode.h"

#include <QNetworkDatagram>
#include <algorithm>
#include <cmath>
#include <cstring>

namespace precland {

namespace {
// Kích hoạt Position (x, y, z) + Góc hướng mũi Yaw = 0 rad (Bắc) trong SET_POSITION_TARGET_LOCAL_NED
// (0x0DF8 bỏ bit 10 YAW_IGNORE (0x0400) => 0x09F8 = 2552)
constexpr uint16_t kTypeMaskPosAndYaw = 0x09F8;
} // namespace

MavlinkNode::MavlinkNode(QObject *parent)
    : QObject(parent),
      m_socket(new QUdpSocket(this)),
      m_hbTimer(new QTimer(this)) {
    connect(m_socket, &QUdpSocket::readyRead, this, &MavlinkNode::onReadyRead);
    connect(m_hbTimer, &QTimer::timeout, this, &MavlinkNode::onCompanionHeartbeatTick);
}

bool MavlinkNode::startListening(quint16 port, QString *errOut) {
    m_bootTimer.start();
    if (!m_socket->bind(QHostAddress::AnyIPv4, port)) {
        if (errOut) {
            *errOut = m_socket->errorString();
        }
        return false;
    }
    m_hbTimer->start(1000); // Phát HEARTBEAT của Companion Computer ở 1 Hz
    return true;
}

double MavlinkNode::secondsSinceLastHeartbeat() const {
    if (!m_tel.hasAutopilot || !m_lastHbRxTimer.isValid()) {
        return 0.0;
    }
    return m_lastHbRxTimer.elapsed() / 1000.0;
}

uint64_t MavlinkNode::bootTimeUsec() const {
    return static_cast<uint64_t>(m_bootTimer.nsecsElapsed() / 1000);
}

void MavlinkNode::onReadyRead() {
    while (m_socket->hasPendingDatagrams()) {
        const QNetworkDatagram dg = m_socket->receiveDatagram();
        const QByteArray payload = dg.data();
        mavlink_message_t msg{};

        for (int i = 0; i < payload.size(); ++i) {
            const uint8_t byte = static_cast<uint8_t>(payload.at(i));
            if (!mavlink_parse_char(MAVLINK_COMM_0, byte, &msg, &m_rxStatus)) {
                continue;
            }

            if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT && !m_tel.hasAutopilot) {
                mavlink_heartbeat_t hb{};
                mavlink_msg_heartbeat_decode(&msg, &hb);
                if (hb.type != MAV_TYPE_GCS) {
                    m_remoteAddr = dg.senderAddress();
                    m_remotePort = static_cast<quint16>(dg.senderPort());
                    m_tel.hasAutopilot = true;
                    m_tel.sysId = msg.sysid;
                    m_tel.compId = msg.compid;
                    m_tel.customMode = hb.custom_mode;
                    m_tel.isArmed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
                    m_lastHbRxTimer.start();

                    emit autopilotConnected(
                        m_tel.sysId,
                        m_tel.compId,
                        QString("%1:%2").arg(m_remoteAddr.toString()).arg(m_remotePort));
                }
            }
            handleMessage(msg);
        }
    }
}

void MavlinkNode::handleMessage(const mavlink_message_t &msg) {
    if (m_tel.hasAutopilot && msg.sysid != m_tel.sysId) {
        return;
    }

    switch (msg.msgid) {
    case MAVLINK_MSG_ID_HEARTBEAT: {
        mavlink_heartbeat_t hb{};
        mavlink_msg_heartbeat_decode(&msg, &hb);
        if (hb.type == MAV_TYPE_GCS) {
            return;
        }
        m_lastHbRxTimer.restart();
        const uint32_t prevMode = m_tel.customMode;
        const bool prevArmed = m_tel.isArmed;
        m_tel.customMode = hb.custom_mode;
        m_tel.isArmed = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;

        if (prevMode != m_tel.customMode) {
            emit modeChanged(prevMode, m_tel.customMode);
        }
        if (prevArmed != m_tel.isArmed) {
            emit armedChanged(m_tel.isArmed);
        }
        break;
    }

    case MAVLINK_MSG_ID_COMMAND_ACK: {
        mavlink_command_ack_t ack{};
        mavlink_msg_command_ack_decode(&msg, &ack);
        emit commandAckReceived(ack.command, ack.result);
        break;
    }

    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
        mavlink_local_position_ned_t pos{};
        mavlink_msg_local_position_ned_decode(&msg, &pos);
        m_tel.hasLocalPos = true;
        m_tel.northM = pos.x;
        m_tel.eastM = pos.y;
        m_tel.downM = pos.z;
        m_tel.vnMps = pos.vx;
        m_tel.veMps = pos.vy;
        m_tel.vdMps = pos.vz;
        break;
    }

    case MAVLINK_MSG_ID_ATTITUDE: {
        mavlink_attitude_t att{};
        mavlink_msg_attitude_decode(&msg, &att);
        m_tel.hasAttitude = true;
        m_tel.rollRad = att.roll;
        m_tel.pitchRad = att.pitch;
        m_tel.yawRad = att.yaw;
        break;
    }

    case MAVLINK_MSG_ID_DISTANCE_SENSOR: {
        mavlink_distance_sensor_t ds{};
        mavlink_msg_distance_sensor_decode(&msg, &ds);
        m_tel.hasRangefinder = true;
        m_tel.rangefinderM = ds.current_distance * 0.01f;
        break;
    }

    case MAVLINK_MSG_ID_GPS_RAW_INT: {
        mavlink_gps_raw_int_t gps{};
        mavlink_msg_gps_raw_int_decode(&msg, &gps);
        m_tel.gpsFixType = gps.fix_type;
        m_tel.gpsSatellites = gps.satellites_visible;
        break;
    }

    case MAVLINK_MSG_ID_EKF_STATUS_REPORT: {
        mavlink_ekf_status_report_t ekf{};
        mavlink_msg_ekf_status_report_decode(&msg, &ekf);
        m_tel.ekfHorizAbs = (ekf.flags & EKF_POS_HORIZ_ABS) != 0;
        break;
    }

    case MAVLINK_MSG_ID_STATUSTEXT: {
        mavlink_statustext_t st{};
        mavlink_msg_statustext_decode(&msg, &st);
        const QString text = QString::fromLatin1(st.text, strnlen(st.text, sizeof(st.text))).trimmed();
        if (!text.isEmpty()) {
            emit statusTextReceived(st.severity, text);
        }
        break;
    }

    case MAVLINK_MSG_ID_PARAM_VALUE: {
        mavlink_param_value_t pv{};
        mavlink_msg_param_value_decode(&msg, &pv);
        const QString pid = QString::fromLatin1(pv.param_id, strnlen(pv.param_id, sizeof(pv.param_id))).trimmed();
        emit paramValueReceived(pid, pv.param_value);
        break;
    }

    default:
        break;
    }
}

void MavlinkNode::sendRawMessage(const mavlink_message_t &msg) {
    if (!m_tel.hasAutopilot || m_remoteAddr.isNull() || m_remotePort == 0) {
        return;
    }
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    m_socket->writeDatagram(reinterpret_cast<const char *>(buf), len, m_remoteAddr, m_remotePort);
}

void MavlinkNode::onCompanionHeartbeatTick() {
    if (!m_tel.hasAutopilot) {
        return;
    }
    mavlink_message_t msg{};
    mavlink_msg_heartbeat_pack(
        kCompanionSysId,
        kCompanionCompId,
        &msg,
        MAV_TYPE_ONBOARD_CONTROLLER,
        MAV_AUTOPILOT_INVALID,
        0,
        0,
        MAV_STATE_ACTIVE);
    sendRawMessage(msg);
}

void MavlinkNode::sendCommandLong(uint16_t command,
                                  float p1, float p2, float p3, float p4,
                                  float p5, float p6, float p7) {
    mavlink_message_t msg{};
    mavlink_msg_command_long_pack(
        kCompanionSysId,
        kCompanionCompId,
        &msg,
        m_tel.sysId,
        m_tel.compId,
        command,
        0,
        p1, p2, p3, p4, p5, p6, p7);
    sendRawMessage(msg);
}

void MavlinkNode::requestTelemetryStreams() {
    // 20 Hz (50_000 us) cho vị trí & góc nghiêng; 10 Hz (100_000 us) cho GPS, EKF, Rangefinder
    sendCommandLong(MAV_CMD_SET_MESSAGE_INTERVAL, static_cast<float>(MAVLINK_MSG_ID_LOCAL_POSITION_NED), 50000.0f);
    sendCommandLong(MAV_CMD_SET_MESSAGE_INTERVAL, static_cast<float>(MAVLINK_MSG_ID_ATTITUDE), 50000.0f);
    sendCommandLong(MAV_CMD_SET_MESSAGE_INTERVAL, static_cast<float>(MAVLINK_MSG_ID_GPS_RAW_INT), 100000.0f);
    sendCommandLong(MAV_CMD_SET_MESSAGE_INTERVAL, static_cast<float>(MAVLINK_MSG_ID_EKF_STATUS_REPORT), 100000.0f);
    sendCommandLong(MAV_CMD_SET_MESSAGE_INTERVAL, static_cast<float>(MAVLINK_MSG_ID_DISTANCE_SENSOR), 100000.0f);
}

void MavlinkNode::sendSetMode(uint32_t customMode) {
    sendCommandLong(
        MAV_CMD_DO_SET_MODE,
        static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED),
        static_cast<float>(customMode));
}

void MavlinkNode::sendArm(bool arm) {
    sendCommandLong(MAV_CMD_COMPONENT_ARM_DISARM, arm ? 1.0f : 0.0f);
}

void MavlinkNode::sendTakeoff(float altM) {
    sendCommandLong(MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, altM);
}

void MavlinkNode::sendPositionSetpointLocalNed(float northM, float eastM, float downM) {
    mavlink_message_t msg{};
    mavlink_msg_set_position_target_local_ned_pack(
        kCompanionSysId,
        kCompanionCompId,
        &msg,
        static_cast<uint32_t>(m_bootTimer.elapsed()),
        m_tel.sysId,
        m_tel.compId,
        MAV_FRAME_LOCAL_NED,
        kTypeMaskPosAndYaw,
        northM, eastM, downM,
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f, 0.0f,
        0.0f, 0.0f); // yaw = 0.0 rad (giữ mũi Drone hướng chính Bắc)
    sendRawMessage(msg);
}

void MavlinkNode::sendParamSet(const QString &paramId, float value) {
    char idBuf[16] = {0};
    const QByteArray raw = paramId.toLatin1();
    std::memcpy(idBuf, raw.constData(), std::min<size_t>(raw.size(), sizeof(idBuf)));

    mavlink_message_t msg{};
    mavlink_msg_param_set_pack(
        kCompanionSysId,
        kCompanionCompId,
        &msg,
        m_tel.sysId,
        m_tel.compId,
        idBuf,
        value,
        MAV_PARAM_TYPE_REAL32);
    sendRawMessage(msg);
}

void MavlinkNode::sendLandingTargetBodyFRD(const TargetBodyFRD &target) {
    if (!target.valid || target.distanceM <= 1e-4f) {
        return;
    }

    // Điền kèm góc lệch tương đương (rad) phòng trường hợp GCS hiển thị,
    // nhưng bật position_valid = 1 để ArduPilot ưu tiên dùng tọa độ 3D (x, y, z) & distance > 0
    const float safeZ = std::max(target.zDownM, 0.05f);
    const float angleX = std::atan2(target.yRightM, safeZ);
    const float angleY = -std::atan2(target.xFwdM, safeZ);
    const float qIdentity[4] = {1.0f, 0.0f, 0.0f, 0.0f};

    mavlink_message_t msg{};
    mavlink_msg_landing_target_pack(
        kCompanionSysId,
        kCompanionCompId,
        &msg,
        target.timestampUsec > 0 ? target.timestampUsec : bootTimeUsec(),
        0,                                      // target_num = 0
        MAV_FRAME_BODY_FRD,                     // BẮT BUỘC: MAV_FRAME_BODY_FRD (12)
        angleX,
        angleY,
        target.distanceM,                       // BẮT BUỘC > 0 khi position_valid = 1
        0.0f,                                   // size_x
        0.0f,                                   // size_y
        target.xFwdM,                           // X (Forward, mét)
        target.yRightM,                         // Y (Right, mét)
        target.zDownM,                          // Z (Down, mét)
        qIdentity,                              // q
        LANDING_TARGET_TYPE_VISION_FIDUCIAL,    // type
        1                                       // position_valid = 1 (MAVLink 2 extension)
    );
    sendRawMessage(msg);
    ++m_landingTargetTxCount;
}

QString MavlinkNode::modeName(uint32_t customMode) {
    switch (customMode) {
    case kModeStabilize: return "STABILIZE";
    case kModeGuided:    return "GUIDED";
    case kModeRtl:       return "RTL";
    case kModeLand:      return "LAND";
    default:             return QString("MODE_%1").arg(customMode);
    }
}

QString MavlinkNode::commandName(uint16_t cmdId) {
    switch (cmdId) {
    case MAV_CMD_DO_SET_MODE:          return "MAV_CMD_DO_SET_MODE";
    case MAV_CMD_COMPONENT_ARM_DISARM: return "MAV_CMD_COMPONENT_ARM_DISARM";
    case MAV_CMD_NAV_TAKEOFF:          return "MAV_CMD_NAV_TAKEOFF";
    case MAV_CMD_SET_MESSAGE_INTERVAL: return "MAV_CMD_SET_MESSAGE_INTERVAL";
    default:                           return QString("CMD_%1").arg(cmdId);
    }
}

QString MavlinkNode::ackResultName(uint8_t result) {
    switch (result) {
    case MAV_RESULT_ACCEPTED:             return "ACCEPTED";
    case MAV_RESULT_TEMPORARILY_REJECTED: return "TEMP_REJECTED";
    case MAV_RESULT_DENIED:               return "DENIED";
    case MAV_RESULT_UNSUPPORTED:          return "UNSUPPORTED";
    case MAV_RESULT_FAILED:               return "FAILED";
    case MAV_RESULT_IN_PROGRESS:          return "IN_PROGRESS";
    default:                              return QString("RESULT_%1").arg(result);
    }
}

} // namespace precland
