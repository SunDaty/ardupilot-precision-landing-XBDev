#include "LuaMonitorApp.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QNetworkDatagram>

#include <cstring>
#include <iostream>

LuaMonitorApp::LuaMonitorApp(const MonitorConfig &cfg, QObject *parent)
    : QObject(parent),
      m_cfg(cfg),
      m_socket(new QUdpSocket(this)),
      m_timer(new QTimer(this)) {
    connect(m_socket, &QUdpSocket::readyRead, this, &LuaMonitorApp::onReadyRead);
    connect(m_timer, &QTimer::timeout, this, &LuaMonitorApp::onTick);
}

LuaMonitorApp::~LuaMonitorApp() {
    if (m_logFile.isOpen()) {
        m_logStream.flush();
        m_logFile.close();
    }
}

bool LuaMonitorApp::start() {
    if (!m_cfg.logFilePath.isEmpty()) {
        QFileInfo fi(m_cfg.logFilePath);
        QDir().mkpath(fi.absolutePath());
        m_logFile.setFileName(m_cfg.logFilePath);
        if (m_logFile.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
            m_logStream.setDevice(&m_logFile);
        }
    }

    m_elapsed.start();

    logLine("INFO", "======================================================================");
    logLine("INFO", " ỨNG DỤNG GIÁM SÁT C++/Qt CHO LUA SCRIPTING TUẦN 4 (CHỈ LẮNG NGHE)");
    logLine("INFO", QString(" UDP Port=%1 | Qt=%2 | Không gửi lệnh bay — 100%% do Lua điều khiển")
                        .arg(m_cfg.listenPort)
                        .arg(QT_VERSION_STR));
    logLine("INFO", "======================================================================");

    if (!m_socket->bind(QHostAddress::AnyIPv4, m_cfg.listenPort)) {
        logLine("ERROR", QString("Không thể bind UDP port %1: %2").arg(m_cfg.listenPort).arg(m_socket->errorString()));
        return false;
    }

    m_timer->start(1000);
    return true;
}

void LuaMonitorApp::logLine(const QString &level, const QString &message) {
    const QString ts = QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss.zzz");
    const QString line = QString("[%1] [%2] %3").arg(ts, level, message);
    std::cout << line.toStdString() << std::endl;
    if (m_logFile.isOpen()) {
        m_logStream << line << "\n";
        m_logStream.flush();
    }
}

void LuaMonitorApp::onReadyRead() {
    while (m_socket->hasPendingDatagrams()) {
        const QNetworkDatagram dg = m_socket->receiveDatagram();
        const QByteArray payload = dg.data();
        mavlink_message_t msg{};

        for (int i = 0; i < payload.size(); ++i) {
            const uint8_t b = static_cast<uint8_t>(payload.at(i));
            if (mavlink_parse_char(MAVLINK_COMM_0, b, &msg, &m_rxStatus)) {
                if (msg.msgid == MAVLINK_MSG_ID_HEARTBEAT && !m_hasAutopilot) {
                    mavlink_heartbeat_t hb{};
                    mavlink_msg_heartbeat_decode(&msg, &hb);
                    if (hb.type != MAV_TYPE_GCS) {
                        m_hasAutopilot = true;
                        m_targetSysId = msg.sysid;
                        m_targetCompId = msg.compid;
                        m_remoteAddr = dg.senderAddress();
                        m_remotePort = static_cast<quint16>(dg.senderPort());
                        logLine("INFO", QString("[HEARTBEAT] Đã kết nối SITL tại %1:%2 (sys=%3, comp=%4)")
                                            .arg(m_remoteAddr.toString())
                                            .arg(m_remotePort)
                                            .arg(m_targetSysId)
                                            .arg(m_targetCompId));
                        requestStreamsAndApplyParams();
                    }
                }
                handleMessage(msg);
            }
        }
    }
}

void LuaMonitorApp::sendMessage(const mavlink_message_t &msg) {
    if (!m_hasAutopilot) {
        return;
    }
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    m_socket->writeDatagram(reinterpret_cast<const char *>(buf), len, m_remoteAddr, m_remotePort);
}

void LuaMonitorApp::requestStreamsAndApplyParams() {
    // Chỉ yêu cầu luồng vị trí LOCAL_POSITION_NED ở 10 Hz để đo độ cao & quãng đường thực tế
    mavlink_message_t msg{};
    mavlink_msg_command_long_pack(255, MAV_COMP_ID_ONBOARD_COMPUTER, &msg,
                                  m_targetSysId, m_targetCompId,
                                  MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                  static_cast<float>(MAVLINK_MSG_ID_LOCAL_POSITION_NED),
                                  100000.0f, 0, 0, 0, 0, 0);
    sendMessage(msg);

    for (const auto &kv : m_cfg.paramOverrides) {
        char nameBuf[16] = {0};
        const QByteArray utf = kv.first.toLatin1();
        std::memcpy(nameBuf, utf.constData(), std::min<size_t>(utf.size(), sizeof(nameBuf)));
        mavlink_message_t pmsg{};
        mavlink_msg_param_set_pack(255, MAV_COMP_ID_ONBOARD_COMPUTER, &pmsg,
                                   m_targetSysId, m_targetCompId,
                                   nameBuf, kv.second, MAV_PARAM_TYPE_REAL32);
        sendMessage(pmsg);
        logLine("PARAM_SET", QString("Gửi MAVLink PARAM_SET: %1 = %2").arg(kv.first).arg(kv.second, 0, 'f', 2));
    }
}

void LuaMonitorApp::handleMessage(const mavlink_message_t &msg) {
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
        const bool armedNow = (hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
        if (!m_hasModeInit) {
            m_hasModeInit = true;
            m_currentMode = hb.custom_mode;
            m_isArmed = armedNow;
            logLine("HEARTBEAT", QString("Trạng thái ban đầu: mode=%1 (%2), armed=%3")
                                     .arg(modeName(m_currentMode))
                                     .arg(m_currentMode)
                                     .arg(m_isArmed ? "TRUE" : "FALSE"));
        } else {
            if (hb.custom_mode != m_currentMode) {
                logLine("HEARTBEAT", QString("Lua tự chuyển mode: %1 (%2) -> %3 (%4)")
                                         .arg(modeName(m_currentMode))
                                         .arg(m_currentMode)
                                         .arg(modeName(hb.custom_mode))
                                         .arg(hb.custom_mode));
                m_currentMode = hb.custom_mode;
            }
            if (armedNow != m_isArmed) {
                logLine("HEARTBEAT", QString("Trạng thái Arm thay đổi: %1")
                                         .arg(armedNow ? "ARMED" : "DISARMED"));
                m_isArmed = armedNow;
            }
        }
        break;
    }

    case MAVLINK_MSG_ID_STATUSTEXT: {
        mavlink_statustext_t st{};
        mavlink_msg_statustext_decode(&msg, &st);
        const QString text = QString::fromLatin1(st.text, strnlen(st.text, sizeof(st.text))).trimmed();
        if (!text.isEmpty()) {
            const QString tag = text.contains("[XB_LUA]") || text.contains("Lua:") ? "LUA_GCS" : "SITL";
            logLine(tag, text);
            if (text.contains("[XB_LUA] Loaded")) {
                m_sawLuaLoaded = true;
            }
            if (text.contains("[XB_LUA] MISSION COMPLETE")) {
                m_luaMissionComplete = true;
                m_luaSummaryLine = text;
            }
        }
        break;
    }

    case MAVLINK_MSG_ID_PARAM_VALUE: {
        mavlink_param_value_t pv{};
        mavlink_msg_param_value_decode(&msg, &pv);
        const QString pname = QString::fromLatin1(pv.param_id, strnlen(pv.param_id, sizeof(pv.param_id))).trimmed();
        if (pname.startsWith("XB_") || pname.startsWith("SCR_")) {
            logLine("PARAM_VALUE", QString("SITL xác nhận tham số: %1 = %2").arg(pname).arg(pv.param_value, 0, 'f', 2));
        }
        break;
    }

    case MAVLINK_MSG_ID_LOCAL_POSITION_NED: {
        mavlink_local_position_ned_t pos{};
        mavlink_msg_local_position_ned_decode(&msg, &pos);
        m_localX = pos.x;
        m_localY = pos.y;
        m_localZ = pos.z;
        const float alt = -pos.z;
        if (alt > m_maxAltM) {
            m_maxAltM = alt;
        }
        if (pos.x > m_maxNorthM) {
            m_maxNorthM = pos.x;
        }
        break;
    }

    default:
        break;
    }
}

void LuaMonitorApp::onTick() {
    const double sec = m_elapsed.elapsed() / 1000.0;

    if (m_hasAutopilot) {
        // Gửi heartbeat giữ kết nối GCS/Monitor
        mavlink_message_t hb{};
        mavlink_msg_heartbeat_pack(255, MAV_COMP_ID_ONBOARD_COMPUTER, &hb,
                                   MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
        sendMessage(hb);

        static int tick = 0;
        if (++tick % 3 == 0 && m_isArmed) {
            logLine("TELEMETRY", QString("[Mode=%1 | Armed=TRUE] Pos=(X=%2 m, Y=%3 m, Alt=%4 m) | Peak=(MaxX=%5 m, MaxAlt=%6 m)")
                                     .arg(modeName(m_currentMode))
                                     .arg(m_localX, 0, 'f', 2)
                                     .arg(m_localY, 0, 'f', 2)
                                     .arg(-m_localZ, 0, 'f', 2)
                                     .arg(m_maxNorthM, 0, 'f', 2)
                                     .arg(m_maxAltM, 0, 'f', 2));
        }
    }

    if (m_luaMissionComplete && !m_isArmed) {
        logLine("INFO", "======================================================================");
        logLine("INFO", QString(" XÁC NHẬN TỪ APP Qt: LUA SCRIPT ĐÃ TỰ HOÀN THÀNH NHIỆM VỤ (%1 s)").arg(sec, 0, 'f', 1));
        logLine("INFO", QString(" Thông báo Lua : %1").arg(m_luaSummaryLine));
        logLine("INFO", QString(" Đo đạc thực tế: Độ cao cực đại MaxAlt = %1 m | Quãng đường Bắc cực đại MaxNorthX = %2 m")
                            .arg(m_maxAltM, 0, 'f', 2)
                            .arg(m_maxNorthM, 0, 'f', 2));
        logLine("INFO", "======================================================================");
        m_timer->stop();
        QCoreApplication::exit(0);
        return;
    }

    if (sec > m_cfg.maxDurationSec) {
        logLine("ERROR", QString("Quá thời gian giám sát (%1 s) mà Lua chưa hoàn thành!").arg(m_cfg.maxDurationSec, 0, 'f', 1));
        m_timer->stop();
        QCoreApplication::exit(1);
    }
}

QString LuaMonitorApp::modeName(uint32_t customMode) {
    switch (customMode) {
    case 0: return "STABILIZE";
    case 4: return "GUIDED";
    case 6: return "RTL";
    case 9: return "LAND";
    default: return QString("MODE_%1").arg(customMode);
    }
}
