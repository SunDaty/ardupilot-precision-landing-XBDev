#pragma once

#include <QElapsedTimer>
#include <QFile>
#include <QHostAddress>
#include <QObject>
#include <QString>
#include <QTextStream>
#include <QTimer>
#include <QUdpSocket>

#include <ardupilotmega/mavlink.h>

struct MissionConfig {
    quint16 listenPort = 14551;
    float targetAltM = 10.0f;
    float posNorthOffsetM = 15.0f;
    float posToleranceM = 1.0f;
    float velEastMps = 3.0f;
    double velStreamDurationSec = 5.0;
    double stopObserveDurationSec = 7.0;
    double heartbeatTimeoutSec = 5.0;
    double stageTimeoutSec = 60.0;
    QString logFilePath;
};

class MavlinkOffboardApp : public QObject {
    Q_OBJECT

public:
    explicit MavlinkOffboardApp(const MissionConfig &cfg, QObject *parent = nullptr);
    ~MavlinkOffboardApp() override;

    bool start();

private slots:
    void onReadyRead();
    void onHeartbeatTick();
    void onControlTick();
    void onTelemetryLogTick();

private:
    enum class State {
        WAIT_HEARTBEAT,
        WAIT_EKF_READY,
        SET_MODE_GUIDED,
        ARM_MOTORS,
        TAKEOFF,
        SETPOINT_POSITION,
        SETPOINT_VELOCITY,
        STOP_VELOCITY_OBSERVE,
        SET_MODE_LAND,
        WAIT_LAND_DISARM,
        DONE
    };

    void enterState(State nextState);
    void logLine(const QString &level, const QString &message);
    void failAndExit(const QString &reason);

    void handleMavlinkMessage(const mavlink_message_t &msg);
    void sendMavlinkMessage(const mavlink_message_t &msg);

    void sendCompanionHeartbeat();
    void requestTelemetryStreams();
    void sendCommandLong(uint16_t command,
                         float p1 = 0.0f, float p2 = 0.0f, float p3 = 0.0f, float p4 = 0.0f,
                         float p5 = 0.0f, float p6 = 0.0f, float p7 = 0.0f);
    void sendSetModeCommand(uint32_t customMode);
    void sendPositionSetpointLocalNed(float xNorth, float yEast, float zDown);
    void sendVelocitySetpointLocalNed(float vxNorth, float vyEast, float vzDown);

    static QString modeName(uint32_t customMode);
    static QString commandName(uint16_t cmdId);
    static QString ackResultName(uint8_t result);

    MissionConfig m_cfg;
    QUdpSocket *m_socket = nullptr;
    QTimer *m_heartbeatTimer = nullptr;
    QTimer *m_controlTimer = nullptr;
    QTimer *m_telemetryLogTimer = nullptr;

    QFile m_logFile;
    QTextStream m_logStream;

    QElapsedTimer m_bootTimer;
    QElapsedTimer m_stageTimer;
    QElapsedTimer m_lastHeartbeatRx;
    QElapsedTimer m_lastCommandTx;

    State m_state = State::WAIT_HEARTBEAT;

    // Định danh của app C++/Qt (Companion Computer)
    static constexpr uint8_t kMySysId = 255;
    static constexpr uint8_t kMyCompId = MAV_COMP_ID_ONBOARD_COMPUTER; // 191

    // Định danh và địa chỉ UDP của Autopilot (SITL)
    uint8_t m_targetSysId = 0;
    uint8_t m_targetCompId = 0;
    QHostAddress m_remoteAddr;
    quint16 m_remotePort = 0;
    bool m_hasAutopilot = false;

    mavlink_status_t m_rxStatus{};

    // Trạng thái Telemetry cập nhật liên tục từ SITL
    uint32_t m_currentMode = 0;
    bool m_isArmed = false;
    uint8_t m_gpsFixType = 0;
    uint8_t m_gpsSatellites = 0;
    bool m_ekfHorizAbs = false;

    bool m_hasLocalPos = false;
    float m_localX = 0.0f;
    float m_localY = 0.0f;
    float m_localZ = 0.0f;
    float m_localVx = 0.0f;
    float m_localVy = 0.0f;
    float m_localVz = 0.0f;

    // Điểm gốc lúc hoàn thành Takeoff & thống kê kiểm chứng
    float m_originX = 0.0f;
    float m_originY = 0.0f;
    float m_posTargetX = 0.0f;
    float m_posTargetY = 0.0f;
    float m_posTargetZ = 0.0f;

    float m_peakVelEast = 0.0f;
    float m_velAtStopMps = 0.0f;
    float m_minSpeedAfterStopMps = 999.0f;
    double m_timeToStopSec = -1.0;

    int m_ackCount = 0;
    bool m_takeoffSent = false;
};
