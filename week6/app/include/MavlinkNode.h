#pragma once

#include "Types.h"

#include <QElapsedTimer>
#include <QHostAddress>
#include <QObject>
#include <QString>
#include <QTimer>
#include <QUdpSocket>

#include <ardupilotmega/mavlink.h>

namespace precland {

class MavlinkNode : public QObject {
    Q_OBJECT

public:
    explicit MavlinkNode(QObject *parent = nullptr);

    bool startListening(quint16 port, QString *errOut = nullptr);

    const VehicleTelemetry &telemetry() const { return m_tel; }
    double secondsSinceLastHeartbeat() const;
    uint64_t bootTimeUsec() const;
    int landingTargetSentCount() const { return m_landingTargetTxCount; }

    void requestTelemetryStreams();
    void sendSetMode(uint32_t customMode);
    void sendArm(bool arm);
    void sendTakeoff(float altM);
    void sendPositionSetpointLocalNed(float northM, float eastM, float downM, float yawRad = 0.0f);
    void sendParamSet(const QString &paramId, float value);
    void sendLandingTargetBodyFRD(const TargetBodyFRD &target);

    static QString modeName(uint32_t customMode);
    static QString commandName(uint16_t cmdId);
    static QString ackResultName(uint8_t result);

signals:
    void autopilotConnected(uint8_t sysId, uint8_t compId, const QString &addrPort);
    void modeChanged(uint32_t oldMode, uint32_t newMode);
    void armedChanged(bool armed);
    void commandAckReceived(uint16_t command, uint8_t result);
    void statusTextReceived(uint8_t severity, const QString &text);
    void paramValueReceived(const QString &paramId, float value);

private slots:
    void onReadyRead();
    void onCompanionHeartbeatTick();

private:
    void handleMessage(const mavlink_message_t &msg);
    void sendRawMessage(const mavlink_message_t &msg);
    void sendCommandLong(uint16_t command,
                         float p1 = 0.0f, float p2 = 0.0f, float p3 = 0.0f, float p4 = 0.0f,
                         float p5 = 0.0f, float p6 = 0.0f, float p7 = 0.0f);

    static constexpr uint8_t kCompanionSysId  = 255;
    static constexpr uint8_t kCompanionCompId = MAV_COMP_ID_ONBOARD_COMPUTER; // 191

    QUdpSocket *m_socket = nullptr;
    QTimer *m_hbTimer = nullptr;

    QElapsedTimer m_bootTimer;
    QElapsedTimer m_lastHbRxTimer;

    QHostAddress m_remoteAddr;
    quint16 m_remotePort = 0;
    mavlink_status_t m_rxStatus{};

    VehicleTelemetry m_tel;
    int m_landingTargetTxCount = 0;
};

} // namespace precland
