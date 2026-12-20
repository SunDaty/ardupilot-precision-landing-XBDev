#pragma once

#include <QElapsedTimer>
#include <QFile>
#include <QHostAddress>
#include <QObject>
#include <QPair>
#include <QString>
#include <QTextStream>
#include <QTimer>
#include <QUdpSocket>
#include <QVector>

#include <ardupilotmega/mavlink.h>

struct MonitorConfig {
    quint16 listenPort = 14551;
    double maxDurationSec = 180.0;
    QString logFilePath;
    QVector<QPair<QString, float>> paramOverrides; // Tùy chọn đổi tham số qua MAVLink PARAM_SET
};

class LuaMonitorApp : public QObject {
    Q_OBJECT

public:
    explicit LuaMonitorApp(const MonitorConfig &cfg, QObject *parent = nullptr);
    ~LuaMonitorApp() override;

    bool start();

private slots:
    void onReadyRead();
    void onTick();

private:
    void logLine(const QString &level, const QString &message);
    void handleMessage(const mavlink_message_t &msg);
    void sendMessage(const mavlink_message_t &msg);
    void requestStreamsAndApplyParams();
    static QString modeName(uint32_t customMode);

    MonitorConfig m_cfg;
    QUdpSocket *m_socket = nullptr;
    QTimer *m_timer = nullptr;

    QFile m_logFile;
    QTextStream m_logStream;
    QElapsedTimer m_elapsed;
    mavlink_status_t m_rxStatus{};

    bool m_hasAutopilot = false;
    uint8_t m_targetSysId = 0;
    uint8_t m_targetCompId = 0;
    QHostAddress m_remoteAddr;
    quint16 m_remotePort = 0;

    uint32_t m_currentMode = 0;
    bool m_isArmed = false;
    bool m_hasModeInit = false;

    float m_localX = 0.0f;
    float m_localY = 0.0f;
    float m_localZ = 0.0f;
    float m_maxAltM = 0.0f;
    float m_maxNorthM = 0.0f;

    bool m_sawLuaLoaded = false;
    bool m_luaMissionComplete = false;
    QString m_luaSummaryLine;
};
