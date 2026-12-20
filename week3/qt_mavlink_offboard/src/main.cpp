#include "MavlinkOffboardApp.h"

#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QCoreApplication>

int main(int argc, char *argv[]) {
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName("qt_mavlink_offboard");
    QCoreApplication::setApplicationVersion("1.0.0");

    QCommandLineParser parser;
    parser.setApplicationDescription("Tuần 3 XB Dev: App console C++/Qt điều khiển ArduCopter SITL qua MAVLink 2");
    parser.addHelpOption();
    parser.addVersionOption();

    QCommandLineOption portOpt("port", "Cổng UDP lắng nghe MAVLink từ SITL (mặc định: 14551)", "port", "14551");
    QCommandLineOption altOpt("alt", "Độ cao takeoff (m, mặc định: 10.0)", "meters", "10.0");
    QCommandLineOption posNorthOpt("pos-north", "Khoảng cách setpoint vị trí về phía Bắc (m, mặc định: 15.0)", "meters", "15.0");
    QCommandLineOption velEastOpt("vel-east", "Vận tốc setpoint về phía Đông (m/s, mặc định: 3.0)", "mps", "3.0");
    QCommandLineOption velDurOpt("vel-duration", "Thời gian gửi luồng vận tốc (s, mặc định: 5.0)", "sec", "5.0");
    QCommandLineOption stopObsOpt("stop-observe", "Thời gian quan sát sau khi dừng luồng vận tốc (s, mặc định: 7.0)", "sec", "7.0");
    QCommandLineOption logOpt("log-file", "Đường dẫn file log đầu ra", "path", "/home/nxd/INTERN_TERM/week3/logs/qt_mavlink_sample.log");

    parser.addOptions({portOpt, altOpt, posNorthOpt, velEastOpt, velDurOpt, stopObsOpt, logOpt});
    parser.process(app);

    MissionConfig cfg;
    cfg.listenPort = static_cast<quint16>(parser.value(portOpt).toUInt());
    cfg.targetAltM = parser.value(altOpt).toFloat();
    cfg.posNorthOffsetM = parser.value(posNorthOpt).toFloat();
    cfg.velEastMps = parser.value(velEastOpt).toFloat();
    cfg.velStreamDurationSec = parser.value(velDurOpt).toDouble();
    cfg.stopObserveDurationSec = parser.value(stopObsOpt).toDouble();
    cfg.logFilePath = parser.value(logOpt);

    MavlinkOffboardApp controller(cfg);
    if (!controller.start()) {
        return 1;
    }

    return app.exec();
}
