#include "LuaMonitorApp.h"

#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QCoreApplication>

int main(int argc, char *argv[]) {
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName("qt_lua_monitor");
    QCoreApplication::setApplicationVersion("1.0.0");

    QCommandLineParser parser;
    parser.setApplicationDescription("Tuần 4 XB Dev: App C++/Qt giám sát và xác nhận hành vi Lua trên ArduCopter SITL");
    parser.addHelpOption();
    parser.addVersionOption();

    QCommandLineOption portOpt("port", "Cổng UDP lắng nghe MAVLink (mặc định: 14551)", "port", "14551");
    QCommandLineOption logOpt("log-file", "Đường dẫn file log đầu ra", "path", "/home/nxd/INTERN_TERM/week4/logs/lua_monitor.log");

    parser.addOptions({portOpt, logOpt});
    parser.process(app);

    MonitorConfig cfg;
    cfg.listenPort = static_cast<quint16>(parser.value(portOpt).toUInt());
    cfg.logFilePath = parser.value(logOpt);

    LuaMonitorApp monitor(cfg);
    if (!monitor.start()) {
        return 1;
    }
    return app.exec();
}
