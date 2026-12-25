#include "PrecLandController.h"

#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QCoreApplication>

int main(int argc, char *argv[]) {
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName("week6_precland_app");
    QCoreApplication::setApplicationVersion("2.0.0");

    QCommandLineParser parser;
    parser.setApplicationDescription("XB Dev Tuần 6 — Precision Landing Vision App (OpenCV AprilTag + Gazebo Sim 8)");
    parser.addHelpOption();
    parser.addVersionOption();

    QCommandLineOption modeOpt("mode", "Chế độ chạy: video | gazebo", "mode", "gazebo");
    QCommandLineOption caseOpt("case-name", "Tên ca kiểm thử ghi vào log/CSV", "name", "week6_case");
    QCommandLineOption portOpt("port", "Cổng UDP lắng nghe MAVLink 2 (mặc định: 14551)", "port", "14551");
    QCommandLineOption altOpt("alt", "Độ cao cất cánh & bắt đầu hạ cánh (m, mặc định: 5.0)", "m", "5.0");
    QCommandLineOption startNOpt("start-north", "Tọa độ Bắc (N) của Drone trước khi LAND (m)", "m", "-1.8");
    QCommandLineOption startEOpt("start-east", "Tọa độ Đông (E) của Drone trước khi LAND (m)", "m", "1.5");
    QCommandLineOption padNOpt("pad-north", "Tọa độ Bắc (N) của tâm bàn đáp (m)", "m", "0.0");
    QCommandLineOption padEOpt("pad-east", "Tọa độ Đông (E) của tâm bàn đáp (m)", "m", "0.0");
    QCommandLineOption cutAltOpt("cut-target-alt", "Độ cao cắt luồng LANDING_TARGET (<0 là không cắt)", "m", "-1.0");
    QCommandLineOption strictOpt("plnd-strict", "Ghi đè tham số PLND_STRICT (0, 1, 2; -1 là giữ mặc định)", "val", "-1");
    QCommandLineOption yawAlignOpt("yaw-align-alt", "Độ cao khóa góc Yaw theo tag trong GUIDED (<0: tắt, 0: khóa ngay trước LAND, >0: hạ tới độ cao này rồi khóa Yaw)", "m", "-1.0");
    QCommandLineOption stageTimeoutOpt("stage-timeout", "Thời gian chờ tối đa mỗi chặng (s, mặc định: 150)", "sec", "150.0");
    QCommandLineOption visionCfgOpt("vision-config", "Đường dẫn camera_and_tag.yaml", "path",
                                    "/home/nxd/INTERN_TERM/week6/config/camera_and_tag.yaml");
    QCommandLineOption videoOpt("video-file", "Đường dẫn file video mẫu (.avi/.mp4) cho --mode video", "path", "");
    QCommandLineOption snapshotOpt("save-snapshot", "Lưu 1 ảnh debug overlay PNG minh họa", "path", "");
    QCommandLineOption guiOpt("gui", "Mở cửa sổ cv::imshow để quan sát nhận diện AprilTag");
    QCommandLineOption logOpt("log-file", "Đường dẫn file log chi tiết", "path", "");
    QCommandLineOption csvOpt("csv-summary", "Đường dẫn file CSV tổng hợp kết quả", "path", "");

    parser.addOptions({
        modeOpt, caseOpt, portOpt, altOpt,
        startNOpt, startEOpt, padNOpt, padEOpt,
        cutAltOpt, strictOpt, yawAlignOpt, stageTimeoutOpt,
        visionCfgOpt, videoOpt, snapshotOpt, guiOpt,
        logOpt, csvOpt
    });
    parser.process(app);

    precland::RunConfig cfg;
    cfg.mode               = parser.value(modeOpt).trimmed().toLower();
    cfg.caseName           = parser.value(caseOpt).trimmed();
    cfg.listenPort         = static_cast<quint16>(parser.value(portOpt).toUInt());
    cfg.takeoffAltM        = parser.value(altOpt).toFloat();
    cfg.startNorthM        = parser.value(startNOpt).toFloat();
    cfg.startEastM         = parser.value(startEOpt).toFloat();
    cfg.padNorthM          = parser.value(padNOpt).toFloat();
    cfg.padEastM           = parser.value(padEOpt).toFloat();
    cfg.cutTargetAltM      = parser.value(cutAltOpt).toFloat();
    cfg.plndStrictOverride = parser.value(strictOpt).toInt();
    cfg.yawAlignAltM       = parser.value(yawAlignOpt).toFloat();
    cfg.stageTimeoutSec    = parser.value(stageTimeoutOpt).toDouble();
    cfg.visionConfigPath   = parser.value(visionCfgOpt);
    cfg.videoFilePath      = parser.value(videoOpt);
    cfg.saveSnapshotPath   = parser.value(snapshotOpt);
    cfg.headless           = !parser.isSet(guiOpt);
    cfg.logFilePath        = parser.value(logOpt);
    cfg.csvSummaryPath     = parser.value(csvOpt);

    precland::PrecLandController controller(cfg);
    if (!controller.start()) {
        return 1;
    }
    return app.exec();
}
