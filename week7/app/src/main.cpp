#include "PrecLandController.h"

#include <QCommandLineOption>
#include <QCommandLineParser>
#include <QCoreApplication>

#include <csignal>
#include <cstdlib>
#include <iostream>

namespace {
void handleSignal(int) {
    QCoreApplication::quit();
}

bool hasDisplayEnv() {
    const char *disp = std::getenv("DISPLAY");
    const char *wayland = std::getenv("WAYLAND_DISPLAY");
    return (disp && disp[0] != '\0') || (wayland && wayland[0] != '\0');
}
} // namespace

int main(int argc, char *argv[]) {
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName("wing_vision_app");
    QCoreApplication::setApplicationVersion("1.0.0");

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    QCommandLineParser parser;
    parser.setApplicationDescription(
        "Tuần 7 (week7) — Nhận diện ArUco/AprilTag & Điều khiển Gazebo (webcam | gazebo | video)");
    parser.addHelpOption();
    parser.addVersionOption();

    // Các cờ cốt lõi (giữ đầy đủ cờ nhận diện ArUco/AprilTag, luôn bật cửa sổ khi có DISPLAY)
    QCommandLineOption sourceOpt("source", "Nguồn ảnh: webcam | gazebo | video", "src", "gazebo");
    QCommandLineOption camOpt("cam", "Chỉ số webcam /dev/video<index> (mặc định: 0)", "index", "0");
    QCommandLineOption calibOpt("calib", "Đường dẫn file nội tại webcam_calib*.yaml", "path", "");
    QCommandLineOption visionCfgOpt("vision-config", "Đường dẫn YAML cấu hình camera & tag", "path",
                                    "/home/nxd/INTERN_TERM/week7/config/camera_and_tag.yaml");
    QCommandLineOption videoOpt("video-file", "Đường dẫn file video mẫu (.avi/.mp4) cho --source video", "path", "");

    // Cờ nhận diện ArUco / AprilTag
    QCommandLineOption dictOpt("dict", "Từ điển marker: aruco_6x6_50 | aruco_4x4_50 | apriltag_36h11", "name", "");
    QCommandLineOption targetIdOpt("target-id", "ID marker hợp lệ cần bám (mặc định: 10)", "id", "10");
    QCommandLineOption markerSizeOpt("marker-size", "Cạnh đen marker theo mét (mặc định: 0.12)", "meters", "0.12");
    QCommandLineOption refineOpt("refine", "Tinh chỉnh góc: none | subpix | contour | apriltag", "method", "");
    QCommandLineOption mountOpt("mount", "Kiểu gắn camera: downward | front_webcam", "mount", "");

    // Cờ kiểm chứng & hiển thị
    QCommandLineOption visionOnlyOpt("vision-only", "Chỉ nhận diện + vẽ trục + log sai số (chưa nối UDP MAVLink)");
    QCommandLineOption refDistOpt("ref-dist-m", "Khoảng cách thước dây tham chiếu (m) để hiện sai số %", "meters", "-1");
    QCommandLineOption mirrorOpt("mirror-preview", "Lật ngang bản sao debugImage khi hiển thị (không lật trước solvePnP)");
    QCommandLineOption saveOpt("save", "Ghi lại khung hình hiển thị thành video .avi trong week7/logs/");

    // Cờ chọn chế độ điều khiển Gazebo đơn giản (--A hoặc --B)
    QCommandLineOption modeAOpt("A", "Phương án A (--A): Precision Landing + căn hướng Yaw vòng kín trong Gazebo");
    QCommandLineOption modeBOpt("B", "Phương án B1 (--B): Webcam soi ArUco điều khiển vị trí drone Gazebo (tỉ lệ cố định)");

    parser.addOptions({
        sourceOpt, camOpt, calibOpt, visionCfgOpt, videoOpt,
        dictOpt, targetIdOpt, markerSizeOpt, refineOpt, mountOpt,
        visionOnlyOpt, refDistOpt, mirrorOpt, saveOpt,
        modeAOpt, modeBOpt
    });

    // Cho phép gõ cả --A / --B lẫn -A / -B (QCommandLineParser mặc định coi tên 1 ký tự là option ngắn)
    QStringList args = QCoreApplication::arguments();
    for (int i = 1; i < args.size(); ++i) {
        if (args[i] == "--A") {
            args[i] = "-A";
        } else if (args[i] == "--B") {
            args[i] = "-B";
        }
    }
    parser.process(args);

    precland::RunConfig cfg;
    const bool hasModeA = parser.isSet(modeAOpt);
    const bool hasModeB = parser.isSet(modeBOpt);
    if (hasModeA && hasModeB) {
        std::cerr << "[ERROR] Chỉ được chọn một trong hai cờ --A hoặc --B." << std::endl;
        return 1;
    }

    if (hasModeB) {
        cfg.controlMode = "webcam_mirror";
        cfg.alignYaw = false;
        cfg.mode = parser.isSet(sourceOpt) ? parser.value(sourceOpt).trimmed().toLower() : "webcam";
    } else if (hasModeA) {
        cfg.controlMode = "precland";
        cfg.alignYaw = true;
        cfg.mode = parser.isSet(sourceOpt) ? parser.value(sourceOpt).trimmed().toLower() : "gazebo";
    } else {
        cfg.controlMode = "precland";
        cfg.alignYaw = false;
        cfg.mode = parser.value(sourceOpt).trimmed().toLower();
    }

    bool okInt = false;
    bool okFloat = false;

    cfg.camIndex = parser.value(camOpt).toInt(&okInt);
    if (!okInt || cfg.camIndex < 0) {
        std::cerr << "[ERROR] Tham số --cam phải là số nguyên >= 0." << std::endl;
        return 1;
    }

    cfg.calibYamlPath = parser.value(calibOpt).trimmed();
    cfg.visionConfigPath = parser.value(visionCfgOpt).trimmed();
    cfg.hasVisionConfigOverride = parser.isSet(visionCfgOpt);
    cfg.videoFilePath = parser.value(videoOpt);

    if (parser.isSet(dictOpt)) {
        cfg.dictOverride = parser.value(dictOpt).trimmed();
    }
    if (parser.isSet(targetIdOpt)) {
        cfg.hasTargetIdOverride = true;
        cfg.targetIdOverride = parser.value(targetIdOpt).toInt(&okInt);
        if (!okInt || cfg.targetIdOverride < 0) {
            std::cerr << "[ERROR] Tham số --target-id phải là số nguyên >= 0." << std::endl;
            return 1;
        }
    }
    if (parser.isSet(markerSizeOpt)) {
        cfg.hasMarkerSizeOverride = true;
        cfg.markerSizeOverrideM = parser.value(markerSizeOpt).toFloat(&okFloat);
        if (!okFloat || cfg.markerSizeOverrideM <= 0.0f) {
            std::cerr << "[ERROR] Tham số --marker-size phải là số thực > 0 (mét)." << std::endl;
            return 1;
        }
    }
    if (parser.isSet(refineOpt)) {
        cfg.refineOverride = parser.value(refineOpt).trimmed();
    }
    if (parser.isSet(mountOpt)) {
        cfg.mountOverride = parser.value(mountOpt).trimmed();
    }

    if (parser.isSet(refDistOpt)) {
        cfg.refDistM = parser.value(refDistOpt).toFloat(&okFloat);
        if (!okFloat || cfg.refDistM <= 0.0f) {
            std::cerr << "[ERROR] Tham số --ref-dist-m phải là số thực > 0 (mét)." << std::endl;
            return 1;
        }
    }

    cfg.visionOnly = parser.isSet(visionOnlyOpt);
    cfg.mirrorPreview = parser.isSet(mirrorOpt);
    cfg.saveVideo = parser.isSet(saveOpt);

    // Tỉ lệ Mirror --B cố định trong code (chỉnh trong WebcamMirrorController.h nếu cần)
    cfg.mirrorXyScale = 5.0f;
    cfg.mirrorZScale = 3.0f;

    // Mặc định an toàn tích hợp sẵn (không cần truyền tay nhiều cờ)
    cfg.takeoffAltM = (cfg.controlMode == "webcam_mirror") ? 3.0f : 5.0f;
    cfg.plndStrictOverride = (cfg.controlMode == "precland" && cfg.mode == "gazebo") ? 1 : -1;

    // Luôn mở cửa sổ khi có môi trường hiển thị DISPLAY / WAYLAND_DISPLAY
    cfg.headless = !hasDisplayEnv();

    precland::PrecLandController controller(cfg);
    if (!controller.start()) {
        return 1;
    }
    return app.exec();
}
