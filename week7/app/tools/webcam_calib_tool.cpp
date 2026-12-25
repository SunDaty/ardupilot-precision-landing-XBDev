#include "CalibrationMetrics.h"
#include "V4l2CameraFix.h"
#include "YamlCalibrationLoader.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

namespace {

struct CliArgs {
    int camIndex = 0;
    int width = 640;
    int height = 480;
    bool hasWidthOverride = false;
    bool hasHeightOverride = false;
    int cols = 9;
    int rows = 6;
    double squareM = 0.025;
    std::string outPath = "../config/webcam_calib.yaml";
    std::string verifyPath;
    bool fixK3 = false;
};

std::string decodeFourcc(double fourccVal) {
    const unsigned int code = static_cast<unsigned int>(fourccVal);
    std::string out(4, ' ');
    for (int i = 0; i < 4; ++i) {
        const char ch = static_cast<char>((code >> (8 * i)) & 0xFF);
        out[static_cast<size_t>(i)] = (ch >= 32 && ch <= 126) ? ch : '?';
    }
    return out;
}

bool isRunningInWsl() {
    std::ifstream ifs("/proc/version");
    std::string line;
    if (std::getline(ifs, line)) {
        std::string low = line;
        std::transform(low.begin(), low.end(), low.begin(),
                       [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        return low.find("microsoft") != std::string::npos;
    }
    return false;
}

void drawSemiTransparentBox(cv::Mat &img, const cv::Rect &rect, double alpha = 0.65) {
    const cv::Rect clamped = rect & cv::Rect(0, 0, img.cols, img.rows);
    if (clamped.width <= 0 || clamped.height <= 0) {
        return;
    }
    cv::Mat roi = img(clamped);
    cv::Mat dark(roi.size(), roi.type(), cv::Scalar(16, 16, 16));
    cv::addWeighted(dark, alpha, roi, 1.0 - alpha, 0.0, roi);
}

cv::Scalar verdictColor(const std::string &verdict) {
    if (verdict == "EXCELLENT") return cv::Scalar(0, 255, 0);
    if (verdict == "GOOD") return cv::Scalar(80, 255, 120);
    if (verdict == "ACCEPTABLE") return cv::Scalar(0, 220, 255);
    return cv::Scalar(0, 80, 255);
}

int computeGridCoverage(const std::vector<std::vector<cv::Point2f>> &imagePoints,
                        int imgW,
                        int imgH,
                        bool covered[9]) {
    for (int i = 0; i < 9; ++i) covered[i] = false;
    if (imgW <= 0 || imgH <= 0) return 0;

    for (const auto &sample : imagePoints) {
        for (const auto &pt : sample) {
            const int cx = std::clamp(static_cast<int>(pt.x * 3.0f / static_cast<float>(imgW)), 0, 2);
            const int cy = std::clamp(static_cast<int>(pt.y * 3.0f / static_cast<float>(imgH)), 0, 2);
            covered[cy * 3 + cx] = true;
        }
    }

    int count = 0;
    for (int i = 0; i < 9; ++i) {
        if (covered[i]) ++count;
    }
    return count;
}

void printQualityReport(const precland::CalibrationQualityReport &r,
                        const std::string &header,
                        size_t numViews,
                        int covCount) {
    char buf[256];
    std::cout << "\n==================== BANG THONG SO DANH GIA CALIB CAMERA ====================" << std::endl;
    std::cout << " Nguon: " << header << std::endl;
    std::cout << " Ket luan tong: [" << r.verdict << "]   (Tra bang: week7/README.md)" << std::endl;
    std::cout << "-----------------------------------------------------------------------------" << std::endl;
    std::cout << "  Thong so               | Gia tri do duoc             | Xep hang" << std::endl;
    std::cout << "-----------------------------------------------------------------------------" << std::endl;

    if (r.rmsErrorPx >= 0.0) {
        std::snprintf(buf, sizeof(buf), "  1. RMS (px)            | %-27.4f | [%s]", r.rmsErrorPx, r.rmsGrade.c_str());
    } else {
        std::snprintf(buf, sizeof(buf), "  1. RMS (px)            | %-27s | [N/A]", "N/A");
    }
    std::cout << buf << std::endl;

    if (numViews > 0 && r.worstViewIndex >= 0) {
        std::snprintf(buf, sizeof(buf), "  2. MeanView (px)       | %-27.4f | [%s]", r.meanViewErrorPx, r.meanViewGrade.c_str());
        std::cout << buf << std::endl;
        char mvStr[64];
        std::snprintf(mvStr, sizeof(mvStr), "%.4f (Sample #%d)", r.maxViewErrorPx, r.worstViewIndex + 1);
        std::snprintf(buf, sizeof(buf), "  3. MaxView (px)        | %-27s | [%s]", mvStr, r.maxViewGrade.c_str());
        std::cout << buf << std::endl;
        std::snprintf(buf, sizeof(buf), "  4. MaxCorner (px)      | %-27.4f | [%s]", r.maxCornerErrorPx, r.maxCornerGrade.c_str());
        std::cout << buf << std::endl;
    } else {
        std::cout << "  2. MeanView (px)       | N/A (che do --verify)       | [N/A]" << std::endl;
        std::cout << "  3. MaxView (px)        | N/A (che do --verify)       | [N/A]" << std::endl;
        std::cout << "  4. MaxCorner (px)      | N/A (che do --verify)       | [N/A]" << std::endl;
    }

    char aspStr[64];
    std::snprintf(aspStr, sizeof(aspStr), "%.2f%% (fx=%.1f fy=%.1f)", r.aspectDiffPct, r.fx, r.fy);
    std::snprintf(buf, sizeof(buf), "  5. AspectDiff (fx/fy)  | %-27s | [%s]", aspStr, r.aspectGrade.c_str());
    std::cout << buf << std::endl;

    char ctrStr[64];
    std::snprintf(ctrStr, sizeof(ctrStr), "%.1f%% (dx=%.1f%% dy=%.1f%%)", r.maxCenterOffsetPct, r.cxOffsetPct, r.cyOffsetPct);
    std::snprintf(buf, sizeof(buf), "  6. CenterOff (cx,cy)   | %-27s | [%s]", ctrStr, r.centerGrade.c_str());
    std::cout << buf << std::endl;

    char distStr[64];
    std::snprintf(distStr, sizeof(distStr), "|p|=%.4f, |k3|=%.3f", r.maxTangential, std::fabs(r.k3));
    std::snprintf(buf, sizeof(buf), "  7. Distortion (p, k3)  | %-27s | [%s]", distStr, r.distortionGrade.c_str());
    std::cout << buf << std::endl;

    if (numViews > 0) {
        char covStr[64];
        std::snprintf(covStr, sizeof(covStr), "%zu mau, %d/9 o", numViews, covCount);
        std::snprintf(buf, sizeof(buf), "  8. Samples & Cov (3x3) | %-27s | [%s]", covStr, r.coverageGrade.c_str());
        std::cout << buf << std::endl;
    } else {
        std::cout << "  8. Samples & Cov (3x3) | N/A (che do --verify)       | [N/A]" << std::endl;
    }

    char fovStr[64];
    std::snprintf(fovStr, sizeof(fovStr), "%.1f deg / %.1f deg", r.hfovDeg, r.vfovDeg);
    std::snprintf(buf, sizeof(buf), "  9. HFOV / VFOV         | %-27s | [INFO]", fovStr);
    std::cout << buf << std::endl;
    std::cout << "-----------------------------------------------------------------------------" << std::endl;

    if (numViews > 0 && r.maxViewErrorPx >= 0.90 && r.worstViewIndex >= 0) {
        std::cout << " [GOI Y] Sample #" << (r.worstViewIndex + 1)
                  << " la outlier (>=0.90 px) -> nhan X de loai & calib lai (khi > 15 mau)." << std::endl;
    }
    if (r.k3HighWarning) {
        std::cout << " [GOI Y] |k3|=" << std::fabs(r.k3)
                  << " (>=0.5) co the overfit 4 goc -> kiem tra phim U o ria anh hoac thu --fix-k3." << std::endl;
    }
    if (numViews > 0 && covCount < 9) {
        std::cout << " [GOI Y] Do phu chua kin 9/9 o -> chup them mau o cac o chua co vien xanh." << std::endl;
    }
    if (!r.aspectOk) {
        std::cout << " [GOI Y] fx/fy lech >=2% -> chup them ban co nghieng nhieu goc (+/-20..40 deg)." << std::endl;
    }
    if (!r.rmsOk && r.rmsErrorPx >= 0.0) {
        std::cout << " [GOI Y] RMS >= 0.50 px -> giu ban co phang, du sang, tranh mo do rung tay." << std::endl;
    }
    std::cout << "=============================================================================\n" << std::endl;
}

void printUsage(const char *prog) {
    std::cout
        << "Cách dùng:\n"
        << "  " << prog << " [options]\n\n"
        << "Tùy chọn CLI:\n"
        << "  --cam <int>         Chỉ số webcam /dev/video<index> (mặc định: 0)\n"
        << "  --width <px>        Chiều rộng khung hình (mặc định: 640)\n"
        << "  --height <px>       Chiều cao khung hình (mặc định: 480)\n"
        << "  --cols <int>        Số góc trong theo chiều ngang bàn cờ (mặc định: 9)\n"
        << "  --rows <int>        Số góc trong theo chiều dọc bàn cờ (mặc định: 6)\n"
        << "  --square-m <float>  Cạnh mỗi ô vuông bàn cờ theo mét (mặc định: 0.025)\n"
        << "  --out <path>        File YAML đầu ra (mặc định: ../config/webcam_calib.yaml)\n"
        << "  --verify <path>     Nạp sẵn file YAML hiệu chuẩn để kiểm chứng nhanh (U + Live Reproj + Dist)\n"
        << "  --fix-k3            Bật cv::CALIB_FIX_K3 khi chạy cv::calibrateCamera (giảm overfit góc ảnh)\n"
        << "  -h, --help          Hiển thị trợ giúp này\n\n"
        << "Phím tắt trong cửa sổ preview:\n"
        << "  SPACE       : Chụp mẫu (chỉ lưu khi phát hiện đủ cols x rows góc bàn cờ)\n"
        << "  D/Backspace : Xóa mẫu chụp gần nhất\n"
        << "  C           : Chạy cv::calibrateCamera() khi >= 15 mẫu và ghi file YAML\n"
        << "  X           : Loại bỏ mẫu tệ nhất (outlier) và calib lại (khi > 15 mẫu)\n"
        << "  U           : Bật/tắt preview ảnh đã khử méo (cv::undistort)\n"
        << "  Q/ESC       : Thoát sạch\n";
}

bool parseValueArg(int &i, int argc, char *argv[], const std::string &flag, std::string &outVal) {
    const std::string arg = argv[i];
    if (arg == flag) {
        if (i + 1 >= argc) {
            std::cerr << "[ERROR] Thiếu giá trị cho tham số " << flag << std::endl;
            return false;
        }
        outVal = argv[++i];
        return true;
    }
    const std::string prefix = flag + "=";
    if (arg.rfind(prefix, 0) == 0) {
        outVal = arg.substr(prefix.size());
        return true;
    }
    return false;
}

bool parseCli(int argc, char *argv[], CliArgs &args, bool &shouldExitZero) {
    shouldExitZero = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        std::string val;
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            shouldExitZero = true;
            return true;
        } else if (arg == "--fix-k3") {
            args.fixK3 = true;
        } else if (arg == "--cam" || arg.rfind("--cam=", 0) == 0) {
            if (!parseValueArg(i, argc, argv, "--cam", val)) return false;
            args.camIndex = std::stoi(val);
        } else if (arg == "--width" || arg.rfind("--width=", 0) == 0) {
            if (!parseValueArg(i, argc, argv, "--width", val)) return false;
            args.width = std::stoi(val);
            args.hasWidthOverride = true;
        } else if (arg == "--height" || arg.rfind("--height=", 0) == 0) {
            if (!parseValueArg(i, argc, argv, "--height", val)) return false;
            args.height = std::stoi(val);
            args.hasHeightOverride = true;
        } else if (arg == "--cols" || arg.rfind("--cols=", 0) == 0) {
            if (!parseValueArg(i, argc, argv, "--cols", val)) return false;
            args.cols = std::stoi(val);
        } else if (arg == "--rows" || arg.rfind("--rows=", 0) == 0) {
            if (!parseValueArg(i, argc, argv, "--rows", val)) return false;
            args.rows = std::stoi(val);
        } else if (arg == "--square-m" || arg.rfind("--square-m=", 0) == 0) {
            if (!parseValueArg(i, argc, argv, "--square-m", val)) return false;
            args.squareM = std::stod(val);
        } else if (arg == "--out" || arg.rfind("--out=", 0) == 0) {
            if (!parseValueArg(i, argc, argv, "--out", val)) return false;
            args.outPath = val;
        } else if (arg == "--verify" || arg.rfind("--verify=", 0) == 0) {
            if (!parseValueArg(i, argc, argv, "--verify", val)) return false;
            args.verifyPath = val;
        } else {
            std::cerr << "[ERROR] Tham số không hợp lệ: " << arg << std::endl;
            printUsage(argv[0]);
            return false;
        }
    }

    if (args.camIndex < 0 || args.width <= 0 || args.height <= 0 ||
        args.cols < 3 || args.rows < 3 || !std::isfinite(args.squareM) || args.squareM <= 0.0 ||
        args.outPath.empty()) {
        std::cerr << "[ERROR] Giá trị tham số hiệu chuẩn không hợp lệ." << std::endl;
        return false;
    }
    return true;
}

bool tryGrabWarmup(cv::VideoCapture &cap,
                   precland::MjpgFrameGuard &guard,
                   cv::Mat &outFrame,
                   int maxAttempts = 8) {
    for (int i = 0; i < maxAttempts; ++i) {
        cv::Mat f;
        if (guard.readCleanFrame(cap, f) && !f.empty()) {
            outFrame = f;
            return true;
        }
    }
    return false;
}

std::vector<cv::Point3f> makeChessboardObjectPoints(int cols, int rows, double squareM) {
    std::vector<cv::Point3f> pts;
    pts.reserve(static_cast<size_t>(cols * rows));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            pts.emplace_back(static_cast<float>(c * squareM),
                             static_cast<float>(r * squareM),
                             0.0f);
        }
    }
    return pts;
}

} // namespace

int main(int argc, char *argv[]) {
    CliArgs args;
    bool shouldExitZero = false;
    try {
        if (!parseCli(argc, argv, args, shouldExitZero)) {
            return 1;
        }
    } catch (const std::exception &ex) {
        std::cerr << "[ERROR] Lỗi phân tích tham số CLI: " << ex.what() << std::endl;
        return 1;
    }
    if (shouldExitZero) {
        return 0;
    }

    bool hasCalibration = false;
    bool loadedFromVerify = false;
    cv::Mat cameraMatrix;
    cv::Mat distCoeffs;
    precland::CalibrationQualityReport qualityReport;

    if (!args.verifyPath.empty()) {
        precland::CameraCalibration loadedCalib;
        std::string err;
        if (!precland::YamlCalibrationLoader::load(args.verifyPath, loadedCalib, &err)) {
            std::cerr << "[ERROR] Không thể nạp file --verify: " << err << std::endl;
            return 1;
        }
        if (args.hasWidthOverride && args.width != loadedCalib.imageWidth) {
            std::cerr << "[ERROR] --width (" << args.width << ") lệch với file YAML ("
                      << loadedCalib.imageWidth << ")." << std::endl;
            return 1;
        }
        if (args.hasHeightOverride && args.height != loadedCalib.imageHeight) {
            std::cerr << "[ERROR] --height (" << args.height << ") lệch với file YAML ("
                      << loadedCalib.imageHeight << ")." << std::endl;
            return 1;
        }
        args.width = loadedCalib.imageWidth;
        args.height = loadedCalib.imageHeight;
        cameraMatrix = loadedCalib.cameraMatrix;
        distCoeffs = loadedCalib.distCoeffs;
        qualityReport = precland::CalibrationMetrics::evaluateIntrinsics(loadedCalib);
        hasCalibration = true;
        loadedFromVerify = true;
    }

    std::cout << "==========================================================================" << std::endl;
    std::cout << " WEBCAM CALIBRATION TOOL (OpenCV " << CV_VERSION << ")" << std::endl;
    std::cout << " Cam=" << args.camIndex
              << " | Res=" << args.width << "x" << args.height
              << " | Board=" << args.cols << "x" << args.rows
              << " | Square=" << args.squareM << " m"
              << " | FixK3=" << (args.fixK3 ? "ON" : "OFF")
              << " | Out=" << args.outPath << std::endl;
    if (loadedFromVerify) {
        std::cout << " MODE: VERIFY (" << args.verifyPath << ")" << std::endl;
    }
    std::cout << "==========================================================================" << std::endl;

    if (loadedFromVerify) {
        printQualityReport(qualityReport, "VERIFY YAML: " + args.verifyPath, 0, 0);
    }

    // Áp dụng sớm V4L2 control chống tụt FPS động (tránh rách nửa dưới JPEG trên Arducam USB)
    precland::V4l2StabilityResult stab = precland::applyV4l2StabilityControls(args.camIndex);

    cv::VideoCapture cap;
    precland::MjpgFrameGuard mjpgGuard;
    std::string backendName;
    if (cap.open(args.camIndex, cv::CAP_V4L2)) {
        backendName = "V4L2";
    } else if (cap.open(args.camIndex, cv::CAP_ANY)) {
        backendName = "CAP_ANY";
    } else {
        std::cerr << "[ERROR] Không thể mở webcam index=" << args.camIndex
                  << " (đã thử CAP_V4L2 và CAP_ANY). Kiểm tra /dev/video" << args.camIndex
                  << " (trên WSL2 cần gắn webcam qua usbipd)." << std::endl;
        return 1;
    }

    // Tự ưu tiên MJPG TRƯỚC width/height (tránh màn xanh YUYV trên WSL2 usbipd), fallback YUYV nếu cần
    // Khóa FPS=30, BUFFERSIZE=2 và bật CAP_PROP_CONVERT_RGB=0 cho MJPG để MjpgFrameGuard lọc DQT/EOI.
    auto applyFormat = [&](const std::string &fcc, bool rawMjpg) {
        mjpgGuard.reset();
        const int code = cv::VideoWriter::fourcc(fcc[0], fcc[1], fcc[2], fcc[3]);
        cap.set(cv::CAP_PROP_FOURCC, code);
        cap.set(cv::CAP_PROP_FRAME_WIDTH, args.width);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, args.height);
        cap.set(cv::CAP_PROP_FPS, 30.0);
        cap.set(cv::CAP_PROP_BUFFERSIZE, 2);
        cap.set(cv::CAP_PROP_CONVERT_RGB, rawMjpg ? 0.0 : 1.0);
    };

    applyFormat("MJPG", true);
    stab = precland::applyV4l2StabilityControls(args.camIndex);
    const bool afDisabled = cap.set(cv::CAP_PROP_AUTOFOCUS, 0);

    cv::Mat frame;
    bool gotFrame = tryGrabWarmup(cap, mjpgGuard, frame, 8);
    if (!gotFrame || frame.cols != args.width || frame.rows != args.height) {
        std::cout << "[WARNING] MJPG không mở được ở " << args.width << "x" << args.height
                  << ", thử fallback sang YUYV..." << std::endl;
        applyFormat("YUYV", false);
        stab = precland::applyV4l2StabilityControls(args.camIndex);
        gotFrame = tryGrabWarmup(cap, mjpgGuard, frame, 8);
    }

    if (!gotFrame) {
        std::cerr << "[ERROR] Không đọc được khung hình từ webcam index=" << args.camIndex << std::endl;
        cap.release();
        return 1;
    }

    const std::string actualFourcc = decodeFourcc(cap.get(cv::CAP_PROP_FOURCC));
    const double actualFps = cap.get(cv::CAP_PROP_FPS);
    std::cout << "[INFO] Backend=" << backendName
              << " | FourCC=" << actualFourcc
              << " | FPS=" << actualFps
              << " | DynFPS=" << (stab.dynamicFpsDisabled ? "OFF" : "UNSUPPORTED")
              << " | MjpgGuard=" << (mjpgGuard.sawRawMjpg() ? "ON" : "OFF")
              << " | Disable autofocus (CAP_PROP_AUTOFOCUS=0): "
              << (afDisabled ? "OK" : "UNSUPPORTED/IGNORED") << std::endl;
    if (precland::isUvcNoDropEnabled()) {
        std::cout << "[WARNING] Kernel đang bật uvcvideo nodrop=1 (có thể đẩy frame lỗi/cắt nửa dưới lên OpenCV). "
                     "Khắc phục: echo 0 | sudo tee /sys/module/uvcvideo/parameters/nodrop"
                  << std::endl;
    }
    if (actualFourcc == "YUYV" && isRunningInWsl()) {
        std::cout << "[WARNING] Đang dùng YUYV trên WSL2/usbipd — băng thông USB/IP cao có thể gây cắt frame / màn xanh! "
                     "Hãy kiểm tra camera hỗ trợ MJPG." << std::endl;
    }

    if (frame.cols != args.width || frame.rows != args.height) {
        std::cerr << "[ERROR] Độ phân giải thực tế (" << frame.cols << "x" << frame.rows
                  << ") KHÔNG khớp độ phân giải yêu cầu (" << args.width << "x" << args.height
                  << "). Dừng hiệu chuẩn để tránh sai nội tại camera." << std::endl;
        cap.release();
        return 1;
    }

    const cv::Size boardSize(args.cols, args.rows);
    const int expectedCorners = args.cols * args.rows;
    const std::vector<cv::Point3f> objTemplate = makeChessboardObjectPoints(args.cols, args.rows, args.squareM);
    const cv::TermCriteria subpixCriteria(cv::TermCriteria::EPS + cv::TermCriteria::MAX_ITER, 30, 0.001);

    std::vector<std::vector<cv::Point3f>> objectPoints;
    std::vector<std::vector<cv::Point2f>> imagePoints;
    bool undistortPreview = false;

    auto runCalibrationAndSave = [&](const cv::Size &imgSize, const std::string &reason) {
        std::vector<cv::Mat> rvecs;
        std::vector<cv::Mat> tvecs;
        cameraMatrix = cv::Mat::eye(3, 3, CV_64F);
        distCoeffs = cv::Mat::zeros(1, 5, CV_64F);
        const int calibFlags = args.fixK3 ? cv::CALIB_FIX_K3 : 0;

        std::cout << "[CALIB] Đang chạy cv::calibrateCamera() (" << reason
                  << ", N=" << imagePoints.size()
                  << ", FixK3=" << (args.fixK3 ? "ON" : "OFF") << ")..." << std::endl;
        const double rms = cv::calibrateCamera(
            objectPoints,
            imagePoints,
            imgSize,
            cameraMatrix,
            distCoeffs,
            rvecs,
            tvecs,
            calibFlags);

        precland::CameraCalibration calib;
        calib.imageWidth = imgSize.width;
        calib.imageHeight = imgSize.height;
        calib.cameraMatrix = cameraMatrix;
        calib.distCoeffs = distCoeffs;
        calib.reprojectionError = rms;

        qualityReport = precland::CalibrationMetrics::evaluateIntrinsics(calib);
        precland::CalibrationMetrics::evaluateReprojection(
            objectPoints, imagePoints, rvecs, tvecs, cameraMatrix, distCoeffs, qualityReport);
        bool covArr[9] = {false};
        const int covCells = computeGridCoverage(imagePoints, imgSize.width, imgSize.height, covArr);
        precland::CalibrationMetrics::evaluateCoverage(
            static_cast<int>(imagePoints.size()), covCells, qualityReport);
        calib.reprojectionError = qualityReport.rmsErrorPx;

        hasCalibration = true;
        loadedFromVerify = false;

        std::cout << "[CALIB] K (camera_matrix):\n" << cameraMatrix << std::endl;
        std::cout << "[CALIB] D (dist_coeffs):\n" << distCoeffs << std::endl;
        printQualityReport(qualityReport, reason, imagePoints.size(), covCells);

        std::string err;
        if (precland::YamlCalibrationLoader::save(args.outPath, calib, &err)) {
            std::cout << "[CALIB] Đã lưu YAML hiệu chuẩn tại: " << args.outPath << std::endl;
        } else {
            std::cerr << "[ERROR] Không thể ghi YAML: " << err << std::endl;
        }
    };

    const std::string windowName = "Webcam Calibration Tool (SPACE: Cap | D: Del | C: Calib | X: DropWorst | U: Undist | Q: Quit)";
    cv::namedWindow(windowName, cv::WINDOW_AUTOSIZE);

    std::cout << "[INFO] Phím tắt: SPACE=lưu mẫu | D/Backspace=xóa mẫu cuối | C=hiệu chuẩn (>=15) | "
                 "X=loại mẫu tệ nhất & calib lại | U=undistort | Q/ESC=thoát." << std::endl;

    while (true) {
        if (!mjpgGuard.readCleanFrame(cap, frame) || frame.empty()) {
            std::cerr << "[WARNING] Đọc frame rỗng từ webcam, thoát vòng lặp." << std::endl;
            break;
        }

        cv::Mat gray;
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        std::vector<cv::Point2f> corners;
        const int cbFlags = cv::CALIB_CB_ADAPTIVE_THRESH |
                            cv::CALIB_CB_NORMALIZE_IMAGE |
                            cv::CALIB_CB_FAST_CHECK;
        const bool found = cv::findChessboardCorners(gray, boardSize, corners, cbFlags) &&
                           static_cast<int>(corners.size()) == expectedCorners;

        if (found) {
            cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1), subpixCriteria);
        }

        cv::Mat display;
        if (undistortPreview && hasCalibration) {
            cv::undistort(frame, display, cameraMatrix, distCoeffs);
        } else {
            display = frame.clone();
        }

        // Độ phủ lưới 3x3
        bool covered[9] = {false};
        const int covCount = computeGridCoverage(imagePoints, display.cols, display.rows, covered);
        const int thirdW = display.cols / 3;
        const int thirdH = display.rows / 3;
        if (!imagePoints.empty() && !(undistortPreview && hasCalibration)) {
            for (int gy = 0; gy < 3; ++gy) {
                for (int gx = 0; gx < 3; ++gx) {
                    const int x0 = gx * thirdW;
                    const int y0 = gy * thirdH;
                    const int x1 = (gx == 2) ? display.cols - 1 : (gx + 1) * thirdW;
                    const int y1 = (gy == 2) ? display.rows - 1 : (gy + 1) * thirdH;
                    const bool isCov = covered[gy * 3 + gx];
                    cv::rectangle(display,
                                  cv::Rect(x0 + 2, y0 + 2, x1 - x0 - 4, y1 - y0 - 4),
                                  isCov ? cv::Scalar(40, 150, 40) : cv::Scalar(70, 70, 70),
                                  1);
                }
            }
        } else {
            cv::line(display, cv::Point(thirdW, 0), cv::Point(thirdW, display.rows), cv::Scalar(70, 70, 70), 1);
            cv::line(display, cv::Point(2 * thirdW, 0), cv::Point(2 * thirdW, display.rows), cv::Scalar(70, 70, 70), 1);
            cv::line(display, cv::Point(0, thirdH), cv::Point(display.cols, thirdH), cv::Scalar(70, 70, 70), 1);
            cv::line(display, cv::Point(0, 2 * thirdH), cv::Point(display.cols, 2 * thirdH), cv::Scalar(70, 70, 70), 1);
        }

        // Vẽ chấm đánh dấu TẤT CẢ các góc đã chụp chồng lên khung hình + bàn cờ live
        bool hasLiveCheck = false;
        double liveRmsPx = -1.0;
        double liveMaxPx = -1.0;
        cv::Vec3d liveTvec{};
        double liveDistM = 0.0;
        precland::EulerAngles liveEuler{};

        if (!(undistortPreview && hasCalibration)) {
            for (const auto &sample : imagePoints) {
                for (const auto &pt : sample) {
                    cv::circle(display, pt, 2, cv::Scalar(255, 190, 0), -1);
                }
            }
            if (found) {
                cv::drawChessboardCorners(display, boardSize, corners, found);

                // Kiểm chứng ngoài mẫu thời gian thực (solvePnP + projectPoints + vẽ trục 3D + vector sai số)
                if (hasCalibration) {
                    cv::Vec3d liveRvec{};
                    if (cv::solvePnP(objTemplate, corners, cameraMatrix, distCoeffs, liveRvec, liveTvec)) {
                        std::vector<cv::Point2f> projPts;
                        liveRmsPx = precland::CalibrationMetrics::computeFrameReprojError(
                            objTemplate, corners, liveRvec, liveTvec, cameraMatrix, distCoeffs,
                            &liveMaxPx, &projPts);
                        liveEuler = precland::CalibrationMetrics::chessboardRvecToBodyFRDEuler(liveRvec);
                        liveDistM = cv::norm(liveTvec);
                        if (liveRmsPx >= 0.0 && std::isfinite(liveDistM) && liveTvec[2] > 0.0) {
                            hasLiveCheck = true;
                            cv::drawFrameAxes(display, cameraMatrix, distCoeffs, liveRvec, liveTvec,
                                              static_cast<float>(args.squareM * 3.0), 2);
                            // Phóng đại vector sai số 5x để thấy rõ vùng bị méo
                            if (projPts.size() == corners.size()) {
                                for (size_t i = 0; i < corners.size(); ++i) {
                                    const cv::Point2f errVec = (projPts[i] - corners[i]) * 5.0f;
                                    cv::line(display, corners[i], corners[i] + errVec,
                                             cv::Scalar(0, 0, 255), 1);
                                }
                            }
                        }
                    }
                }
            }
        }

        // Top HUD (bán trong suốt)
        const int topHudH = hasCalibration ? 72 : 30;
        drawSemiTransparentBox(display, cv::Rect(6, 6, display.cols - 12, topHudH), 0.68);

        char top1[192];
        std::snprintf(top1, sizeof(top1),
                      "Res:%dx%d | Samples:%zu/15 | Cov:%d/9 | Board:%s | %s",
                      frame.cols, frame.rows, imagePoints.size(), covCount,
                      found ? "FOUND" : "MISSING",
                      (undistortPreview && hasCalibration) ? "UNDISTORT ON" : "RAW");
        cv::putText(display, top1, cv::Point(12, 24), cv::FONT_HERSHEY_SIMPLEX, 0.42,
                    found ? cv::Scalar(0, 255, 0) : cv::Scalar(220, 220, 220), 1);

        if (hasCalibration) {
            char top2[224];
            if (!qualityReport.perViewRmsPx.empty() && qualityReport.worstViewIndex >= 0) {
                std::snprintf(top2, sizeof(top2),
                              "Calib RMS: %.3f px [%s] | Mean: %.3f | Max: %.3f (S#%d)",
                              qualityReport.rmsErrorPx,
                              qualityReport.verdict.c_str(),
                              qualityReport.meanViewErrorPx,
                              qualityReport.maxViewErrorPx,
                              qualityReport.worstViewIndex + 1);
            } else {
                std::snprintf(top2, sizeof(top2),
                              "Loaded Calib RMS: %.3f px [%s] (verify mode)",
                              qualityReport.rmsErrorPx,
                              qualityReport.verdict.c_str());
            }
            cv::putText(display, top2, cv::Point(12, 46), cv::FONT_HERSHEY_SIMPLEX, 0.42,
                        verdictColor(qualityReport.verdict), 1);

            char top3[224];
            std::snprintf(top3, sizeof(top3),
                          "fx=%.1f fy=%.1f(%.1f%%) cOff=%.1f%% HFOV=%.1fd k1=%.2f k3=%.2f",
                          qualityReport.fx, qualityReport.fy, qualityReport.aspectDiffPct,
                          qualityReport.maxCenterOffsetPct, qualityReport.hfovDeg,
                          qualityReport.k1, qualityReport.k3);
            const bool intrWarn = !qualityReport.aspectOk ||
                                  !qualityReport.principalPointOk ||
                                  !qualityReport.distortionOk ||
                                  qualityReport.k3HighWarning;
            cv::putText(display, top3, cv::Point(12, 68), cv::FONT_HERSHEY_SIMPLEX, 0.40,
                        intrWarn ? cv::Scalar(0, 180, 255) : cv::Scalar(200, 240, 200), 1);
        }

        // Bottom Error & Keys Bar (bán trong suốt, 3 dòng gọn)
        const int botHudH = 66;
        const int botY = display.rows - botHudH - 6;
        drawSemiTransparentBox(display, cv::Rect(6, botY, display.cols - 12, botHudH), 0.68);

        char bot1[224];
        cv::Scalar bot1Color(200, 220, 255);
        if (hasLiveCheck) {
            const char *tag = (liveRmsPx < 0.5) ? "OK" : ((liveRmsPx < 1.0) ? "FAIR" : "HIGH");
            std::snprintf(bot1, sizeof(bot1),
                          "LIVE CHECK | Reproj: %.2f px (max %.2f) [%s] | Dist: %.3fm (X%+.2f Y%+.2f Z%.2f)",
                          liveRmsPx, liveMaxPx, tag, liveDistM,
                          liveTvec[0], liveTvec[1], liveTvec[2]);
            bot1Color = (liveRmsPx < 0.5) ? cv::Scalar(0, 255, 0)
                                          : ((liveRmsPx < 1.0) ? cv::Scalar(0, 220, 255)
                                                               : cv::Scalar(0, 100, 255));
        } else if (hasCalibration && undistortPreview) {
            std::snprintf(bot1, sizeof(bot1),
                          "UNDISTORT ON: dua canh thang sat 4 ria anh kiem tra cong/uon song");
            bot1Color = cv::Scalar(0, 255, 255);
        } else if (hasCalibration) {
            std::snprintf(bot1, sizeof(bot1),
                          "Hold chessboard in view for live reproj, distance & RPY check");
        } else {
            std::snprintf(bot1, sizeof(bot1),
                          "Cover all 9 cells (center + 4 corners), press C when >= 15 samples");
        }
        cv::putText(display, bot1, cv::Point(12, botY + 19), cv::FONT_HERSHEY_SIMPLEX, 0.40, bot1Color, 1);

        if (hasLiveCheck && liveEuler.valid) {
            char bot2[192];
            std::snprintf(bot2, sizeof(bot2),
                          "LIVE RPY(deg): Roll=%+.1f  Pitch=%+.1f  Yaw=%+.1f",
                          liveEuler.rollDeg, liveEuler.pitchDeg, liveEuler.yawDeg);
            cv::putText(display, bot2, cv::Point(12, botY + 39),
                        cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(255, 230, 120), 1);
        } else {
            cv::putText(display,
                        "LIVE RPY(deg): N/A (show chessboard in RAW mode)",
                        cv::Point(12, botY + 39), cv::FONT_HERSHEY_SIMPLEX, 0.39, cv::Scalar(160, 160, 160), 1);
        }

        cv::putText(display,
                    "Keys: SPACE=Cap | D=DelLast | C=Calib | X=DropWorst | U=Undist | Q/ESC=Quit",
                    cv::Point(12, botY + 58), cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(220, 220, 220), 1);

        cv::imshow(windowName, display);
        const int key = cv::waitKey(15) & 0xFF;

        if (key == 'q' || key == 'Q' || key == 27) {
            std::cout << "[INFO] Thoát sạch webcam_calib_tool." << std::endl;
            break;
        } else if (key == ' ') {
            if (found && static_cast<int>(corners.size()) == expectedCorners) {
                imagePoints.push_back(corners);
                objectPoints.push_back(objTemplate);
                bool newCov[9] = {false};
                const int newCovCount = computeGridCoverage(imagePoints, frame.cols, frame.rows, newCov);
                std::cout << "[CAPTURE] Đã lưu mẫu #" << imagePoints.size()
                          << " (" << corners.size() << " góc, coverage=" << newCovCount << "/9)." << std::endl;
            } else {
                std::cout << "[CAPTURE] Bỏ qua: chưa phát hiện đủ " << expectedCorners
                          << " góc bàn cờ trong khung hình." << std::endl;
            }
        } else if (key == 'd' || key == 'D' || key == 8) {
            if (imagePoints.empty()) {
                std::cout << "[DELETE] Không có mẫu nào để xóa." << std::endl;
            } else {
                imagePoints.pop_back();
                objectPoints.pop_back();
                std::cout << "[DELETE] Đã xóa mẫu cuối. Còn lại " << imagePoints.size() << " mẫu." << std::endl;
            }
        } else if (key == 'x' || key == 'X') {
            if (!hasCalibration || qualityReport.worstViewIndex < 0 || imagePoints.empty()) {
                std::cout << "[DROP WORST] Chưa có kết quả calib trong phiên để loại mẫu tệ nhất." << std::endl;
            } else if (imagePoints.size() <= 15) {
                std::cout << "[DROP WORST] Cần > 15 mẫu mới loại bớt được (hiện có "
                          << imagePoints.size() << "). Hãy chụp thêm mẫu rồi nhấn X." << std::endl;
            } else {
                const int idx = qualityReport.worstViewIndex;
                const double badErr = qualityReport.maxViewErrorPx;
                imagePoints.erase(imagePoints.begin() + idx);
                objectPoints.erase(objectPoints.begin() + idx);
                std::cout << "[DROP WORST] Đã loại mẫu #" << (idx + 1)
                          << " (RMSE=" << badErr << " px). Còn " << imagePoints.size() << " mẫu." << std::endl;
                runCalibrationAndSave(frame.size(), "RE-CALIB AFTER DROP WORST");
            }
        } else if (key == 'u' || key == 'U') {
            if (!hasCalibration) {
                std::cout << "[UNDISTORT] Chưa có kết quả hiệu chuẩn. Hãy chụp >= 15 mẫu và nhấn C trước." << std::endl;
            } else {
                undistortPreview = !undistortPreview;
                std::cout << "[UNDISTORT] Preview undistort: " << (undistortPreview ? "ON" : "OFF") << std::endl;
            }
        } else if (key == 'c' || key == 'C') {
            if (imagePoints.size() < 15) {
                std::cout << "[CALIB] Cần ít nhất 15 mẫu hợp lệ (hiện có "
                          << imagePoints.size() << ")." << std::endl;
                continue;
            }
            runCalibrationAndSave(frame.size(), "CALIBRATE");
        }
    }

    cap.release();
    cv::destroyAllWindows();
    return 0;
}
