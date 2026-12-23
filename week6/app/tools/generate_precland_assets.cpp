#include <opencv2/aruco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace {

// Vẽ 1 tấm AprilTag vuông trên canvas có viền trắng bên ngoài (độ tương phản tối ưu cho Gazebo Ogre2 & detectMarkers)
cv::Mat makeTagTexture(const cv::Ptr<cv::aruco::Dictionary> &dict, int id, int totalPx, int tagPx) {
    cv::Mat marker;
    cv::aruco::drawMarker(dict, id, tagPx, marker, 1);

    cv::Mat canvas(totalPx, totalPx, CV_8UC3, cv::Scalar(245, 245, 245));
    const int margin = (totalPx - tagPx) / 2;
    cv::Mat markerBgr;
    cv::cvtColor(marker, markerBgr, cv::COLOR_GRAY2BGR);
    markerBgr.copyTo(canvas(cv::Rect(margin, margin, tagPx, tagPx)));
    return canvas;
}

// Chiếu phối cảnh 1 AprilTag 3D kích thước tagSizeM tại tọa độ (x_c, y_c, z_c) trong hệ Camera Optical lên ảnh
void warpTagIntoFrame(
    cv::Mat &frame,
    const cv::Mat &markerBgr,
    const cv::Mat &K,
    float xCamM,
    float yCamM,
    float zCamM,
    float tagSizeM) {
    const float h = tagSizeM * 0.5f;
    const double fx = K.at<double>(0, 0);
    const double fy = K.at<double>(1, 1);
    const double cx = K.at<double>(0, 2);
    const double cy = K.at<double>(1, 2);

    // 4 đỉnh 3D tương ứng Top-Left, Top-Right, Bottom-Right, Bottom-Left trong ảnh OpenCV (+X phải, +Y xuống, +Z sâu)
    const std::vector<cv::Point3f> corners3d = {
        {xCamM - h, yCamM - h, zCamM},
        {xCamM + h, yCamM - h, zCamM},
        {xCamM + h, yCamM + h, zCamM},
        {xCamM - h, yCamM + h, zCamM}
    };

    std::vector<cv::Point2f> dstPts;
    for (const auto &p : corners3d) {
        const float u = static_cast<float>(fx * p.x / p.z + cx);
        const float v = static_cast<float>(fy * p.y / p.z + cy);
        dstPts.emplace_back(u, v);
    }

    const float s = static_cast<float>(markerBgr.cols);
    const std::vector<cv::Point2f> srcPts = {
        {0.0f, 0.0f},
        {s,    0.0f},
        {s,    s},
        {0.0f, s}
    };

    cv::Mat H = cv::getPerspectiveTransform(srcPts, dstPts);

    // Vẽ viền trắng mảnh quanh marker giống mặt bàn đáp thực tế
    const float pad = tagSizeM * 0.12f;
    std::vector<cv::Point> padPoly;
    const std::vector<cv::Point3f> pad3d = {
        {xCamM - h - pad, yCamM - h - pad, zCamM},
        {xCamM + h + pad, yCamM - h - pad, zCamM},
        {xCamM + h + pad, yCamM + h + pad, zCamM},
        {xCamM - h - pad, yCamM + h + pad, zCamM}
    };
    for (const auto &p : pad3d) {
        padPoly.emplace_back(
            static_cast<int>(std::lround(fx * p.x / p.z + cx)),
            static_cast<int>(std::lround(fy * p.y / p.z + cy)));
    }
    cv::fillConvexPoly(frame, padPoly, cv::Scalar(242, 242, 242), cv::LINE_AA);

    cv::warpPerspective(markerBgr, frame, H, frame.size(), cv::INTER_LINEAR, cv::BORDER_TRANSPARENT);
}

} // namespace

int main(int argc, char *argv[]) {
    std::string rootDir = "/home/nxd/INTERN_TERM/week6";
    if (argc >= 2) {
        rootDir = argv[1];
    }

    auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);

    // 1. Sinh 3 ảnh texture AprilTag cho Gazebo (tỷ lệ cạnh đen = 0.80)
    //    - Pad chính ID=0 dùng plane 0.50m x 0.50m => cạnh đen đúng bằng 0.50 * 0.80 = 0.400m
    //    - Tag tầm cao ID=1 dùng plane 2.00m x 2.00m => cạnh đen đúng bằng 2.00 * 0.80 = 1.600m (25.6 px ở 25 m)
    //    - Tag nhiễu ID=7 dùng plane 0.40m x 0.40m => cạnh đen = 0.320m
    const fs::path texDir0 = fs::path(rootDir) / "models/aruco_landing_pad/materials/textures";
    const fs::path texDir1 = fs::path(rootDir) / "models/aruco_coarse_tag_id1/materials/textures";
    const fs::path texDir7 = fs::path(rootDir) / "models/distractor_tag_id7/materials/textures";
    const fs::path dataDir = fs::path(rootDir) / "data";
    fs::create_directories(texDir0);
    fs::create_directories(texDir1);
    fs::create_directories(texDir7);
    fs::create_directories(dataDir);

    cv::Mat tex0 = makeTagTexture(dict, 0, 1000, 800);
    cv::Mat tex1 = makeTagTexture(dict, 1, 1600, 1280);
    cv::Mat tex7 = makeTagTexture(dict, 7, 1000, 800);

    const std::string pathTex0 = (texDir0 / "apriltag_36h11_id0.png").string();
    const std::string pathTex1 = (texDir1 / "apriltag_36h11_id1.png").string();
    const std::string pathTex7 = (texDir7 / "apriltag_36h11_id7.png").string();
    if (!cv::imwrite(pathTex0, tex0) || !cv::imwrite(pathTex1, tex1) || !cv::imwrite(pathTex7, tex7)) {
        std::cerr << "[ERROR] Không thể ghi ảnh texture AprilTag!" << std::endl;
        return 1;
    }

    // 2. Sinh video kiểm thử mẫu sample_apriltag_test.avi (800x600 @ 20 FPS, 160 frames)
    //    Khớp chính xác ma trận nội tại K trong config/camera_and_tag.yaml
    const int W = 800, H = 600;
    const double fps = 20.0;
    cv::Mat K = (cv::Mat_<double>(3, 3) <<
        400.0,   0.0, 400.0,
          0.0, 400.0, 300.0,
          0.0,   0.0,   1.0);

    cv::Mat marker0Gray, marker7Gray, marker0Bgr, marker7Bgr;
    cv::aruco::drawMarker(dict, 0, 320, marker0Gray, 1);
    cv::aruco::drawMarker(dict, 7, 320, marker7Gray, 1);
    cv::cvtColor(marker0Gray, marker0Bgr, cv::COLOR_GRAY2BGR);
    cv::cvtColor(marker7Gray, marker7Bgr, cv::COLOR_GRAY2BGR);

    const std::string videoPath = (dataDir / "sample_apriltag_test.avi").string();
    cv::VideoWriter writer(videoPath, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), fps, cv::Size(W, H));
    if (!writer.isOpened()) {
        std::cerr << "[ERROR] Không thể tạo file video: " << videoPath << std::endl;
        return 1;
    }

    const float tagSizeM = 0.40f;
    for (int f = 0; f < 160; ++f) {
        cv::Mat frame(H, W, CV_8UC3, cv::Scalar(118, 122, 126)); // Nền sân bê tông xám

        if (f < 60) {
            // Pha 1 (60 frames): Chỉ có Tag hợp lệ ID=0 di chuyển vòng tròn khi hạ độ cao 3.5m -> 2.0m
            const float angle = 2.0f * 3.14159265f * (static_cast<float>(f) / 60.0f);
            const float xc = 0.70f * std::cos(angle);
            const float yc = 0.50f * std::sin(angle);
            const float zc = 3.50f - 1.50f * (static_cast<float>(f) / 60.0f);
            warpTagIntoFrame(frame, marker0Bgr, K, xc, yc, zc, tagSizeM);
        } else if (f < 100) {
            // Pha 2 (40 frames): Xuất hiện ĐỒNG THỜI cả Tag hợp lệ ID=0 và Tag nhiễu ID=7
            const float t = static_cast<float>(f - 60) / 40.0f;
            warpTagIntoFrame(frame, marker0Bgr, K, -0.45f + 0.35f * t, -0.20f + 0.15f * t, 2.40f, tagSizeM);
            warpTagIntoFrame(frame, marker7Bgr, K,  0.65f, 0.35f, 2.40f, 0.32f);
        } else if (f < 130) {
            // Pha 3 (30 frames): CHỈ có Tag sai ID=7 (bắt buộc phải bỏ qua 100%)
            warpTagIntoFrame(frame, marker7Bgr, K, 0.0f, 0.0f, 2.20f, 0.32f);
        } else {
            // Pha 4 (30 frames): Frame MẤT TAG hoàn toàn (bắt buộc phải bỏ qua 100%)
        }

        writer.write(frame);
    }
    writer.release();

    std::cout << "[OK] Đã sinh ảnh texture & video kiểm thử Tuần 6:\n"
              << "  - " << pathTex0 << "\n"
              << "  - " << pathTex7 << "\n"
              << "  - " << videoPath << " (160 frames @ 20 FPS)" << std::endl;
    return 0;
}
