#pragma once

#include <opencv2/core.hpp>
#include <string>

namespace precland {

struct CameraCalibration {
    int imageWidth = 0;
    int imageHeight = 0;
    cv::Mat cameraMatrix;          // 3x3 CV_64F
    cv::Mat distCoeffs;            // 1xN CV_64F (thường là 1x5)
    double reprojectionError = -1.0; // < 0 nếu file YAML không ghi trường này
};

// Nạp và lưu tham số nội tại camera (YAML chuẩn OpenCV FileStorage)
class YamlCalibrationLoader {
public:
    static bool load(const std::string &yamlPath,
                     CameraCalibration &outCalib,
                     std::string *errOut = nullptr);

    static bool save(const std::string &yamlPath,
                     const CameraCalibration &calib,
                     std::string *errOut = nullptr);
};

} // namespace precland
