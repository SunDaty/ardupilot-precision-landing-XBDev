#include "YamlCalibrationLoader.h"

#include <cmath>
#include <filesystem>

namespace precland {

namespace {
bool allFiniteDouble(const cv::Mat &mat) {
    for (int r = 0; r < mat.rows; ++r) {
        for (int c = 0; c < mat.cols; ++c) {
            if (!std::isfinite(mat.at<double>(r, c))) {
                return false;
            }
        }
    }
    return true;
}

bool validateMatrixFields(const CameraCalibration &calib,
                          cv::Mat &outK64,
                          cv::Mat &outD64,
                          std::string *errOut) {
    if (calib.imageWidth <= 0 || calib.imageHeight <= 0) {
        if (errOut) {
            *errOut = "image_width và image_height phải lớn hơn 0.";
        }
        return false;
    }

    if (calib.cameraMatrix.empty() || calib.cameraMatrix.rows != 3 || calib.cameraMatrix.cols != 3) {
        if (errOut) {
            *errOut = "Ma trận camera_matrix (K) phải có kích thước đúng 3x3.";
        }
        return false;
    }

    calib.cameraMatrix.convertTo(outK64, CV_64F);
    if (!allFiniteDouble(outK64)) {
        if (errOut) {
            *errOut = "Ma trận camera_matrix (K) chứa giá trị NaN/Inf.";
        }
        return false;
    }
    if (outK64.at<double>(0, 0) <= 0.0 || outK64.at<double>(1, 1) <= 0.0) {
        if (errOut) {
            *errOut = "Tiêu cự fx, fy trong camera_matrix (K) phải lớn hơn 0.";
        }
        return false;
    }
    if (std::fabs(outK64.at<double>(2, 2)) <= 1e-9) {
        if (errOut) {
            *errOut = "Phần tử K(2,2) trong camera_matrix không hợp lệ (bằng 0).";
        }
        return false;
    }

    if (calib.distCoeffs.empty() ||
        (calib.distCoeffs.rows != 1 && calib.distCoeffs.cols != 1) ||
        calib.distCoeffs.total() < 4) {
        if (errOut) {
            *errOut = "dist_coeffs (D) phải là vector 1xN hoặc Nx1 với N >= 4.";
        }
        return false;
    }

    cv::Mat dTmp;
    calib.distCoeffs.convertTo(dTmp, CV_64F);
    if (!dTmp.isContinuous()) {
        dTmp = dTmp.clone();
    }
    outD64 = dTmp.reshape(1, 1).clone();
    if (!allFiniteDouble(outD64)) {
        if (errOut) {
            *errOut = "dist_coeffs (D) chứa giá trị NaN/Inf.";
        }
        return false;
    }

    return true;
}
} // namespace

bool YamlCalibrationLoader::load(const std::string &yamlPath,
                                 CameraCalibration &outCalib,
                                 std::string *errOut) {
    try {
        cv::FileStorage fs(yamlPath, cv::FileStorage::READ);
        if (!fs.isOpened()) {
            if (errOut) {
                *errOut = "Không thể mở file hiệu chuẩn YAML: " + yamlPath;
            }
            return false;
        }

        CameraCalibration tmp;
        fs["image_width"] >> tmp.imageWidth;
        fs["image_height"] >> tmp.imageHeight;
        fs["camera_matrix"] >> tmp.cameraMatrix;
        fs["dist_coeffs"] >> tmp.distCoeffs;

        const cv::FileNode rmsNode = fs["reprojection_error"];
        if (!rmsNode.empty()) {
            rmsNode >> tmp.reprojectionError;
            if (!std::isfinite(tmp.reprojectionError) || tmp.reprojectionError < 0.0) {
                if (errOut) {
                    *errOut = "reprojection_error không hợp lệ (phải hữu hạn và >= 0).";
                }
                return false;
            }
        } else {
            tmp.reprojectionError = -1.0;
        }

        cv::Mat k64;
        cv::Mat d64;
        if (!validateMatrixFields(tmp, k64, d64, errOut)) {
            return false;
        }

        outCalib.imageWidth = tmp.imageWidth;
        outCalib.imageHeight = tmp.imageHeight;
        outCalib.cameraMatrix = k64;
        outCalib.distCoeffs = d64;
        outCalib.reprojectionError = tmp.reprojectionError;
        return true;
    } catch (const cv::Exception &ex) {
        if (errOut) {
            *errOut = std::string("Lỗi đọc YAML OpenCV: ") + ex.what();
        }
        return false;
    }
}

bool YamlCalibrationLoader::save(const std::string &yamlPath,
                                 const CameraCalibration &calib,
                                 std::string *errOut) {
    try {
        cv::Mat k64;
        cv::Mat d64;
        if (!validateMatrixFields(calib, k64, d64, errOut)) {
            return false;
        }
        if (calib.reprojectionError >= 0.0 && !std::isfinite(calib.reprojectionError)) {
            if (errOut) {
                *errOut = "reprojection_error chứa giá trị NaN/Inf.";
            }
            return false;
        }

        const std::filesystem::path p(yamlPath);
        if (p.has_parent_path() && !p.parent_path().empty()) {
            std::filesystem::create_directories(p.parent_path());
        }

        cv::FileStorage fs(yamlPath, cv::FileStorage::WRITE);
        if (!fs.isOpened()) {
            if (errOut) {
                *errOut = "Không thể mở file YAML để ghi: " + yamlPath;
            }
            return false;
        }

        fs << "image_width" << calib.imageWidth;
        fs << "image_height" << calib.imageHeight;
        fs << "camera_matrix" << k64;
        fs << "dist_coeffs" << d64;
        if (calib.reprojectionError >= 0.0) {
            fs << "reprojection_error" << calib.reprojectionError;
        }
        fs.release();
        return true;
    } catch (const std::exception &ex) {
        if (errOut) {
            *errOut = std::string("Lỗi ghi YAML: ") + ex.what();
        }
        return false;
    }
}

} // namespace precland
