#pragma once

#include "ICameraSource.h"
#include "MavlinkNode.h"
#include "TagPoseEstimator.h"
#include "Types.h"
#include "WebcamMirrorController.h"
#include "YawAlignHelper.h"

#include <QElapsedTimer>
#include <QFile>
#include <QObject>
#include <QString>
#include <QTextStream>
#include <QTimer>

#include <opencv2/videoio.hpp>

#include <deque>
#include <memory>
#include <string>

namespace precland {

class PrecLandController : public QObject {
    Q_OBJECT

public:
    explicit PrecLandController(const RunConfig &cfg, QObject *parent = nullptr);
    ~PrecLandController() override;

    bool start();

private slots:
    void onAutopilotConnected(uint8_t sysId, uint8_t compId, const QString &addrPort);
    void onModeChanged(uint32_t oldMode, uint32_t newMode);
    void onArmedChanged(bool armed);
    void onCommandAck(uint16_t command, uint8_t result);
    void onStatusText(uint8_t severity, const QString &text);
    void onParamValue(const QString &paramId, float value);

    void onControlTick();      // 20-30 Hz: FSM / Vision Loop
    void onTelemetryLogTick(); // 2 Hz: Ghi log trạng thái bay & mục tiêu

private:
    enum class State {
        VISION_ONLY_LOOP,
        VIDEO_OFFLINE_LOOP,
        WEBCAM_MIRROR_LOOP,
        WAIT_HEARTBEAT,
        WAIT_EKF_AND_PARAMS,
        SET_MODE_GUIDED,
        ARM_MOTORS,
        TAKEOFF,
        FLY_TO_START_OFFSET,
        PRE_LAND_TARGET_LOCK,
        SET_MODE_LAND,
        LAND_TRACKING,
        DONE
    };

    void enterState(State next);
    void logLine(const QString &level, const QString &msg);
    void printVisionOnlySummary();
    void finishSuccess(const QString &outcome);
    void failAndExit(const QString &reason);
    void processVisionFrame(bool allowSendMavlink);
    void processVisionOnlyTick();
    void processWebcamMirrorTick();
    void recordFrameIfEnabled(cv::Mat &frame);
    void writeCsvRow(const QString &outcome, float finalErrNorthM, float finalErrEastM, float finalErrHorizM, float finalAltM);

    RunConfig m_cfg;
    MavlinkNode *m_mav = nullptr;
    QTimer *m_controlTimer = nullptr;
    QTimer *m_logTimer = nullptr;

    std::unique_ptr<ICameraSource> m_camera;
    std::unique_ptr<GzTransportCamera> m_gzPreviewCam;
    cv::Mat m_lastGzPreviewBgr;
    TagPoseEstimator m_estimator;

    QFile m_logFile;
    QTextStream m_logStream;

    QElapsedTimer m_totalTimer;
    QElapsedTimer m_stageTimer;
    QElapsedTimer m_lastCmdTx;
    QElapsedTimer m_failsafeTimer;
    QElapsedTimer m_visionLogTimer;

    State m_state = State::WAIT_HEARTBEAT;

    bool m_strictParamConfirmed = false;
    bool m_takeoffCmdSent = false;
    bool m_targetStreamEnabled = false;
    bool m_targetCutTriggered = false;
    bool m_snapshotSaved = false;
    bool m_visionSummaryPrinted = false;

    cv::VideoWriter m_videoWriter;
    std::string m_videoOutPath;
    bool m_videoWriterFailed = false;

    TargetBodyFRD m_lastTarget{};
    TargetBodyFRD m_initialOffsetTarget{};
    bool m_capturedInitialTarget = false;

    // Bộ đếm thống kê xử lý ảnh OpenCV
    int m_totalFramesProcessed = 0;
    int m_validTagFrames = 0;
    int m_missingTagFrames = 0;
    int m_rejectedWrongIdTotal = 0;
    int m_lastActiveTagId = -1;

    // Cửa sổ trượt 30 frame gần nhất để theo dõi độ ổn định & sai số tái chiếu trên màn hình
    std::deque<double> m_recentReprojPx;
    std::deque<double> m_recentDistM;
    QString m_lastPoseLogLine;

    // Phương án A (căn hướng Yaw trước LAND) & Phương án B1 (webcam position mirroring)
    YawAlignHelper m_yawAligner;
    WebcamMirrorController m_mirrorController;
    MirrorSetpointNed m_lastMirrorSetpoint{};
    float m_preLandTargetYawRad = 0.0f;
    bool m_yawAligned = false;
    bool m_yawAlignTimeoutLogged = false;

    // Các cờ theo dõi sự kiện từ AC_PrecLand của ArduPilot
    bool m_sawTargetFound = false;
    bool m_sawInitComplete = false;
    bool m_sawTargetLost = false;
    bool m_sawRetrying = false;
    bool m_sawRetryCompleted = false;
    bool m_sawFailsafeMeasures = false;

    float m_altAtCutM = 0.0f;
    float m_minAltAfterCutBeforeRetryM = 999.0f;
    float m_maxAltDuringRetryM = 0.0f;
};

} // namespace precland
