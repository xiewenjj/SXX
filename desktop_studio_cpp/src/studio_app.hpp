#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif

#include "kinematics.hpp"
#include "transport.hpp"

#include <deque>
#include <mutex>
#include <string>
#include <vector>
#include <windows.h>
#include <commctrl.h>

struct MotionStep {
    JointAngles4 q;
    double grip_pct;
};

struct WaypointEntry {
    std::string name;
    JointAngles4 q;
    double grip_pct;
};

class NexusArmCppApp {
public:
    NexusArmCppApp();
    ~NexusArmCppApp();

    int run(HINSTANCE hInstance, int nCmdShow);

private:
    static LRESULT CALLBACK wndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam);
    LRESULT handleMessage(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam);

    void createControls(HWND hwnd);
    void layoutControls(int client_w, int client_h);
    void renderViewportDoubleBuffered(HDC hdc, int w, int h) const;

    void appendLog(const std::string& text);
    void flushLogsToEdit();
    void onTick20ms();
    void pumpScriptLine();

    void queueJointMove(const JointAngles4& q_goal, double grip_goal, double dur_s);
    void queueCartMove(const JointAngles4& q_goal, double grip_goal, double dur_s);
    void triggerHome(double dur_s);
    void triggerEstop();
    void startSequence();
    void stopSequence();
    void captureWaypoint();
    void insertWaypointToScript();
    void applyNvsConfig();
    void syncSlidersFromState();

    HINSTANCE hInstance_ = nullptr;
    HWND hwnd_ = nullptr;

    HWND hEditIp_ = nullptr;
    HWND hBtnConnect_ = nullptr;
    HWND hBtnDisconnect_ = nullptr;
    HWND hBtnStatus_ = nullptr;
    HWND hBtnHome_ = nullptr;
    HWND hBtnEstop_ = nullptr;

    HWND hSliders_[4]{nullptr, nullptr, nullptr, nullptr};
    HWND hAngleLabels_[4]{nullptr, nullptr, nullptr, nullptr};
    HWND hSliderGrip_ = nullptr;
    HWND hGripLabel_ = nullptr;

    HWND hEditDur_ = nullptr;
    HWND hEditJ4Zero_ = nullptr;
    HWND hEditGripHome_ = nullptr;
    HWND hBtnSaveNvs_ = nullptr;

    HWND hBtnCapturePt_ = nullptr;
    HWND hBtnInsertPt_ = nullptr;
    HWND hListPts_ = nullptr;

    HWND hEditScript_ = nullptr;
    HWND hBtnRunSeq_ = nullptr;
    HWND hBtnStopSeq_ = nullptr;

    HWND hEditRawCmd_ = nullptr;
    HWND hBtnSendRaw_ = nullptr;
    HWND hEditLog_ = nullptr;

    ArmKinematicsEngine kin_;
    UdpNodeClient udp_;

    JointAngles4 q_now_{0.0, 0.0, 0.0, 0.0};
    double grip_now_ = 50.0;
    JointLimits4 limits_{{{{-135.0, 135.0}}, {{-135.0, 135.0}}, {{-135.0, 135.0}}, {{-135.0, 135.0}}}};
    double default_dur_ = 0.9;
    double j4_zero_ = 135.0;
    double grip_home_ = 50.0;

    std::deque<MotionStep> motion_queue_;
    std::vector<Vec3> tcp_trail_;
    std::vector<WaypointEntry> waypoints_;

    std::vector<std::string> script_lines_;
    size_t script_pc_ = 0;
    bool script_running_ = false;
    bool slider_sync_guard_ = false;

    mutable std::mutex log_mtx_;
    std::vector<std::string> pending_logs_;
};
