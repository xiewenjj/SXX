#include "studio_app.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>

namespace {
constexpr UINT_PTR kTimerTickId = 1001;

enum CtrlId : int {
    ID_BTN_CONNECT = 2001,
    ID_BTN_DISCONNECT,
    ID_BTN_STATUS,
    ID_BTN_HOME,
    ID_BTN_ESTOP,
    ID_SLIDER_J1 = 2101,
    ID_SLIDER_J2,
    ID_SLIDER_J3,
    ID_SLIDER_J4,
    ID_SLIDER_GRIP,
    ID_BTN_SAVE_NVS = 2201,
    ID_BTN_CAPTURE_PT,
    ID_BTN_INSERT_PT,
    ID_LIST_PTS,
    ID_BTN_RUN_SEQ,
    ID_BTN_STOP_SEQ,
    ID_BTN_SEND_RAW
};

std::string trimCopy(const std::string& s) {
    const size_t first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return "";
    }
    const size_t last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, last - first + 1);
}

std::string getWindowTextUtf8(HWND h) {
    if (!h) {
        return "";
    }
    const int len = GetWindowTextLengthA(h);
    if (len <= 0) {
        return "";
    }
    std::string out(static_cast<size_t>(len), '\0');
    GetWindowTextA(h, &out[0], len + 1);
    return out;
}
} // namespace

NexusArmCppApp::NexusArmCppApp() = default;

NexusArmCppApp::~NexusArmCppApp() {
    udp_.disconnectNode();
}

int NexusArmCppApp::run(HINSTANCE hInstance, int nCmdShow) {
    hInstance_ = hInstance;
    INITCOMMONCONTROLSEX icc{};
    icc.dwSize = sizeof(icc);
    icc.dwICC = ICC_BAR_CLASSES | ICC_LISTVIEW_CLASSES;
    InitCommonControlsEx(&icc);

    WNDCLASSEXA wc{};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = &NexusArmCppApp::wndProc;
    wc.hInstance = hInstance_;
    wc.hCursor = LoadCursorA(nullptr, MAKEINTRESOURCEA(32512)); // IDC_ARROW
    wc.hbrBackground = CreateSolidBrush(RGB(15, 23, 42));
    wc.lpszClassName = "NexusArmCppStudioWnd";
    RegisterClassExA(&wc);

    hwnd_ = CreateWindowExA(
        0,
        wc.lpszClassName,
        "NexusArm Studio C++ v4.5 (Win32 + UDP W5500 + I2C SDA=8/SCL=9)",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        1260,
        780,
        nullptr,
        nullptr,
        hInstance_,
        this
    );

    if (!hwnd_) {
        return -1;
    }

    ShowWindow(hwnd_, nCmdShow);
    UpdateWindow(hwnd_);
    SetTimer(hwnd_, kTimerTickId, 20, nullptr);

    MSG msg{};
    while (GetMessageA(&msg, nullptr, 0, 0) > 0) {
        TranslateMessage(&msg);
        DispatchMessageA(&msg);
    }

    KillTimer(hwnd_, kTimerTickId);
    return static_cast<int>(msg.wParam);
}

LRESULT CALLBACK NexusArmCppApp::wndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    NexusArmCppApp* self = nullptr;
    if (msg == WM_NCCREATE) {
        auto* cs = reinterpret_cast<CREATESTRUCTA*>(lParam);
        self = static_cast<NexusArmCppApp*>(cs->lpCreateParams);
        SetWindowLongPtrA(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(self));
    } else {
        self = reinterpret_cast<NexusArmCppApp*>(GetWindowLongPtrA(hwnd, GWLP_USERDATA));
    }
    if (self) {
        return self->handleMessage(hwnd, msg, wParam, lParam);
    }
    return DefWindowProcA(hwnd, msg, wParam, lParam);
}

void NexusArmCppApp::createControls(HWND hwnd) {
    hEditIp_ = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT", "192.168.1.177:7788",
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
    hBtnConnect_ = CreateWindowExA(0, "BUTTON", "连接 W5500",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_CONNECT), hInstance_, nullptr);
    hBtnDisconnect_ = CreateWindowExA(0, "BUTTON", "断开",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_DISCONNECT), hInstance_, nullptr);
    hBtnStatus_ = CreateWindowExA(0, "BUTTON", "查询 STATUS",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_STATUS), hInstance_, nullptr);
    hBtnHome_ = CreateWindowExA(0, "BUTTON", "安全回零",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_HOME), hInstance_, nullptr);
    hBtnEstop_ = CreateWindowExA(0, "BUTTON", "紧急停止",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_ESTOP), hInstance_, nullptr);

    const char* jnames[4] = {"J1 旋转", "J2 肩俯仰", "J3 肘俯仰", "J4 腕俯仰"};
    for (int i = 0; i < 4; ++i) {
        CreateWindowExA(0, "STATIC", jnames[i], WS_CHILD | WS_VISIBLE, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
        hSliders_[i] = CreateWindowExA(0, TRACKBAR_CLASSA, "",
            WS_CHILD | WS_VISIBLE | TBS_HORZ, 0, 0, 10, 10, hwnd,
            reinterpret_cast<HMENU>(static_cast<INT_PTR>(ID_SLIDER_J1 + i)), hInstance_, nullptr);
        SendMessageA(hSliders_[i], TBM_SETRANGE, TRUE, MAKELPARAM(-1350, 1350));
        SendMessageA(hSliders_[i], TBM_SETPOS, TRUE, 0);
        hAngleLabels_[i] = CreateWindowExA(0, "STATIC", "0.0 deg",
            WS_CHILD | WS_VISIBLE | SS_RIGHT, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
    }

    CreateWindowExA(0, "STATIC", "夹爪开度", WS_CHILD | WS_VISIBLE, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
    hSliderGrip_ = CreateWindowExA(0, TRACKBAR_CLASSA, "",
        WS_CHILD | WS_VISIBLE | TBS_HORZ, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_SLIDER_GRIP), hInstance_, nullptr);
    SendMessageA(hSliderGrip_, TBM_SETRANGE, TRUE, MAKELPARAM(0, 100));
    SendMessageA(hSliderGrip_, TBM_SETPOS, TRUE, 50);
    hGripLabel_ = CreateWindowExA(0, "STATIC", "50%",
        WS_CHILD | WS_VISIBLE | SS_RIGHT, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);

    hEditDur_ = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT", "0.9",
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
    hEditJ4Zero_ = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT", "135.0",
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
    hEditGripHome_ = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT", "50.0",
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
    hBtnSaveNvs_ = CreateWindowExA(0, "BUTTON", "写入 NVS",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_SAVE_NVS), hInstance_, nullptr);

    hBtnCapturePt_ = CreateWindowExA(0, "BUTTON", "抓取点位",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_CAPTURE_PT), hInstance_, nullptr);
    hBtnInsertPt_ = CreateWindowExA(0, "BUTTON", "插入序列",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_INSERT_PT), hInstance_, nullptr);
    hListPts_ = CreateWindowExA(WS_EX_CLIENTEDGE, "LISTBOX", "",
        WS_CHILD | WS_VISIBLE | LBS_NOTIFY | WS_VSCROLL, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_LIST_PTS), hInstance_, nullptr);

    hEditScript_ = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT",
        "HOME 1.0\r\nGRIP 80\r\nMOVJ 15, -25, 35, -30, 1.0\r\nMOVL 0, -30, 45, -25, 1.1\r\nGRIP 15\r\nPAUSE 0.4\r\nHOME 1.0",
        WS_CHILD | WS_VISIBLE | ES_MULTILINE | ES_AUTOVSCROLL | WS_VSCROLL, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
    hBtnRunSeq_ = CreateWindowExA(0, "BUTTON", "运行序列",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_RUN_SEQ), hInstance_, nullptr);
    hBtnStopSeq_ = CreateWindowExA(0, "BUTTON", "停止序列",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_STOP_SEQ), hInstance_, nullptr);

    hEditRawCmd_ = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT", "STATUS",
        WS_CHILD | WS_VISIBLE | ES_AUTOHSCROLL, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
    hBtnSendRaw_ = CreateWindowExA(0, "BUTTON", "发送",
        WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON, 0, 0, 10, 10, hwnd, reinterpret_cast<HMENU>(ID_BTN_SEND_RAW), hInstance_, nullptr);

    hEditLog_ = CreateWindowExA(WS_EX_CLIENTEDGE, "EDIT",
        "Ready | I2C: SDA=GPIO8, SCL=GPIO9 (0x40) | W5500 SPI: SCLK=4, MISO=5, MOSI=6, SCS=10\r\n",
        WS_CHILD | WS_VISIBLE | ES_MULTILINE | ES_READONLY | WS_VSCROLL, 0, 0, 10, 10, hwnd, nullptr, hInstance_, nullptr);
}

void NexusArmCppApp::layoutControls(int w, int h) {
    const int pad = 10;
    const int top_h = 34;
    MoveWindow(hEditIp_, pad, pad, 150, top_h, TRUE);
    MoveWindow(hBtnConnect_, pad + 158, pad, 105, top_h, TRUE);
    MoveWindow(hBtnDisconnect_, pad + 270, pad, 65, top_h, TRUE);
    MoveWindow(hBtnStatus_, pad + 342, pad, 110, top_h, TRUE);
    MoveWindow(hBtnHome_, std::max(470, w - 210), pad, 95, top_h, TRUE);
    MoveWindow(hBtnEstop_, std::max(570, w - 108), pad, 98, top_h, TRUE);

    const int left_w = std::max(460, static_cast<int>(w * 0.56));
    const int right_x = pad + left_w + 12;
    const int right_w = std::max(320, w - right_x - pad);

    const int slider_block_h = 165;
    const int canvas_h = std::max(220, h - top_h - slider_block_h - pad * 3);
    const int y_base = top_h + pad * 2 + canvas_h + 6;

    for (int i = 0; i < 4; ++i) {
        const int row_y = y_base + i * 28;
        MoveWindow(hSliders_[i], pad + 82, row_y, left_w - 148, 24, TRUE);
        MoveWindow(hAngleLabels_[i], pad + left_w - 64, row_y + 3, 64, 20, TRUE);
    }
    const int grip_y = y_base + 4 * 28;
    MoveWindow(hSliderGrip_, pad + 82, grip_y, left_w - 148, 24, TRUE);
    MoveWindow(hGripLabel_, pad + left_w - 64, grip_y + 3, 64, 20, TRUE);

    int ry = top_h + pad * 2;
    MoveWindow(hEditDur_, right_x, ry, 72, 26, TRUE);
    MoveWindow(hEditJ4Zero_, right_x + 80, ry, 78, 26, TRUE);
    MoveWindow(hEditGripHome_, right_x + 166, ry, 78, 26, TRUE);
    MoveWindow(hBtnSaveNvs_, right_x + 252, ry, std::max(75, right_w - 252), 26, TRUE);

    ry += 34;
    MoveWindow(hBtnCapturePt_, right_x, ry, 105, 26, TRUE);
    MoveWindow(hBtnInsertPt_, right_x + 112, ry, 105, 26, TRUE);
    MoveWindow(hListPts_, right_x + 224, ry, std::max(90, right_w - 224), 76, TRUE);

    ry += 84;
    const int seq_h = std::max(140, (h - ry - 185) / 2);
    MoveWindow(hEditScript_, right_x, ry, right_w, seq_h, TRUE);

    ry += seq_h + 6;
    MoveWindow(hBtnRunSeq_, right_x, ry, 110, 28, TRUE);
    MoveWindow(hBtnStopSeq_, right_x + 118, ry, 110, 28, TRUE);

    ry += 36;
    const int log_h = std::max(95, h - ry - 48);
    MoveWindow(hEditLog_, right_x, ry, right_w, log_h, TRUE);

    const int raw_y = h - pad - 28;
    MoveWindow(hEditRawCmd_, right_x, raw_y, std::max(120, right_w - 82), 28, TRUE);
    MoveWindow(hBtnSendRaw_, right_x + std::max(120, right_w - 82) + 6, raw_y, 76, 28, TRUE);
}

void NexusArmCppApp::renderViewportDoubleBuffered(HDC hdc, int w, int h) const {
    const int pad = 10;
    const int top_h = 34;
    const int slider_block_h = 165;
    const int vw = std::max(300, static_cast<int>(w * 0.56));
    const int vh = std::max(220, h - top_h - slider_block_h - pad * 3);
    const int vx = pad;
    const int vy = top_h + pad * 2;

    HDC mem_dc = CreateCompatibleDC(hdc);
    HBITMAP mem_bmp = CreateCompatibleBitmap(hdc, vw, vh);
    HGDIOBJ old_bmp = SelectObject(mem_dc, mem_bmp);

    HBRUSH bg_brush = CreateSolidBrush(RGB(11, 17, 30));
    RECT rc_full{0, 0, vw, vh};
    FillRect(mem_dc, &rc_full, bg_brush);
    DeleteObject(bg_brush);

    HPEN border_pen = CreatePen(PS_SOLID, 1, RGB(30, 41, 59));
    HGDIOBJ old_pen = SelectObject(mem_dc, border_pen);
    const int mid = vw / 2;
    Rectangle(mem_dc, 2, 2, mid - 2, vh - 2);
    Rectangle(mem_dc, mid + 2, 2, vw - 2, vh - 2);

    const ForwardKinematicsResult fk = kin_.computeFK(q_now_);
    const double max_r = kin_.params().upper_l + kin_.params().fore_l + kin_.params().wrist_l + 60.0;
    const double scale = std::min((mid - 30) * 0.85, (vh - 50) * 0.72) / std::max(1.0, max_r);

    const int base_x = static_cast<int>(mid * 0.34);
    const int base_y = static_cast<int>(vh * 0.80);
    HPEN arm_pen = CreatePen(PS_SOLID, 3, RGB(56, 189, 248));
    SelectObject(mem_dc, arm_pen);
    for (size_t i = 0; i + 1 < fk.joints.size(); ++i) {
        const double r0 = std::hypot(fk.joints[i].x, fk.joints[i].y);
        const double r1 = std::hypot(fk.joints[i + 1].x, fk.joints[i + 1].y);
        MoveToEx(mem_dc, static_cast<int>(base_x + r0 * scale), static_cast<int>(base_y - fk.joints[i].z * scale), nullptr);
        LineTo(mem_dc, static_cast<int>(base_x + r1 * scale), static_cast<int>(base_y - fk.joints[i + 1].z * scale));
    }

    const int pcx = mid + (vw - mid) / 2;
    const int pcy = vh / 2 + 6;
    HPEN xy_pen = CreatePen(PS_SOLID, 3, RGB(52, 211, 153));
    SelectObject(mem_dc, xy_pen);
    for (size_t i = 0; i + 1 < fk.joints.size(); ++i) {
        MoveToEx(mem_dc, static_cast<int>(pcx + fk.joints[i].x * scale), static_cast<int>(pcy - fk.joints[i].y * scale), nullptr);
        LineTo(mem_dc, static_cast<int>(pcx + fk.joints[i + 1].x * scale), static_cast<int>(pcy - fk.joints[i + 1].y * scale));
    }

    SetBkMode(mem_dc, TRANSPARENT);
    SetTextColor(mem_dc, RGB(226, 232, 240));
    char hdr[180];
    std::snprintf(hdr, sizeof(hdr), "ELEVATION R-Z (Pitch %.1f) | PLAN X-Y (Grip %.0f%%) | TCP (%.1f, %.1f, %.1f)",
                  fk.pitch_deg, grip_now_, fk.tcp.x, fk.tcp.y, fk.tcp.z);
    TextOutA(mem_dc, 12, 10, hdr, static_cast<int>(std::strlen(hdr)));

    BitBlt(hdc, vx, vy, vw, vh, mem_dc, 0, 0, SRCCOPY);

    SelectObject(mem_dc, old_pen);
    DeleteObject(arm_pen);
    DeleteObject(xy_pen);
    DeleteObject(border_pen);
    SelectObject(mem_dc, old_bmp);
    DeleteObject(mem_bmp);
    DeleteDC(mem_dc);
}

void NexusArmCppApp::appendLog(const std::string& text) {
    {
        std::lock_guard<std::mutex> lk(log_mtx_);
        pending_logs_.push_back(text);
    }
    if (hwnd_) {
        PostMessageA(hwnd_, WM_APP + 1, 0, 0);
    }
}

void NexusArmCppApp::flushLogsToEdit() {
    std::vector<std::string> batch;
    {
        std::lock_guard<std::mutex> lk(log_mtx_);
        batch.swap(pending_logs_);
    }
    if (batch.empty() || !hEditLog_) {
        return;
    }
    std::ostringstream oss;
    for (const auto& line : batch) {
        oss << line << "\r\n";
    }
    const std::string joined = oss.str();
    const int end_len = GetWindowTextLengthA(hEditLog_);
    SendMessageA(hEditLog_, EM_SETSEL, end_len, end_len);
    SendMessageA(hEditLog_, EM_REPLACESEL, FALSE, reinterpret_cast<LPARAM>(joined.c_str()));
}

void NexusArmCppApp::queueJointMove(const JointAngles4& q_goal, double grip_goal, double dur_s) {
    const double g1 = std::max(0.0, std::min(100.0, grip_goal));
    const auto pts = kin_.planJointMinJerk(q_now_, q_goal, dur_s, limits_);
    const double g0 = grip_now_;
    const size_t n = std::max<size_t>(1, pts.size());
    for (size_t i = 0; i < pts.size(); ++i) {
        const double s = ArmKinematicsEngine::minJerkAlpha(static_cast<double>(i + 1) / static_cast<double>(n));
        motion_queue_.push_back(MotionStep{pts[i], (1.0 - s) * g0 + s * g1});
    }
}

void NexusArmCppApp::queueCartMove(const JointAngles4& q_goal, double grip_goal, double dur_s) {
    const double g1 = std::max(0.0, std::min(100.0, grip_goal));
    std::vector<JointAngles4> pts;
    std::string reason;
    if (!kin_.planCartesianMinJerk(q_now_, q_goal, dur_s, limits_, pts, reason)) {
        appendLog("WARN " + reason + " -> fallback MOVJ");
        queueJointMove(q_goal, g1, dur_s);
        return;
    }
    const double g0 = grip_now_;
    const size_t n = std::max<size_t>(1, pts.size());
    for (size_t i = 0; i < pts.size(); ++i) {
        const double s = ArmKinematicsEngine::minJerkAlpha(static_cast<double>(i + 1) / static_cast<double>(n));
        motion_queue_.push_back(MotionStep{pts[i], (1.0 - s) * g0 + s * g1});
    }
}

void NexusArmCppApp::triggerHome(double dur_s) {
    stopSequence();
    motion_queue_.clear();
    JointAngles4 cursor_q = q_now_;
    for (int j : {3, 2, 1, 0}) {
        JointAngles4 step_q = cursor_q;
        step_q[static_cast<size_t>(j)] = 0.0;
        const auto pts = kin_.planJointMinJerk(cursor_q, step_q, dur_s * 0.55, limits_);
        for (const auto& pt : pts) {
            motion_queue_.push_back(MotionStep{pt, grip_now_});
        }
        cursor_q = step_q;
    }
    const auto final_pts = kin_.planJointMinJerk(cursor_q, JointAngles4{0.0, 0.0, 0.0, 0.0}, dur_s * 0.55, limits_);
    const size_t n = std::max<size_t>(1, final_pts.size());
    for (size_t i = 0; i < final_pts.size(); ++i) {
        const double s = ArmKinematicsEngine::minJerkAlpha(static_cast<double>(i + 1) / static_cast<double>(n));
        motion_queue_.push_back(MotionStep{final_pts[i], (1.0 - s) * grip_now_ + s * grip_home_});
    }
    appendLog("Queued safe HOME trajectory");
}

void NexusArmCppApp::triggerEstop() {
    stopSequence();
    motion_queue_.clear();
    udp_.sendCommand("ESTOP");
    appendLog("Sent ESTOP command");
}

void NexusArmCppApp::startSequence() {
    udp_.sendCommand("UNLOCK");
    const std::string raw = getWindowTextUtf8(hEditScript_);
    script_lines_.clear();
    std::istringstream iss(raw);
    std::string line;
    while (std::getline(iss, line)) {
        const std::string t = trimCopy(line);
        if (!t.empty() && t[0] != '#') {
            script_lines_.push_back(t);
        }
    }
    script_pc_ = 0;
    script_running_ = !script_lines_.empty();
    appendLog(script_running_ ? "Sequence started" : "Sequence empty");
}

void NexusArmCppApp::stopSequence() {
    script_running_ = false;
}

void NexusArmCppApp::pumpScriptLine() {
    if (!script_running_ || !motion_queue_.empty()) {
        return;
    }
    if (script_pc_ >= script_lines_.size()) {
        script_running_ = false;
        appendLog("Sequence finished");
        return;
    }

    std::string line = script_lines_[script_pc_++];
    for (char& ch : line) {
        if (ch == ',') {
            ch = ' ';
        }
    }
    std::istringstream ls(line);
    std::string op;
    ls >> op;
    for (char& c : op) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }

    if (op == "HOME") {
        double d = default_dur_;
        if (ls >> d) {}
        triggerHome(d);
    } else if (op == "GRIP") {
        double g = grip_now_;
        if (ls >> g) {
            queueJointMove(q_now_, g, default_dur_ * 0.5);
        }
    } else if (op == "MOVJ" || op == "MOVL") {
        JointAngles4 qg = q_now_;
        double d = default_dur_;
        if (ls >> qg[0] >> qg[1] >> qg[2] >> qg[3]) {
            if (ls >> d) {}
            if (op == "MOVJ") {
                queueJointMove(qg, grip_now_, d);
            } else {
                queueCartMove(qg, grip_now_, d);
            }
        }
    } else if (op == "PAUSE") {
        double sec = 0.3;
        if (ls >> sec) {
            const int ticks = std::max(1, static_cast<int>(std::llround(sec / 0.02)));
            for (int i = 0; i < ticks; ++i) {
                motion_queue_.push_back(MotionStep{q_now_, grip_now_});
            }
        }
    }
}

void NexusArmCppApp::captureWaypoint() {
    char name[32];
    std::snprintf(name, sizeof(name), "PT_%02zu", waypoints_.size() + 1);
    waypoints_.push_back(WaypointEntry{name, q_now_, grip_now_});
    char item[128];
    std::snprintf(item, sizeof(item), "%s [%.1f, %.1f, %.1f, %.1f] G=%.0f%%",
                  name, q_now_[0], q_now_[1], q_now_[2], q_now_[3], grip_now_);
    SendMessageA(hListPts_, LB_ADDSTRING, 0, reinterpret_cast<LPARAM>(item));
    appendLog(std::string("Captured waypoint ") + name);
}

void NexusArmCppApp::insertWaypointToScript() {
    const LRESULT sel = SendMessageA(hListPts_, LB_GETCURSEL, 0, 0);
    if (sel == LB_ERR || sel < 0 || static_cast<size_t>(sel) >= waypoints_.size()) {
        return;
    }
    const auto& wp = waypoints_[static_cast<size_t>(sel)];
    char buf[160];
    std::snprintf(buf, sizeof(buf), "\r\nMOVJ %.2f, %.2f, %.2f, %.2f, %.1f\r\nGRIP %.1f",
                  wp.q[0], wp.q[1], wp.q[2], wp.q[3], default_dur_, wp.grip_pct);
    const int end_len = GetWindowTextLengthA(hEditScript_);
    SendMessageA(hEditScript_, EM_SETSEL, end_len, end_len);
    SendMessageA(hEditScript_, EM_REPLACESEL, FALSE, reinterpret_cast<LPARAM>(buf));
}

void NexusArmCppApp::applyNvsConfig() {
    try {
        default_dur_ = std::stod(trimCopy(getWindowTextUtf8(hEditDur_)));
        j4_zero_ = std::stod(trimCopy(getWindowTextUtf8(hEditJ4Zero_)));
        grip_home_ = std::stod(trimCopy(getWindowTextUtf8(hEditGripHome_)));
    } catch (...) {
        appendLog("ERR invalid NVS parameters");
        return;
    }
    char c1[64], c2[64], c3[64];
    std::snprintf(c1, sizeof(c1), "CFG_J4_ZERO %.1f", j4_zero_);
    std::snprintf(c2, sizeof(c2), "CFG_GRIP_HOME %.1f", grip_home_);
    std::snprintf(c3, sizeof(c3), "CFG_DUR %.2f", default_dur_);
    udp_.sendCommand(c1);
    udp_.sendCommand(c2);
    udp_.sendCommand(c3);
    appendLog("Sent NVS calibration parameters");
}

void NexusArmCppApp::syncSlidersFromState() {
    slider_sync_guard_ = true;
    for (int i = 0; i < 4; ++i) {
        SendMessageA(hSliders_[i], TBM_SETPOS, TRUE, static_cast<LPARAM>(std::llround(q_now_[i] * 10.0)));
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.1f deg", q_now_[i]);
        SetWindowTextA(hAngleLabels_[i], buf);
    }
    SendMessageA(hSliderGrip_, TBM_SETPOS, TRUE, static_cast<LPARAM>(std::llround(grip_now_)));
    char gbuf[24];
    std::snprintf(gbuf, sizeof(gbuf), "%.0f%%", grip_now_);
    SetWindowTextA(hGripLabel_, gbuf);
    slider_sync_guard_ = false;
}

void NexusArmCppApp::onTick20ms() {
    pumpScriptLine();
    if (motion_queue_.empty()) {
        return;
    }
    const MotionStep step = motion_queue_.front();
    motion_queue_.pop_front();
    q_now_ = step.q;
    grip_now_ = step.grip_pct;

    const auto fk = kin_.computeFK(q_now_);
    tcp_trail_.push_back(fk.tcp);
    if (tcp_trail_.size() > 140) {
        tcp_trail_.erase(tcp_trail_.begin());
    }

    syncSlidersFromState();
    if (udp_.isConnected()) {
        char cmd[128];
        std::snprintf(cmd, sizeof(cmd), "MOVE %.2f,%.2f,%.2f,%.2f,%.1f,0.05",
                      q_now_[0], q_now_[1], q_now_[2], q_now_[3], grip_now_);
        udp_.sendCommand(cmd);
    }
    InvalidateRect(hwnd_, nullptr, FALSE);
}

LRESULT NexusArmCppApp::handleMessage(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch (msg) {
        case WM_CREATE:
            createControls(hwnd);
            return 0;
        case WM_SIZE:
            layoutControls(LOWORD(lParam), HIWORD(lParam));
            InvalidateRect(hwnd, nullptr, TRUE);
            return 0;
        case WM_PAINT: {
            PAINTSTRUCT ps{};
            HDC hdc = BeginPaint(hwnd, &ps);
            RECT rc{};
            GetClientRect(hwnd, &rc);
            renderViewportDoubleBuffered(hdc, rc.right - rc.left, rc.bottom - rc.top);
            EndPaint(hwnd, &ps);
            return 0;
        }
        case WM_TIMER:
            if (wParam == kTimerTickId) {
                onTick20ms();
            }
            return 0;
        case WM_APP + 1:
            flushLogsToEdit();
            return 0;
        case WM_HSCROLL: {
            if (slider_sync_guard_) {
                return 0;
            }
            HWND hCtl = reinterpret_cast<HWND>(lParam);
            for (int i = 0; i < 4; ++i) {
                if (hCtl == hSliders_[i]) {
                    const int pos = static_cast<int>(SendMessageA(hSliders_[i], TBM_GETPOS, 0, 0));
                    JointAngles4 target = q_now_;
                    target[static_cast<size_t>(i)] = static_cast<double>(pos) / 10.0;
                    motion_queue_.clear();
                    queueJointMove(target, grip_now_, std::max(0.25, default_dur_ * 0.5));
                    return 0;
                }
            }
            if (hCtl == hSliderGrip_) {
                const int gpos = static_cast<int>(SendMessageA(hSliderGrip_, TBM_GETPOS, 0, 0));
                motion_queue_.clear();
                queueJointMove(q_now_, static_cast<double>(gpos), std::max(0.25, default_dur_ * 0.5));
                return 0;
            }
            return 0;
        }
        case WM_COMMAND: {
            const int id = LOWORD(wParam);
            switch (id) {
                case ID_BTN_CONNECT: {
                    const std::string raw = trimCopy(getWindowTextUtf8(hEditIp_));
                    std::string host = raw;
                    unsigned short port = 7788;
                    const size_t colon = raw.find(':');
                    if (colon != std::string::npos) {
                        host = raw.substr(0, colon);
                        try {
                            port = static_cast<unsigned short>(std::stoi(raw.substr(colon + 1)));
                        } catch (...) {
                            port = 7788;
                        }
                    }
                    const bool ok = udp_.connectNode(host, port, [this](const std::string& line) {
                        appendLog("RX <- " + line);
                    });
                    appendLog(ok ? ("Connected W5500 UDP: " + host) : ("Connect failed: " + host));
                    return 0;
                }
                case ID_BTN_DISCONNECT:
                    udp_.disconnectNode();
                    appendLog("Disconnected UDP");
                    return 0;
                case ID_BTN_STATUS:
                    udp_.sendCommand("STATUS");
                    return 0;
                case ID_BTN_HOME:
                    triggerHome(default_dur_);
                    return 0;
                case ID_BTN_ESTOP:
                    triggerEstop();
                    return 0;
                case ID_BTN_SAVE_NVS:
                    applyNvsConfig();
                    return 0;
                case ID_BTN_CAPTURE_PT:
                    captureWaypoint();
                    return 0;
                case ID_BTN_INSERT_PT:
                    insertWaypointToScript();
                    return 0;
                case ID_BTN_RUN_SEQ:
                    startSequence();
                    return 0;
                case ID_BTN_STOP_SEQ:
                    stopSequence();
                    appendLog("Sequence stopped");
                    return 0;
                case ID_BTN_SEND_RAW: {
                    const std::string cmd = trimCopy(getWindowTextUtf8(hEditRawCmd_));
                    if (!cmd.empty()) {
                        udp_.sendCommand(cmd);
                        appendLog("TX -> " + cmd);
                    }
                    return 0;
                }
                default:
                    break;
            }
            return 0;
        }
        case WM_DESTROY:
            PostQuitMessage(0);
            return 0;
        default:
            return DefWindowProcA(hwnd, msg, wParam, lParam);
    }
}
