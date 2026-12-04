#define UNICODE
#define _UNICODE
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <commctrl.h>
#include <winhttp.h>
#include <string>
#include <vector>
#include <thread>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <cwchar>
#pragma comment(lib, "comctl32.lib")
#pragma comment(lib, "winhttp.lib")

#define IDC_IP 1001
#define IDC_CONN 1002
#define IDC_STATUS 1003
#define IDC_SLIDER 1100
#define IDC_ANGLE 1200
#define IDC_APPLY 1300
#define IDC_SPEED 1400
#define IDC_SPEED_LBL 1401
#define IDC_HOME 1500
#define IDC_STOP 1501
#define IDC_LOG 1600
#define IDC_PEDIT 2000
#define IDC_PUP 2001
#define IDC_PRUN 2002
#define IDC_PPAUSE 2003
#define IDC_PRESUME 2004
#define IDC_PSTEP 2005
#define IDC_PSTOP 2006
#define IDC_PTEACH 2007
#define IDC_PSTAT 2008
#define IDC_PERR 2009
#define IDC_PSRAM 2010

#define WM_CONN_DONE (WM_APP+1)
#define WM_SERVO_DONE (WM_APP+2)
#define WM_ACT_DONE (WM_APP+3)
#define WM_PROG_MSG (WM_APP+4)
#define WM_PROG_STATUS (WM_APP+5)

static const int N = 6;
static const wchar_t* NAMES[N] = {
    L"\u5e95\u5ea7 J1", L"\u80a9\u5173\u8282 J2", L"\u8098\u5173\u8282 J3",
    L"\u8155\u4fef\u4ef0 J4", L"\u8155\u65cb\u8f6c J5", L"\u5939\u722a J6"
};

HWND g_main=0, g_sliders[N]={0}, g_labels[N]={0};
HWND g_ip=0, g_status=0, g_speed=0, g_speedLbl=0, g_log=0, g_connBtn=0;
HWND g_pedit=0, g_pstat=0, g_perr=0, g_psram=0;
HBRUSH g_editBrush=0;
std::atomic<bool> g_connected{false}, g_busy{false}, g_pollBusy{false};
std::wstring g_host=L"192.168.1.100";
int g_port=80, g_speedVal=50;

struct ProgInfo { int state=-1,line=-1,total=-1,psram=0; std::wstring err; };
ProgInfo g_pi;
char g_teach[128] = {0};

// ================= HTTP =================
std::string HttpReq(const std::wstring& host, int port, const std::wstring& path,
                    const std::wstring& method, const std::string& body, int tmo=3000) {
    std::string out;
    HINTERNET hS = WinHttpOpen(L"ArmUI/1.0", WINHTTP_ACCESS_TYPE_DEFAULT_PROXY,
                               WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if(!hS) return out;
    WinHttpSetTimeouts(hS, tmo, tmo, tmo, tmo);
    HINTERNET hC = WinHttpConnect(hS, host.c_str(), (INTERNET_PORT)port, 0);
    if(!hC){ WinHttpCloseHandle(hS); return out; }
    HINTERNET hR = WinHttpOpenRequest(hC, method.c_str(), path.c_str(), NULL,
        WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, 0);
    if(!hR){ WinHttpCloseHandle(hC); WinHttpCloseHandle(hS); return out; }
    std::wstring hdrs = L"Content-Type: application/json\r\n";
    BOOL ok = WinHttpSendRequest(hR, hdrs.c_str(), (DWORD)-1L,
        body.empty()?(LPVOID)NULL:(LPVOID)body.c_str(),
        (DWORD)body.size(), (DWORD)body.size(), 0);
    if(ok) ok = WinHttpReceiveResponse(hR, NULL);
    if(ok) {
        DWORD avail=0;
        do {
            avail=0;
            if(!WinHttpQueryDataAvailable(hR, &avail)) break;
            if(avail==0) break;
            char* buf = new char[avail+1];
            DWORD rd=0;
            WinHttpReadData(hR, buf, avail, &rd);
            buf[rd]=0;
            out.append(buf, rd);
            delete[] buf;
        } while(avail>0);
    }
    WinHttpCloseHandle(hR);
    WinHttpCloseHandle(hC);
    WinHttpCloseHandle(hS);
    return out;
}

void AppendLog(const std::wstring& s) {
    if(!g_log) return;
    int len = GetWindowTextLengthW(g_log);
    SendMessageW(g_log, EM_SETSEL, (WPARAM)len, (LPARAM)len);
    std::wstring line = s + L"\r\n";
    SendMessageW(g_log, EM_REPLACESEL, FALSE, (LPARAM)line.c_str());
    SendMessageW(g_log, EM_SCROLLCARET, 0, 0);
}

// ================= JSON helpers =================
static std::string WToUtf8(const std::wstring& w){
    if(w.empty()) return "";
    int n = WideCharToMultiByte(CP_UTF8,0,w.c_str(),(int)w.size(),NULL,0,NULL,NULL);
    std::string s; s.resize(n);
    WideCharToMultiByte(CP_UTF8,0,w.c_str(),(int)w.size(),&s[0],n,NULL,NULL);
    return s;
}
static std::wstring Utf8ToW(const std::string& s){
    if(s.empty()) return L"";
    int n = MultiByteToWideChar(CP_UTF8,0,s.c_str(),(int)s.size(),NULL,0);
    std::wstring w; w.resize(n);
    MultiByteToWideChar(CP_UTF8,0,s.c_str(),(int)s.size(),&w[0],n);
    return w;
}
static std::string JsonEscape(const std::string& in){
    std::string o; o.reserve(in.size()+16);
    for(size_t k=0;k<in.size();k++){
        char c=in[k];
        switch(c){
        case '\\': o+="\\\\"; break;
        case '"':  o+="\\\""; break;
        case '\n': o+="\\n";  break;
        case '\r': break;
        case '\t': o+="\\t";  break;
        default:   o+=c;
        }
    }
    return o;
}
static int FindNum(const std::string& s, const char* key){
    size_t p = s.find(key);
    if(p==std::string::npos) return -1;
    return atoi(s.c_str()+p+strlen(key));
}
static std::string FindQuote(const std::string& s, const char* key){
    size_t p = s.find(key);
    if(p==std::string::npos) return "";
    p += strlen(key);
    size_t e = s.find('"', p);
    if(e==std::string::npos) return "";
    return s.substr(p, e-p);
}
static ProgInfo ParseProg(const std::string& r){
    ProgInfo pi;
    pi.state=FindNum(r,"\"state\":");
    pi.line =FindNum(r,"\"line\":");
    pi.total=FindNum(r,"\"total\":");
    pi.psram=FindNum(r,"\"psramFree\":");
    std::string e=FindQuote(r,"\"error\":\"");
    if(!e.empty()) pi.err=Utf8ToW(e);
    return pi;
}

// ================= ACTIONS =================
void DoConnect() {
    if(g_busy) return;
    if(g_connected.load()) {
        g_connected=false;
        SetWindowTextW(g_status, L"\u672a\u8fde\u63a5");
        SetWindowTextW(g_connBtn, L"\u8fde\u63a5");
        AppendLog(L"\u25cf \u5df2\u65ad\u5f00");
        return;
    }
    wchar_t ip[64]={0};
    GetWindowTextW(g_ip, ip, 64);
    if(wcslen(ip)==0){ MessageBoxW(g_main, L"\u8bf7\u8f93\u5165 IP", L"\u63d0\u793a", MB_OK); return; }
    g_host = ip;
    g_busy=true;
    SetWindowTextW(g_status, L"\u8fde\u63a5\u4e2d...");
    SetWindowTextW(g_connBtn, L"...");
    EnableWindow(g_connBtn, FALSE);
    std::thread([]{
        std::string r = HttpReq(g_host, g_port, L"/api/status", L"GET", "");
        bool ok = !r.empty() && r.find("servos")!=std::string::npos;
        g_connected=ok; g_busy=false;
        PostMessageW(g_main, WM_CONN_DONE, ok?1:0, 0);
    }).detach();
}

void DoApply(int i) {
    if(!g_connected.load()){ MessageBoxW(g_main, L"\u8bf7\u5148\u8fde\u63a5", L"\u63d0\u793a", MB_OK); return; }
    int a = (int)SendMessageW(g_sliders[i], TBM_GETPOS, 0, 0);
    int sp = g_speedVal;
    std::wstring path = L"/api/servo/" + std::to_wstring(i) + L"/angle";
    std::string body = "{\"angle\":" + std::to_string(a) + ",\"speed\":" + std::to_string(sp) + "}";
    std::wstring host = g_host; int port = g_port;
    std::thread([path, body, host, port, i, a]{
        HttpReq(host, port, path, L"POST", body);
        PostMessageW(g_main, WM_SERVO_DONE, (WPARAM)i, (LPARAM)a);
    }).detach();
}

void DoHome() {
    if(!g_connected.load()) return;
    std::wstring host=g_host; int port=g_port;
    std::thread([host, port]{
        HttpReq(host, port, L"/api/home", L"POST", "{}");
        PostMessageW(g_main, WM_ACT_DONE, 1, 0);
    }).detach();
}

void DoStop() {
    if(!g_connected.load()) return;
    std::wstring host=g_host; int port=g_port;
    std::thread([host, port]{
        HttpReq(host, port, L"/api/stop", L"POST", "{}");
        PostMessageW(g_main, WM_ACT_DONE, 2, 0);
    }).detach();
}

// ---- program panel ----
void DoProgUpload() {
    if(!g_connected.load()){ MessageBoxW(g_main, L"\u8bf7\u5148\u8fde\u63a5", L"\u63d0\u793a", MB_OK); return; }
    int len = GetWindowTextLengthW(g_pedit);
    if(len<=0){ AppendLog(L"\u7a0b\u5e8f\u4e3a\u7a7a"); return; }
    std::vector<wchar_t> buf((size_t)len+1);
    GetWindowTextW(g_pedit, buf.data(), len+1);
    std::wstring code(buf.data());
    std::string u8 = WToUtf8(code);
    std::string body = "{\"name\":\"main\",\"code\":\"" + JsonEscape(u8) + "\"}";
    std::wstring host=g_host; int port=g_port;
    std::thread([body, host, port]{
        std::string r = HttpReq(host, port, L"/api/program", L"POST", body, 8000);
        bool ok = r.find("\"ok\"")!=std::string::npos || r.find("\"status\"")!=std::string::npos;
        PostMessageW(g_main, WM_PROG_MSG, ok?1:2, 0);
    }).detach();
}

void DoProgCmd(const wchar_t* pathSuffix, int msgKind) {
    if(!g_connected.load()){ MessageBoxW(g_main, L"\u8bf7\u5148\u8fde\u63a5", L"\u63d0\u793a", MB_OK); return; }
    std::wstring host=g_host; int port=g_port;
    std::wstring path = std::wstring(pathSuffix);
    std::thread([host, port, path, msgKind]{
        HttpReq(host, port, path, L"POST", "{}");
        PostMessageW(g_main, WM_PROG_MSG, (WPARAM)msgKind, 0);
    }).detach();
}

void DoTeach() {
    if(!g_connected.load()){ MessageBoxW(g_main, L"\u8bf7\u5148\u8fde\u63a5", L"\u63d0\u793a", MB_OK); return; }
    std::wstring host=g_host; int port=g_port;
    std::wstring path = L"/api/teach?v=" + std::to_wstring(g_speedVal);
    std::thread([host, port, path]{
        std::string r = HttpReq(host, port, path, L"GET", "");
        std::string line = FindQuote(r, "\"line\":\"");
        if(!line.empty()){
            strncpy(g_teach, line.c_str(), 127);
            PostMessageW(g_main, WM_PROG_MSG, 3, 0);
        }
    }).detach();
}

// ================= UI =================
HWND MakeLabel(HWND parent, HINSTANCE hInst, const wchar_t* text,
               int x, int y, int w, int h, HFONT font) {
    HWND hw = CreateWindowExW(0, L"STATIC", text,
        WS_CHILD|WS_VISIBLE|SS_LEFT, x, y, w, h, parent, NULL, hInst, NULL);
    SendMessageW(hw, WM_SETFONT, (WPARAM)font, TRUE);
    return hw;
}
HWND MakeBtn(HWND parent, HINSTANCE hInst, const wchar_t* text,
             int x, int y, int w, int h, int id, HFONT font) {
    HWND hw = CreateWindowExW(0, L"BUTTON", text,
        WS_CHILD|WS_VISIBLE|BS_PUSHBUTTON, x, y, w, h,
        parent, (HMENU)(INT_PTR)id, hInst, NULL);
    SendMessageW(hw, WM_SETFONT, (WPARAM)font, TRUE);
    return hw;
}

void CreateUI(HWND hWnd, HINSTANCE hInst) {
    HFONT f = CreateFontW(-15, 0, 0, 0, FW_NORMAL, 0, 0, 0,
        DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
        CLEARTYPE_QUALITY, DEFAULT_PITCH|FF_SWISS, L"Microsoft YaHei");
    HFONT fb = CreateFontW(-16, 0, 0, 0, FW_BOLD, 0, 0, 0,
        DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
        CLEARTYPE_QUALITY, DEFAULT_PITCH|FF_SWISS, L"Microsoft YaHei");
    HFONT fmono = CreateFontW(-13, 0, 0, 0, FW_NORMAL, 0, 0, 0,
        DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
        CLEARTYPE_QUALITY, FIXED_PITCH|FF_MODERN, L"Consolas");

    // ---- top ----
    MakeLabel(hWnd, hInst, L"IP:", 16, 20, 30, 24, f);
    g_ip = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", g_host.c_str(),
        WS_CHILD|WS_VISIBLE|ES_AUTOHSCROLL, 50, 18, 180, 26,
        hWnd, (HMENU)IDC_IP, hInst, NULL);
    SendMessageW(g_ip, WM_SETFONT, (WPARAM)f, TRUE);

    g_connBtn = MakeBtn(hWnd, hInst, L"\u8fde\u63a5", 240, 18, 80, 28, IDC_CONN, f);
    g_status = MakeLabel(hWnd, hInst, L"\u672a\u8fde\u63a5", 330, 20, 260, 24, fb);

    // ---- left: servos ----
    int rowY = 60;
    for(int i=0; i<N; i++) {
        int y = rowY + i*46;
        MakeLabel(hWnd, hInst, NAMES[i], 16, y+8, 110, 24, f);
        g_sliders[i] = CreateWindowExW(0, TRACKBAR_CLASSW, L"",
            WS_CHILD|WS_VISIBLE|TBS_HORZ|TBS_NOTICKS, 130, y, 440, 36,
            hWnd, (HMENU)(INT_PTR)(IDC_SLIDER+i), hInst, NULL);
        SendMessageW(g_sliders[i], TBM_SETRANGE, TRUE, MAKELONG(0, 180));
        SendMessageW(g_sliders[i], TBM_SETPOS, TRUE, 90);
        g_labels[i] = MakeLabel(hWnd, hInst, L"90\u00b0",
            576, y+6, 56, 24, fb);
        MakeBtn(hWnd, hInst, L"\u5e94\u7528", 636, y+4, 70, 28, IDC_APPLY+i, f);
    }

    int speedY = rowY + N*46 + 8;
    MakeLabel(hWnd, hInst, L"\u901f\u5ea6:", 16, speedY+6, 50, 24, f);
    g_speed = CreateWindowExW(0, TRACKBAR_CLASSW, L"",
        WS_CHILD|WS_VISIBLE|TBS_HORZ|TBS_NOTICKS, 70, speedY, 380, 36,
        hWnd, (HMENU)IDC_SPEED, hInst, NULL);
    SendMessageW(g_speed, TBM_SETRANGE, TRUE, MAKELONG(1, 100));
    SendMessageW(g_speed, TBM_SETPOS, TRUE, 50);
    g_speedLbl = MakeLabel(hWnd, hInst, L"50%", 456, speedY+6, 50, 24, fb);

    int btnY = speedY + 44;
    MakeBtn(hWnd, hInst, L"\u5f52\u4f4d (Home)", 16, btnY, 110, 30, IDC_HOME, f);
    MakeBtn(hWnd, hInst, L"\u6025\u505c (Stop)", 132, btnY, 110, 30, IDC_STOP, f);

    int logY = btnY + 40;
    MakeLabel(hWnd, hInst, L"\u64cd\u4f5c\u65e5\u5fd7:", 16, logY, 100, 22, f);
    g_log = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", L"",
        WS_CHILD|WS_VISIBLE|WS_VSCROLL|ES_MULTILINE|ES_READONLY|ES_AUTOVSCROLL,
        16, logY+22, 700, 200, hWnd, (HMENU)IDC_LOG, hInst, NULL);
    SendMessageW(g_log, WM_SETFONT, (WPARAM)fmono, TRUE);

    // ---- right: program panel ----
    int px = 750;
    MakeLabel(hWnd, hInst,
        L"RAPID \u7a0b\u5e8f\u9762\u677f (PSRAM)",
        px, 60, 300, 24, fb);

    const wchar_t* SAMPLE =
        L"! DEMO LOOP\r\n"
        L"Label LOOP\r\n"
        L"MoveJ 90,30,110,90,90,90, v60\r\n"
        L"WaitTime 500\r\n"
        L"SetDO 15, HIGH\r\n"
        L"WaitTime 300\r\n"
        L"SetDO 15, LOW\r\n"
        L"Jump LOOP\r\n"
        L"END\r\n";

    g_pedit = CreateWindowExW(WS_EX_CLIENTEDGE, L"EDIT", SAMPLE,
        WS_CHILD|WS_VISIBLE|WS_VSCROLL|WS_HSCROLL|
        ES_MULTILINE|ES_AUTOVSCROLL|ES_AUTOHSCROLL|ES_WANTRETURN,
        px, 88, 470, 340, hWnd, (HMENU)IDC_PEDIT, hInst, NULL);
    SendMessageW(g_pedit, WM_SETFONT, (WPARAM)fmono, TRUE);

    int pby = 436;
    MakeBtn(hWnd, hInst, L"\u4e0a\u4f20",    px,       pby, 110, 30, IDC_PUP,     f);
    MakeBtn(hWnd, hInst, L"\u8fd0\u884c",    px+118,   pby, 110, 30, IDC_PRUN,    f);
    MakeBtn(hWnd, hInst, L"\u6682\u505c",    px+236,   pby, 110, 30, IDC_PPAUSE,  f);
    MakeBtn(hWnd, hInst, L"\u7ee7\u7eed",    px+354,   pby, 110, 30, IDC_PRESUME, f);
    MakeBtn(hWnd, hInst, L"\u5355\u6b65",    px,       pby+38, 110, 30, IDC_PSTEP,  f);
    MakeBtn(hWnd, hInst, L"\u505c\u6b62",    px+118,   pby+38, 110, 30, IDC_PSTOP,  f);
    MakeBtn(hWnd, hInst, L"\u63d2\u5165\u793a\u6559", px+236, pby+38, 228, 30, IDC_PTEACH, f);

    g_pstat = MakeLabel(hWnd, hInst, L"\u5f85\u673a", px, pby+82, 470, 24, fb);
    g_perr  = MakeLabel(hWnd, hInst, L"",           px, pby+108, 470, 22, f);
    g_psram = MakeLabel(hWnd, hInst, L"PSRAM --",   px, pby+132, 470, 22, f);

    SetTimer(hWnd, 1, 500, NULL);
}

// ================= WndProc =================
LRESULT CALLBACK WndProc(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam) {
    switch(msg) {
    case WM_CREATE:
        g_main = hWnd;
        g_editBrush = CreateSolidBrush(RGB(13,17,23));
        CreateUI(hWnd, ((LPCREATESTRUCT)lParam)->hInstance);
        return 0;

    case WM_TIMER:
        if(g_connected.load() && !g_pollBusy.exchange(true)) {
            std::wstring host=g_host; int port=g_port;
            std::thread([host, port]{
                std::string r = HttpReq(host, port, L"/api/program/status", L"GET", "");
                ProgInfo pi = ParseProg(r);
                if(pi.state>=0) g_pi = pi;
                g_pollBusy=false;
                PostMessageW(g_main, WM_PROG_STATUS, 0, 0);
            }).detach();
        }
        return 0;

    case WM_HSCROLL: {
        HWND hS = (HWND)lParam;
        for(int i=0; i<N; i++) {
            if(hS == g_sliders[i]) {
                int v = (int)SendMessageW(hS, TBM_GETPOS, 0, 0);
                wchar_t buf[16];
                swprintf_s(buf, L"%d\u00b0", v);
                SetWindowTextW(g_labels[i], buf);
                return 0;
            }
        }
        if(hS == g_speed) {
            g_speedVal = (int)SendMessageW(hS, TBM_GETPOS, 0, 0);
            wchar_t buf[16];
            swprintf_s(buf, L"%d%%", g_speedVal);
            SetWindowTextW(g_speedLbl, buf);
            return 0;
        }
        break;
    }

    case WM_COMMAND: {
        int id = LOWORD(wParam);
        if(id == IDC_CONN)            DoConnect();
        else if(id >= IDC_APPLY && id < IDC_APPLY+N) DoApply(id - IDC_APPLY);
        else if(id == IDC_HOME)       DoHome();
        else if(id == IDC_STOP)       DoStop();
        else if(id == IDC_PUP)        DoProgUpload();
        else if(id == IDC_PRUN)       DoProgCmd(L"/api/program/run?name=main", 10);
        else if(id == IDC_PPAUSE)     DoProgCmd(L"/api/program/ctl?cmd=pause", 11);
        else if(id == IDC_PRESUME)    DoProgCmd(L"/api/program/ctl?cmd=resume", 12);
        else if(id == IDC_PSTEP)      DoProgCmd(L"/api/program/ctl?cmd=step", 13);
        else if(id == IDC_PSTOP)      DoProgCmd(L"/api/program/ctl?cmd=stop", 14);
        else if(id == IDC_PTEACH)     DoTeach();
        return 0;
    }

    case WM_CONN_DONE: {
        EnableWindow(g_connBtn, TRUE);
        if(wParam==1) {
            SetWindowTextW(g_status, L"\u25cf \u5df2\u8fde\u63a5");
            SetWindowTextW(g_connBtn, L"\u65ad\u5f00");
            AppendLog(L"\u2713 \u5df2\u8fde\u63a5 " + g_host);
        } else {
            SetWindowTextW(g_status, L"\u2717 \u8fde\u63a5\u5931\u8d25");
            SetWindowTextW(g_connBtn, L"\u8fde\u63a5");
            AppendLog(L"\u2717 \u8fde\u63a5\u5931\u8d25");
        }
        return 0;
    }

    case WM_SERVO_DONE: {
        wchar_t buf[64];
        swprintf_s(buf, L"J%d -> %d\u00b0", (int)wParam+1, (int)lParam);
        AppendLog(buf);
        return 0;
    }

    case WM_ACT_DONE: {
        if(wParam==1) {
            AppendLog(L"\u5f52\u4f4d\u5df2\u53d1\u9001");
            for(int i=0; i<N; i++) {
                SendMessageW(g_sliders[i], TBM_SETPOS, TRUE, 90);
                SetWindowTextW(g_labels[i], L"90\u00b0");
            }
        } else {
            AppendLog(L"\u6025\u505c\u5df2\u53d1\u9001");
        }
        return 0;
    }

    case WM_PROG_MSG: {
        switch(wParam){
        case 1: AppendLog(L"\u2713 \u4e0a\u4f20\u6210\u529f"); break;
        case 2: AppendLog(L"\u2717 \u4e0a\u4f20\u5931\u8d25"); break;
        case 10: AppendLog(L"\u8fd0\u884c\u5df2\u53d1\u9001"); break;
        case 11: AppendLog(L"\u6682\u505c\u5df2\u53d1\u9001"); break;
        case 12: AppendLog(L"\u7ee7\u7eed\u5df2\u53d1\u9001"); break;
        case 13: AppendLog(L"\u5355\u6b65\u5df2\u53d1\u9001"); break;
        case 14: AppendLog(L"\u7a0b\u5e8f\u505c\u6b62\u5df2\u53d1\u9001"); break;
        case 3: {
            int len = GetWindowTextLengthW(g_pedit);
            std::vector<wchar_t> buf((size_t)len+1);
            GetWindowTextW(g_pedit, buf.data(), len+1);
            std::wstring cur(buf.data());
            int need = MultiByteToWideChar(CP_UTF8,0,g_teach,-1,NULL,0);
            if(need>1){
                std::vector<wchar_t> tw((size_t)need);
                MultiByteToWideChar(CP_UTF8,0,g_teach,-1,tw.data(),need);
                if(!cur.empty() && cur.back()!=L'\n') cur += L"\r\n";
                cur += tw.data();
                SetWindowTextW(g_pedit, cur.c_str());
                AppendLog(L"\u2713 \u5df2\u63d2\u5165\u793a\u6559\u884c");
            }
            break; }
        }
        return 0;
    }

    case WM_PROG_STATUS: {
        const wchar_t* st;
        switch(g_pi.state){
        case 1: st=L"\u25b6 \u8fd0\u884c\u4e2d"; break;
        case 2: st=L"\u23f8 \u6682\u505c"; break;
        case 3: st=L"\u2713 \u5df2\u5b8c\u6210"; break;
        case 4: st=L"\u2717 \u9519\u8bef"; break;
        default: st=L"\u5f85\u673a"; break;
        }
        wchar_t b1[128];
        swprintf_s(b1, L"%s | \u884c %d/%d", st, g_pi.line, g_pi.total);
        SetWindowTextW(g_pstat, b1);
        SetWindowTextW(g_perr, g_pi.err.c_str());
        wchar_t b2[64];
        swprintf_s(b2, L"PSRAM \u5269\u4f59 %d KB", g_pi.psram/1024);
        SetWindowTextW(g_psram, b2);
        return 0;
    }

    case WM_CTLCOLORSTATIC: {
        HDC hdc = (HDC)wParam;
        SetTextColor(hdc, RGB(230,237,243));
        SetBkColor(hdc, RGB(22,27,34));
        return (LRESULT)GetStockObject(NULL_BRUSH);
    }

    case WM_CTLCOLOREDIT: {
        HDC hdc = (HDC)wParam;
        SetTextColor(hdc, RGB(230,237,243));
        SetBkColor(hdc, RGB(13,17,23));
        return (LRESULT)g_editBrush;
    }

    case WM_ERASEBKGND: {
        HDC hdc = (HDC)wParam;
        RECT rc;
        GetClientRect(hWnd, &rc);
        HBRUSH b = CreateSolidBrush(RGB(22,27,34));
        FillRect(hdc, &rc, b);
        DeleteObject(b);
        return 1;
    }

    case WM_DESTROY:
        KillTimer(hWnd, 1);
        if(g_editBrush) DeleteObject(g_editBrush);
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hWnd, msg, wParam, lParam);
}

int WINAPI wWinMain(HINSTANCE hInst, HINSTANCE, PWSTR, int nShow) {
    SetProcessDPIAware();
    INITCOMMONCONTROLSEX icc = { sizeof(icc), ICC_BAR_CLASSES };
    InitCommonControlsEx(&icc);

    WNDCLASSEXW wc = { sizeof(wc) };
    wc.lpfnWndProc = WndProc;
    wc.hInstance = hInst;
    wc.hCursor = LoadCursor(NULL, IDC_ARROW);
    wc.hbrBackground = NULL;
    wc.lpszClassName = L"ArmUIClass";
    wc.hIcon = LoadIcon(NULL, IDI_APPLICATION);
    RegisterClassExW(&wc);

    int w=1280, h=810;
    int sx = (GetSystemMetrics(SM_CXSCREEN)-w)/2;
    int sy = (GetSystemMetrics(SM_CYSCREEN)-h)/2;

    HWND hWnd = CreateWindowExW(0, L"ArmUIClass",
        L"ESP32-S3 \u673a\u68b0\u81c2\u4e0a\u4f4d\u673a \u00b7 RAPID \u7a0b\u5e8f\u9762\u677f",
        WS_OVERLAPPED|WS_CAPTION|WS_SYSMENU|WS_MINIMIZEBOX,
        sx, sy, w, h, NULL, NULL, hInst, NULL);
    if(!hWnd) return 1;

    ShowWindow(hWnd, nShow);
    UpdateWindow(hWnd);

    MSG m;
    while(GetMessageW(&m, NULL, 0, 0)) {
        TranslateMessage(&m);
        DispatchMessageW(&m);
    }
    return (int)m.wParam;
}