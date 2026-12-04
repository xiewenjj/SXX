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
#include <mutex>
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
std::mutex g_piLock;

// ================= HTTP =================
struct HttpResult {
    bool ok = false;
    DWORD status = 0;
    std::string body;
    std::wstring err;
};

static std::wstring WinErrText(DWORD e) {
    if (e == ERROR_WINHTTP_TIMEOUT)                 return L"\u8d85\u65f6";
    if (e == ERROR_WINHTTP_CANNOT_CONNECT)          return L"\u65e0\u6cd5\u8fde\u63a5(\u7aef\u53e3\u672a\u76d1\u542c\u6216\u4e0d\u53ef\u8fbe)";
    if (e == ERROR_WINHTTP_NAME_NOT_RESOLVED)       return L"IP \u65e0\u6cd5\u89e3\u6790";
    if (e == ERROR_WINHTTP_CONNECTION_ERROR)        return L"\u8fde\u63a5\u88ab\u62d2\u7edd";
    if (e == ERROR_WINHTTP_INVALID_SERVER_RESPONSE) return L"\u670d\u52a1\u5668\u54cd\u5e94\u65e0\u6548";
    if (e == ERROR_WINHTTP_SECURE_FAILURE)          return L"TLS \u5931\u8d25";
    wchar_t b[128];
    swprintf_s(b, L"WinHTTP \u9519\u8bef %lu", e);
    return b;
}

HttpResult HttpReqEx(const std::wstring& host, int port, const std::wstring& path,
                     const std::wstring& method, const std::string& body, int tmo=3000) {
    HttpResult hr;
    HINTERNET hS = WinHttpOpen(L"ArmUI/1.0", WINHTTP_ACCESS_TYPE_NO_PROXY,
                               WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if(!hS) { hr.err = L"WinHttpOpen \u5931\u8d25"; return hr; }
    WinHttpSetTimeouts(hS, tmo, tmo, tmo, tmo);

    HINTERNET hC = WinHttpConnect(hS, host.c_str(), (INTERNET_PORT)port, 0);
    if(!hC) { hr.err = L"WinHttpConnect \u5931\u8d25"; WinHttpCloseHandle(hS); return hr; }

    HINTERNET hR = WinHttpOpenRequest(hC, method.c_str(), path.c_str(), NULL,
        WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, 0);
    if(!hR) { hr.err = L"WinHttpOpenRequest \u5931\u8d25";
              WinHttpCloseHandle(hC); WinHttpCloseHandle(hS); return hr; }

    const wchar_t* hdrs = L"Content-Type: application/json\r\nConnection: close\r\n";
    LPVOID pBody = body.empty() ? NULL : (LPVOID)body.c_str();
    DWORD  cbBody = (DWORD)body.size();

    BOOL ok = WinHttpSendRequest(hR, hdrs, (DWORD)-1L, pBody, cbBody, cbBody, 0);
    if(!ok) { hr.err = WinErrText(GetLastError()); }
    else {
        ok = WinHttpReceiveResponse(hR, NULL);
        if(!ok) hr.err = WinErrText(GetLastError());
    }

    if(ok) {
        DWORD status = 0, sz = sizeof(status);
        if(WinHttpQueryHeaders(hR, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                               WINHTTP_HEADER_NAME_BY_INDEX, &status, &sz, WINHTTP_NO_HEADER_INDEX))
            hr.status = status;

        for(;;) {
            DWORD avail = 0;
            if(!WinHttpQueryDataAvailable(hR, &avail)) break;
            if(avail == 0) break;
            std::string chunk; chunk.resize(avail);
            DWORD rd = 0;
            if(!WinHttpReadData(hR, &chunk[0], avail, &rd) || rd == 0) break;
            hr.body.append(chunk.data(), rd);
        }
        hr.ok = (hr.status == 200);
        if(hr.ok && hr.body.empty()) { hr.ok = false; hr.err = L"\u54cd\u5e94\u4e3a\u7a7a"; }
    }

    WinHttpCloseHandle(hR);
    WinHttpCloseHandle(hC);
    WinHttpCloseHandle(hS);
    return hr;
}

std::string HttpReq(const std::wstring& host, int port, const std::wstring& path,
                    const std::wstring& method, const std::string& body, int tmo=3000) {
    return HttpReqEx(host, port, path, method, body, tmo).body;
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

// 精确定位 "key" : value，避免 total 误匹配 subtotal
static const char* FindKeyValue(const std::string& s, const char* key) {
    size_t klen = strlen(key);
    size_t pos = 0;
    while((pos = s.find(key, pos)) != std::string::npos) {
        bool leftOk = (pos == 0) || s[pos-1] == '"' || s[pos-1] == '{' ||
                      s[pos-1] == ',' || s[pos-1] == ' ' || s[pos-1] == '\n' || s[pos-1] == '\t';
        if(leftOk) {
            size_t p = pos + klen;
            while(p < s.size() && (s[p]==' '||s[p]=='\t')) p++;
            if(p < s.size() && s[p] == ':') {
                p++;
                while(p < s.size() && (s[p]==' '||s[p]=='\t'||s[p]=='\n'||s[p]=='\r')) p++;
                return s.c_str() + p;
            }
        }
        pos += klen;
    }
    return NULL;
}

static int FindNum(const std::string& s, const char* key){
    const char* v = FindKeyValue(s, key);
    if(!v) return -1;
    char* end = NULL;
    long n = strtol(v, &end, 10);
    if(end == v) return -1;
    return (int)n;
}

static std::string FindStr(const std::string& s, const char* key){
    const char* v = FindKeyValue(s, key);
    if(!v || *v != '"') return "";
    v++;
    const char* e = v;
    while(*e && *e != '"') {
        if(*e == '\\' && e[1]) e++;
        e++;
    }
    return std::string(v, (size_t)(e - v));
}

static ProgInfo ParseProg(const std::string& r){
    ProgInfo pi;
    pi.state=FindNum(r,"state");
    pi.line =FindNum(r,"line");
    pi.total=FindNum(r,"total");
    pi.psram=FindNum(r,"psramFree");
    std::string e=FindStr(r,"error");
    if(!e.empty()) pi.err=Utf8ToW(e);
    return pi;
}

// ================= 地址解析 =================
static void SplitHostPort(const std::wstring& raw, std::wstring& host, int& port) {
    std::wstring s = raw;
    while(!s.empty() && (s.front()==L' '||s.front()==L'\t')) s.erase(s.begin());
    while(!s.empty() && (s.back()==L' '||s.back()==L'\t')) s.pop_back();
    if(s.empty()) { host = L""; return; }

    size_t c = s.find(L':');
    if(c != std::wstring::npos) {
        std::wstring h = s.substr(0, c);
        int p = _wtoi(s.c_str() + c + 1);
        host = h;
        if(p > 0 && p <= 65535) port = p;
    } else {
        host = s;
    }
}

// ================= ACTIONS =================
void DoConnect() {
    if(g_busy.load()) return;
    if(g_connected.load()) {
        g_connected=false;
        SetWindowTextW(g_status, L"\u672a\u8fde\u63a5");
        SetWindowTextW(g_connBtn, L"\u8fde\u63a5");
        AppendLog(L"\u25cf \u5df2\u65ad\u5f00");
        return;
    }
    wchar_t ip[128]={0};
    GetWindowTextW(g_ip, ip, 128);
    if(wcslen(ip)==0){ MessageBoxW(g_main, L"\u8bf7\u8f93\u5165 IP", L"\u63d0\u793a", MB_OK); return; }

    std::wstring host; int port = 80;
    SplitHostPort(ip, host, port);
    if(host.empty()){ MessageBoxW(g_main, L"IP \u65e0\u6548", L"\u63d0\u793a", MB_OK); return; }

    g_host = host;
    g_port = port;
    g_busy=true;
    SetWindowTextW(g_status, L"\u8fde\u63a5\u4e2d...");
    SetWindowTextW(g_connBtn, L"...");
    EnableWindow(g_connBtn, FALSE);

    std::wstring h = host; int p = port;
    std::thread([h, p]{
        // 依次尝试候选端口：用户指定端口优先，其次 80，再 8080
        std::vector<int> cands;
        cands.push_back(p);
        if(p != 80)   cands.push_back(80);
        if(p != 8080) cands.push_back(8080);

        int  goodPort = -1;
        std::wstring reason;
        for(size_t i = 0; i < cands.size(); i++) {
            HttpResult hr = HttpReqEx(h, cands[i], L"/api/status", L"GET", "", 2500);
            if(hr.ok && hr.body.find("servos") != std::string::npos) {
                goodPort = cands[i];
                break;
            }
            wchar_t buf[256];
            if(hr.ok) {
                swprintf_s(buf, L"\u7aef\u53e3 %d: HTTP 200 \u4f46\u65e0 servos \u5b57\u6bb5", cands[i]);
            } else if(hr.status) {
                swprintf_s(buf, L"\u7aef\u53e3 %d: HTTP %lu", cands[i], hr.status);
            } else {
                swprintf_s(buf, L"\u7aef\u53e3 %d: %s", cands[i], hr.err.c_str());
            }
            if(!reason.empty()) reason += L"; ";
            reason += buf;
        }

        if(goodPort > 0) {
            g_port = goodPort;
            g_connected = true;
            PostMessageW(g_main, WM_CONN_DONE, 1, (LPARAM)goodPort);
        } else {
            g_connected = false;
            static std::wstring s_reason;   // 仅由该线程写，UI 线程读
            s_reason = reason;
            PostMessageW(g_main, WM_CONN_DONE, 0, (LPARAM)&s_reason);
        }
        g_busy=false;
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
        HttpResult hr = HttpReqEx(host, port, L"/api/program", L"POST", body, 8000);
        bool ok = hr.ok &&
                  (hr.body.find("\"ok\"") != std::string::npos ||
                   hr.body.find("\"status\"") != std::string::npos);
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
        HttpResult hr = HttpReqEx(host, port, path, L"GET", "", 4000);
        std::string line = FindStr(hr.body, "line");
        if(!line.empty()){
            // 通过堆传参，避免 g_teach 全局缓冲竞态
            std::wstring* pw = new std::wstring(Utf8ToW(line));
            if(!PostMessageW(g_main, WM_PROG_MSG, 3, (LPARAM)pw)) delete pw;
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
    g_status = MakeLabel(hWnd, hInst, L"\u672a\u8fde\u63a5", 330, 20, 400, 24, fb);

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
                HttpResult hr = HttpReqEx(host, port, L"/api/program/status", L"GET", "", 2000);
                ProgInfo pi = ParseProg(hr.body);
                if(pi.state>=0) {
                    std::lock_guard<std::mutex> lk(g_piLock);
                    g_pi = pi;
                }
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
            wchar_t b[160];
            swprintf_s(b, L"\u2713 \u5df2\u8fde\u63a5 %s:%d", g_host.c_str(), (int)lParam);
            AppendLog(b);
        } else {
            SetWindowTextW(g_status, L"\u2717 \u8fde\u63a5\u5931\u8d25");
            SetWindowTextW(g_connBtn, L"\u8fde\u63a5");
            std::wstring* pr = (std::wstring*)lParam;
            AppendLog(L"\u2717 \u8fde\u63a5\u5931\u8d25");
            if(pr && !pr->empty()) AppendLog(L"   " + *pr);
            AppendLog(L"   \u63d0\u793a: \u53ef\u5728 IP \u6846\u586b\u5199 192.168.1.100:8080 \u6307\u5b9a\u7aef\u53e3");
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
            std::wstring* pw = (std::wstring*)lParam;
            if(pw) {
                if(!pw->empty()) {
                    int len = GetWindowTextLengthW(g_pedit);
                    std::vector<wchar_t> buf((size_t)len+1);
                    GetWindowTextW(g_pedit, buf.data(), len+1);
                    std::wstring cur(buf.data());
                    if(!cur.empty() && cur.back()!=L'\n') cur += L"\r\n";
                    cur += *pw;
                    SetWindowTextW(g_pedit, cur.c_str());
                    AppendLog(L"\u2713 \u5df2\u63d2\u5165\u793a\u6559\u884c");
                } else {
                    AppendLog(L"\u2717 \u63d2\u5165\u793a\u6559\u5931\u8d25\uff08\u672a\u8fd4\u56de line\uff09");
                }
                delete pw;
            }
            break; }
        }
        return 0;
    }

    case WM_PROG_STATUS: {
        ProgInfo pi;
        {
            std::lock_guard<std::mutex> lk(g_piLock);
            pi = g_pi;
        }
        const wchar_t* st;
        switch(pi.state){
        case 1: st=L"\u25b6 \u8fd0\u884c\u4e2d"; break;
        case 2: st=L"\u23f8 \u6682\u505c"; break;
        case 3: st=L"\u2713 \u5df2\u5b8c\u6210"; break;
        case 4: st=L"\u2717 \u9519\u8bef"; break;
        default: st=L"\u5f85\u673a"; break;
        }
        wchar_t b1[128];
        swprintf_s(b1, L"%s | \u884c %d/%d", st, pi.line, pi.total);
        SetWindowTextW(g_pstat, b1);
        SetWindowTextW(g_perr, pi.err.c_str());
        wchar_t b2[64];
        swprintf_s(b2, L"PSRAM \u5269\u4f59 %d KB", pi.psram/1024);
        SetWindowTextW(g_psram, b2);
        return 0;
    }

    case WM_CTLCOLORSTATIC: {
        HDC hdc = (HDC)wParam;
        SetTextColor(hdc, RGB(230,237,243));
        SetBkMode(hdc, TRANSPARENT);
        SetBkColor(hdc, RGB(22,27,34));
        static HBRUSH s_bg = CreateSolidBrush(RGB(22,27,34));
        return (LRESULT)s_bg;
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
        if(g_editBrush) { DeleteObject(g_editBrush); g_editBrush = 0; }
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