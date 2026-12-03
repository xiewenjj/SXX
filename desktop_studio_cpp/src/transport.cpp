#include "transport.hpp"

#include <ws2tcpip.h>

UdpNodeClient::UdpNodeClient() {
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) == 0) {
        wsa_initialized_ = true;
    }
}

UdpNodeClient::~UdpNodeClient() {
    disconnectNode();
    if (wsa_initialized_) {
        WSACleanup();
    }
}

bool UdpNodeClient::connectNode(const std::string& host, unsigned short port, LineCallback on_line) {
    disconnectNode();
    if (!wsa_initialized_) {
        return false;
    }

    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) {
        return false;
    }

    DWORD timeout_ms = 120;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));

    sockaddr_in local_addr{};
    local_addr.sin_family = AF_INET;
    local_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    local_addr.sin_port = htons(0);
    if (bind(s, reinterpret_cast<const sockaddr*>(&local_addr), sizeof(local_addr)) == SOCKET_ERROR) {
        closesocket(s);
        return false;
    }

    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(port);
    if (inet_pton(AF_INET, host.c_str(), &dst.sin_addr) != 1) {
        addrinfo hints{};
        hints.ai_family = AF_INET;
        hints.ai_socktype = SOCK_DGRAM;
        addrinfo* res = nullptr;
        if (getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || res == nullptr) {
            closesocket(s);
            return false;
        }
        auto* ipv4 = reinterpret_cast<sockaddr_in*>(res->ai_addr);
        dst.sin_addr = ipv4->sin_addr;
        freeaddrinfo(res);
    }

    sock_ = s;
    target_addr_ = dst;
    on_line_ = std::move(on_line);
    stop_flag_.store(false);
    connected_.store(true);
    rx_thread_ = std::thread(&UdpNodeClient::recvLoop, this);

    sendCommand("HELLO");
    return true;
}

void UdpNodeClient::disconnectNode() {
    stop_flag_.store(true);
    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
    {
        std::lock_guard<std::mutex> lk(send_mtx_);
        if (sock_ != INVALID_SOCKET) {
            closesocket(sock_);
            sock_ = INVALID_SOCKET;
        }
        connected_.store(false);
    }
}

bool UdpNodeClient::sendCommand(const std::string& line) {
    if (!connected_.load()) {
        return false;
    }
    std::string payload = line;
    if (payload.empty() || payload.back() != '\n') {
        payload.push_back('\n');
    }
    std::lock_guard<std::mutex> lk(send_mtx_);
    if (sock_ == INVALID_SOCKET) {
        return false;
    }
    const int sent = sendto(
        sock_,
        payload.c_str(),
        static_cast<int>(payload.size()),
        0,
        reinterpret_cast<const sockaddr*>(&target_addr_),
        sizeof(target_addr_)
    );
    return sent != SOCKET_ERROR;
}

void UdpNodeClient::recvLoop() {
    char buf[1024];
    while (!stop_flag_.load()) {
        sockaddr_in from{};
        int from_len = sizeof(from);
        const int n = recvfrom(
            sock_,
            buf,
            sizeof(buf) - 1,
            0,
            reinterpret_cast<sockaddr*>(&from),
            &from_len
        );
        if (n > 0) {
            buf[n] = '\0';
            std::string raw(buf);
            size_t start = 0;
            while (start < raw.size()) {
                const size_t pos = raw.find_first_of("\r\n", start);
                std::string token = (pos == std::string::npos) ? raw.substr(start) : raw.substr(start, pos - start);
                if (!token.empty() && on_line_) {
                    on_line_(token);
                }
                if (pos == std::string::npos) {
                    break;
                }
                start = pos + 1;
            }
        }
    }
}
