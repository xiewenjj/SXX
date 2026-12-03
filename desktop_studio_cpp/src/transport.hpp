#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <winsock2.h>

class UdpNodeClient {
public:
    using LineCallback = std::function<void(const std::string&)>;

    UdpNodeClient();
    ~UdpNodeClient();

    bool connectNode(const std::string& host, unsigned short port, LineCallback on_line);
    void disconnectNode();
    bool isConnected() const { return connected_.load(); }
    bool sendCommand(const std::string& line);

private:
    void recvLoop();

    SOCKET sock_ = INVALID_SOCKET;
    sockaddr_in target_addr_{};
    std::atomic<bool> connected_{false};
    std::atomic<bool> stop_flag_{false};
    std::thread rx_thread_;
    mutable std::mutex send_mtx_;
    LineCallback on_line_;
    bool wsa_initialized_ = false;
};
