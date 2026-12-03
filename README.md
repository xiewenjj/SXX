# NexusArm Studio (C++17 重构版)

## 硬件引脚配置
- **I2C (PCA9685)**: `SDA = GPIO 8`，`SCL = GPIO 9`，地址 `0x40`
- **W5500 以太网模块**: `SCLK = GPIO 4`，`MISO = GPIO 5`，`MOSI = GPIO 6`，`SCS = GPIO 10`

## C++17 源码结构
- `desktop_studio_cpp/CMakeLists.txt` — CMake 构建脚本
- `desktop_studio_cpp/src/main.cpp` — Win32 程序入口
- `desktop_studio_cpp/src/kinematics.hpp` / `kinematics.cpp` — 正运动学、最小加加速度关节轨迹与笛卡尔空间逆解规划
- `desktop_studio_cpp/src/transport.hpp` / `transport.cpp` — Winsock2 UDP 异步收发客户端
- `desktop_studio_cpp/src/studio_app.hpp` / `studio_app.cpp` — 双缓冲 R-Z/X-Y 视口、滑块/夹爪控制、点位抓取、脚本序列与 NVS 参数下发
