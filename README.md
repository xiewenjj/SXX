# ABB5-S3：类 ABB 机械臂上位机 + PLC 联动控制系统

**ESP32-S3 + PCA9685 舵机板 + W5500 网口**的 5 轴机械臂控制器，带两套图形化上位机
（免安装的内嵌 Web 上位机 + PC 桌面 GUI），以及 **PLC 联动的三种接法**
（臂做 Modbus 主站 / 上位机做主站代搬运 / 臂纯做从站）。示教程序里可以直接
**等待 PLC 信号** 和 **发标准 MODBUS 指令**。

| 轴 | 名称 | PCA9685 通道 |
|---|---|---|
| J1 | 底座 | **CH15** |
| J2 | 大臂 | **CH14** |
| J3 | 小臂 | **CH13** |
| J4 | 俯仰 | **CH11** |
| J5 | 夹具轴 | **CH12** |

W5500 只接 4 根线（**SCLK=GPIO4 / MISO=GPIO5 / MOSI=GPIO6 / SCS=GPIO10**，无 RST、无 INT）
→ 固件用 **MR.RST 软复位 + 纯轮询**，接线表见 [`docs/img/W5500接线原图.png`](docs/img/W5500接线原图.png)
与 [`docs/01_硬件接线.md`](docs/01_硬件接线.md)。

---

## 我要马上跑起来

```bash
# 1) 没有硬件：起假 PLC + 假机械臂，然后开 PC 图形上位机
python3 tools/plc_sim.py --port 5021 --auto &
python3 tools/arm_sim.py --mb-mode ARM --plc 127.0.0.1 --plc-port 5021 --demo-prg &
python3 host/gui_app.py --host 127.0.0.1 --port 5000

# 2) 一条命令验证整条链路（65 项断言，覆盖 4 种 Modbus 拓扑）
python3 tools/selftest.py

# 3) 有硬件：改 config.h（引脚/IP/通道映射）→ 云端编译（不用本机装任何工具链）
bash push.sh            # 一次性把当前目录推到你在 GitHub 上建好的空仓库
```
推上去之后 GitHub Actions 自动产出：**固件 `.bin`（含 merged 0x0 整片镜像 + 三种烧法脚本）**
和 **图形上位机的免安装包（Windows .exe / Linux / macOS）**，带 tag 时自动开 Release。
详见 [`docs/06_云端编译与发布.md`](docs/06_云端编译与发布.md)。

---

## 两套 GUI，任选（都在用）

| | 内嵌 Web 上位机 | PC 桌面上位机 |
|---|---|---|
| 打开方式 | 浏览器访问 `http://192.168.1.66`（手机/平板也行）| `python host/gui_app.py` 或 Actions/Release 里的 `abb-host-gui-win64.zip` → 解压双击 exe |
| 需要装什么 | 什么都不用（网页存在 Flash 里）| Python 3.8+（只用标准库）；exe 版免装 |
| 通道 | WebSocket `/ws`，同一套文本协议 | TCP `5000`，同一套文本协议 |
| 页数 | 总览/手动/点位/程序/PLC·Modbus/配置/终端 | 连接+8 页（含示波曲线、PLC 桥、CSV 导入导出）|
| 独有能力 | 现场无电脑时应急示教 | **做 Modbus 主站代搬运 PLC 信号**（`MBCFG MODE HOST`）|

两边的命令完全同源（`docs/02` 的 ACP 文本协议），所以 `telnet 192.168.1.66 5000`
手敲也能当第三个"最简上位机"用。

## PLC 联动的三种接法（核心需求）

| `MBCFG MODE` | 谁是 Modbus 主站 | 谁在读写 PLC | 适用 |
|---|---|---|---|
| `ARM` | **ESP32-S3** | 臂按 `MBCFG MAP` 周期搬运 PLC | PLC 程序不改，臂主动配合 |
| `HOST` | **PC 上位机** | 上位机读 PLC→`PLC PUSH` 给臂，取臂 `PLC PULL`/`PLCWQ`→写 PLC | PLC 只允许 1 个主站（S7-200Smart/信捷等）|
| `SLAVE` | PLC 或上位机 | 外部主站直接读写臂的点表（含"给机械臂运行的脉冲"寄存器区）| 纯 PLC 控制臂 |
| `OFF` | — | 只用本地映像 | 单机示教演示 |

**示教程序不需要为换接法而改写**：`WAITB IN1=1 T5000` / `MBREAD HR 40011 2 TO R0` /
`MBWRITE COIL 21 1` / `MBPULSE COIL Z200 T200` 在四种模式下语义一致（统一走 PLC 映像 +
搬运层）。细节见 [`docs/03_MODBUS点表.md`](docs/03_MODBUS点表.md)、
[`docs/04_示教指令手册.md`](docs/04_示教指令手册.md)、[`plc/`](plc/)。

## 目录

```
firmware/esp32s3_arm/    ESP32-S3 固件（Arduino IDE 直接打开 .ino；也带 platformio.ini，零第三方库）
  w5500_defs.h           W5500 寄存器表（由 WIZnet ioLibrary + 3 份 Arduino 移植 + 1 份 Rust 驱动交叉比对）
  w5500.cpp net.cpp      4 线 SPI 裸驱动 + socket 池 + HTTP/WebSocket(SHA1/Base64 自带)
  modbus.cpp             Modbus TCP 从站+主站+PLC 映像四模式
  pca9685.cpp arm.cpp kinematics.cpp   PWM/梯形插补/软限位/回零/急停/正逆解
  teach.cpp storage.cpp acp.cpp        示教程序解释器 / NVS+LittleFS 存储 / 文本协议分发
  webui.h                内嵌网页（由 tools/mkwebui.py 从 webui/ 生成）
host/                    PC 上位机：core.py（协议核）+ gui_app.py + gui/（Tkinter GUI，纯标准库）
webui/                   内嵌 Web 上位机源码（HTML/CSS/JS，无任何外链）
tools/                   arm_sim / plc_sim / selftest / mkwebui / webui_selftest / c_fwcheck / check_api_conformance
docs/                    00 方案 · 01 接线 · 02 ACP 协议 · 03 Modbus 点表 · 04 示教指令 · 05 上手调试 · 06 云端编译 · 07 上位机 API
plc/                     各家 PLC 侧的对接示例（S7-1200 / S7-200Smart / FX5U / 信捷 / Modbus 调试工具）
.github/workflows/       云端编译（固件三 env）· GUI 打包（默认只出 Windows exe）· 质量门 · tag 自动 Release
packaging/               PyInstaller 参数唯一来源（本地和 CI 同一命令）
```

## 已验证 / 未验证（不猜，如实说）

**在这个开发环境里真跑过的：**
- `python3 tools/selftest.py` → **65 项断言全通过**（假 PLC + 假臂 + PC 上位机协议核三方联调：
  发现/点动/软限位/逆解失败拒绝/程序上传与语法错误定位/`WAITB` 真等 PLC 信号/
  `MBREAD` 真读 PLC 落到 R0/臂 OUT·R 区经映射写回 PLC/`MBPULSE` 闭环/
  HOST 模式 PlcBridge 搬运/臂做从站被轮询与直控寄存器跟随/点位/CFG/CALIB/急停/联锁/
  TST 推送/重连语义）
- `tools/check_api_conformance.py` → GUI↔core↔docs 契约一致（0 FAIL）
- `tools/webui_selftest.py`、`host/tests/test_gui_smoke.py`（109 项）、所有 Python `py_compile`
- `firmware/w5500_defs.h` 的寄存器值经 5 份独立实现机器比对 + `static_assert` 自检
  （`scripts/w5500_defs_test.c`）

**没做过的（你上板前必须自己验的）：**
- 固件**没编译过**（环境里没有 g++/PlatformIO）。已用 `tools/c_fwcheck.py` 做括号配对、
  include 存在性、跨文件符号引用三类静态检查（0 FAIL），但真编译仍可能有笔误 ——
  第一次跑 CI 请优先看 `firmware.yml` 的报错。
- **没在真实 ESP32-S3 硬件上运行过**；W5500 时序、PCA9685 上电态、舵机刷新率(默认 100 Hz)、
  I²C 长度带来的降速都需要现场调。
- 浏览器/Tk 的**像素级渲染**未验证（沙箱无显示、无浏览器）；协议层与状态机是跑过的。
- 各家 PLC 的实际响应差异（单元号、地址 0 基/1 基、连接数上限）需要你按 `plc/` 的说明核对。

## 许可

MIT（见 `LICENSE`）。
