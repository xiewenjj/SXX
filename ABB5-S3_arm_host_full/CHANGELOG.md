# 更新日志 (Changelog)

本文件记录这个项目的所有值得注意的变更。

格式遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/)，
版本号遵循 [语义化版本](https://semver.org/lang/zh-CN/)。

条目的类型含义：

* `新增 (Added)` —— 新功能
* `变更 (Changed)` —— 已有功能的改动
* `修复 (Fixed)` —— 缺陷修复
* `移除 (Removed)` / `安全 (Security)` —— 同上

> 发布时：GitHub Release 的正文会自动截取本文件**最上面那一节**（从第一个
> `## [x.y.z]` 到下一个 `## ` 之前）。所以发版前先在这里写好这一版的说明。
> 规则见 `docs/06_云端编译与发布.md` 第 6 节。

---

## [1.0.0] - 2026-12-05

第一个可交付版本：ESP32-S3 固件 + PC 上位机（GUI）+ 内嵌 Web 上位机 + 云端编译发布流水线。

### 新增

* **5 轴示教机械臂固件**（ESP32-S3 + PCA9685，通道映射 15=底座 / 14=大臂 / 13=小臂 / 11=俯仰 / 12=夹具轴）
  * 关节梯形加减速插补、运动内核 1 kHz FreeRTOS 任务、软限位、回零（HOME）、急停（ESTOP）、舵机行程标定（CALIB）
  * 正/逆解（MOVL 直线插补，肘上/肘下可配）
  * 上电默认**舵机不断电不使能**，必须显式 `SERVO ON` 才动，避免上电甩臂
* **示教程序解释器**：`WAITB / WAITW / MBREAD / MBWRITE / OUT / E<label>` 等指令，程序与点位存 LittleFS（无文件系统时可退化为 NVS blob），支持 8 个程序、每程序 300 行
* **PLC 联动 —— 三种主站拓扑，同一套指令透明切换**（`MB_MODE`）
  * `ARM`：机械臂自己当 Modbus TCP 主站，周期轮询 PLC（FC01/02/03/04 读、FC05/06/15/16 写）
  * `HOST`：PC 上位机当主站搬运 PLC 信号（`PLC PUT` / `PLCGET`），适用于只允许一个主站或限连接数的 PLC
  * `SLAVE`：机械臂只当从站被 PLC 轮询（点表见 `docs/03_MODBUS点表.md`）
* **ACP 文本协议**（TCP 5000）：`telnet ip 5000` 就能手敲调试；同一份指令也走 WebSocket
* **两套上位机，功能等价**
  * 内嵌 Web 上位机：直接访问 `http://192.168.1.66`，免安装，示教盒界面 + 实时状态
  * PC 图形界面 `host/`：**只用 Python 标准库**（Tkinter + socket + struct），因此能打成免安装单文件 exe
* **网络层**：自带 W5500 裸 SPI 驱动（4 线，无 INT / 无 RST 引脚 → 纯轮询 + 软复位）、静态 IP + 固定 MAC、UDP 广播发现（48898）
* **云端编译与发布**（本次交付的重点）
  * GitHub Actions：每次 push 自动编译 3 个固件环境并打包烧写脚本
  * GitHub Actions：Windows / Linux / macOS 三个系统各自产出免安装 GUI 压缩包
  * 打 `v*` 标签自动发 GitHub Release（含固件、三种系统 GUI、SHA256 校验和）
  * 纯 Python 质量门：语法编译 + 自测脚本 + 内嵌网页生成一致性检查

### 文档

* `docs/00..07` 总体方案 / 接线 / ACP 协议 / Modbus 点表 / 示教指令 / 上位机 API
* `docs/06_云端编译与发布.md` 从零开始用 GitHub 云端编译，含常见失败自查表

---

## [Unreleased]

### 待定

* 固件的远程升级（OTA）：分区表已按双应用槽布局，但还没有对应的升级流程，本版**不**承诺可用
* 多 PLC 型号（西门子 S7-1200 / 信捷 / 三菱 FX5U）的实测点表映射模板补充
