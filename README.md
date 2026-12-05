# ESP32-S3 舵机机械臂 + 上位机

- `firmware/arm_esp32s3/` ESP32-S3 固件 (PCA9685 舵机 + W5500, Modbus TCP 从站/主站)
- `host/arm_host.py` Windows/Linux 上位机 (tkinter, 仅标准库)
- `.github/workflows/build.yml` GitHub 云端编译: 固件 .bin + 上位机 ArmHost.exe

## 云端编译
1. 新建 GitHub 仓库, 把本目录内容推上去 (注意 `.github` 目录要一起)。
2. 打开仓库 Actions 页, 等 build 跑完, 在运行详情底部 Artifacts 下载:
   - `firmware-uart` / `firmware-usbcdc`: 其中 `*.merged.bin` 是完整固件, 烧录地址 0x0
   - `ArmHost-windows`: `ArmHost.exe`
3. 发布版本: `git tag v2.0 && git push --tags`, 产物会自动出现在 Releases。

## 烧录
```
esptool.py --chip esp32s3 --port COMx write_flash 0x0 arm_esp32s3-uart.merged.bin
```
或用乐鑫 Flash Download Tool / 网页版 esptool-js (地址填 0x0)。
`uart` 版串口输出走开发板的 UART 口, `usbcdc` 版走原生 USB 口, 按你接的口选。

## 首次使用
1. 串口 115200 可输入 `ip 192.168.0.50` / `gw 192.168.0.1` 修改 IP, `reboot` 生效 (默认 192.168.1.50)。
2. 打开 ArmHost, 连接机械臂, 先勾“跟随”前上位机会自动把滑块同步到当前位置。
3. 舵机角度范围/原点/反向在固件顶部 `MIN_A MAX_A HOME_A INV` 数组, PCA9685 的 I2C 引脚是 `I2C_SDA/I2C_SCL` (默认 8/9)。
4. 寄存器表见固件文件顶部注释。
