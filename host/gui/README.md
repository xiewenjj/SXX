# PC 上位机（GUI）使用说明

Tkinter 写的桌面上位机，**只用 Python 标准库**，所以能直接 PyInstaller 打成免安装 .exe。
界面层不含网络代码：所有 TCP / Modbus / UDP 都在 `host/core.py`（见 `docs/07_上位机API.md`）。

## 1. 启动

```bash
python host/gui_app.py                       # 连 192.168.1.66:5000
python host/gui_app.py --host 192.168.1.80 --port 5000
python host/gui_app.py --no-plc              # 只示教，不建 Modbus 主站与 PLC 搬运桥
python host/gui_app.py --demo                # 没有硬件/没有 core 时用假对象看界面
python host/gui_app.py --plc-host 192.168.1.10 --plc-unit 1 --connect
python host/gui_app.py --theme dark --period 50
```

`core.py` 还没写出来的时候会直接告诉你缺什么，并提示可以用 `--demo`。
需要 Python 3.8+；Windows 用官方安装包（自带 Tk），Debian/Ubuntu 缺 Tk 时装 `python3-tk`。

## 2. 连接流程

1. 顶部填 IP，或直接点 **搜索设备**（UDP 48898 广播，由 core 的 `discover()` 完成），
   双击列表里那台即可把 IP 填进来。
2. 点 **连接** → 状态灯变绿，界面上出现固件版本、SN、`MB 模式`。
3. 掉线时勾上 **自动重连**，顶部会显示 3~5 秒的重连倒计时，连上自动恢复。
4. 上电默认舵机**不使能**（安全），要手动点『手动示教』页的 **使能**。

## 3. 每一页干什么

| 页 | 用途 | 关键操作 |
|---|---|---|
| **手动示教** | 单轴点动、绝对定位、笛卡尔移动、夹具 | 按住 `Jn +/−` 就走、**松手立即停**；滑条是目标角，点『定位』走关节运动；`映像位快速调试` 可在没 PLC 时手动给 IN/OUT |
| **点位** | 32 个示教点的表 | 站好位点 **记录当前位置**；**双击一行 = 运动到该点**；支持 CSV 导入导出（`name,j1..j5,speed,note`） |
| **示教程序** | 写 / 传 / 跑示教程序 | 行号槽 + 语法高亮 + `Tab` 补全指令名；**上传**后用 `prgPut` 的返回值把语法错误行标红并跳过去；运行中当前行高亮（`prgState()`）；『示例』里有 4 个完整程序，含 docs/04 §6.1 的 **PLC 握手 + MBREAD/MBWRITE** |
| **PLC 桥** | `MBCFG MODE HOST` 时上位机代搬运 | 填 PLC IP/端口/单元/周期/模式写进臂（`mbCfg`）；**连接 PLC 主站** → **启动搬运**（`PlcBridge.start`）；表里看 `plcNeed()` 描述符、reads/writes/errors/age；IN0..31 / OUT0..31 位灯实时刷新；W/R/U/EXT 显示十进制+十六进制，双击改写 |
| **Modbus** | 手工读写 Modbus 验证点表 | A 组：上位机自己当主站（可连 **PLC** 或 **机械臂本身 :502**），选功能码 FC01/02/03/04/05/06/15/16；B 组：让臂当主站（`mbRead` / `mbWrite`，只有 `MB=ARM` 才真的发帧）；下面还有 **地址换算器** 与 A 表速查 |
| **配置** | `cfgGet()` 全字段 | 分『网络 / 舵机标定 / 轴参数 / 连杆 / Modbus / 看门狗 / 其它』；双击改值 → **写入改动**(`cfgSet`) → **保存 save(ALL)**；『标定工具』页签做 `CALIB`、`AXIS DIR/RANGE/SPEED`、`DH`、`MBCFG MAP`；恢复出厂要打字确认 |
| **示波** | 5 条关节角 + X/Y/Z/A 曲线 | 纯 `Canvas` 手绘；左键拖动平移、滚轮缩放时间窗、鼠标处读数；可暂停、改 Y 量程、**存 CSV** |
| **日志** | 事件 / 告警 / 历史 | 臂推的实时行按级别着色，`logs(n)` 拉历史；可按级别、关键字过滤；存文件；『曲线监视 monitor』『事件推送 eventsOn』开关在这页 |

## 4. 地址怎么读（docs/03 约定）

界面里凡是地址的地方都**同时给两个**：PLC 习惯地址（`40011 / 00021 / 30005`）和线上 0 基地址（`Z10`）。

```
线圈 00001 -> 0    离散 10001 -> 0    输入 30001 -> 0    保持 40001 -> 0
例：40011 = Z10 = 线上 0x000A        （docs/03 里写的 0x9C40 = 40000，是保持区习惯基址的前一个数，
                                      也就是"区偏移"的十六进制，不是线上地址）
```
输入框允许三种写法：`40011`（习惯）、`Z10`（0 基）、`0x000A`。

## 5. 安全设计

* **急停**按钮固定在顶部，任何页面都能按；默认带二次确认，勾『免确认』后单击即停。
* 臂上报 `run=ESTOP / ALARM` 时，所有运动控件（点动、滑条、定位、运行、单步）自动禁用，
  松开的点动按钮会被强制发停止，处理完点『清除急停』（同时 `alarmClear`）。
* 关闭窗口时若程序还在跑会先问一句，选『是』会 `prgStop()` 再退出；PLC 搬运桥在跑也会提示。
* core 的回调来自后台线程，一律经过 `gui/widgets.py` 的 `UiBridge` 转到主线程再碰控件，
  界面里不会直接读网络数据。

## 6. 自检

```bash
python3 -I host/tests/test_gui_smoke.py
```
它会 `py_compile` 每个文件，用 AST 确认 gui 包里没有网络/线程模块与 ACP 命令串、
调用的 core 方法名都在 docs/07 的表里；如果这台机器能用 Tk，还会真的把 8 个页建出来、
把每个按钮的 command 点一遍、模拟按下/松开点动、跑一遍刷新与退出流程。
没有 libtk / 没有显示器时该部分自动跳过并打印原因（界面代码本身不受影响）。

## 7. 打成 .exe（免安装）

```bash
pyinstaller --noconsole --onefile --name ABB5S3-Host host/gui_app.py
```
gui 包没有第三方依赖，产物只有 Python 运行时 + Tk，体积在 8 MB 量级。
