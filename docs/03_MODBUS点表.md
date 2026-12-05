# 03 MODBUS TCP 点表

有两张**互相独立**的点表，别混淆：

* **A 表（臂=从站）**：PLC 或上位机来轮询机械臂时，机械臂自己的寄存器地址。端口 `TCP:502`，单元号 `CFG_MB_UNIT`（默认 1）。
* **B 表（PLC=从站）**：机械臂当主站（`MBCFG MODE ARM`）时，要去读的**那台 PLC** 的地址，用 `MBCFG MAP` 配置，与臂内部映像挂钩。

内部只有一张 **PLC 信号映像**（32 位 IN + 32 位 OUT + 16 字 W + 16 字 R + 16 字 EXT），
示教程序 `WAITB/OUT/MBREAD/MBWRITE` 用的符号名（`IN3/OUT2/W5/R7`）永远指向这张映像，
所以程序在 A/B 两种接法下都不用改。

地址书写：本文用 **1 基"PLC 习惯地址"**（线圈写 `00001`，保持寄存器写 `40001`）。
实际线上 PDU 里是 0 基（`40001` → `0x9C40` = 40000，见每区基址）。ACP 里加 `Z` 前缀可直接写 0 基。

---

## A 表：机械臂作为 Modbus TCP 从站

区域基址（线上地址 = 习惯地址 − 基址）：线圈 00001→0；离散输入 10001→0；输入寄存器 30001→0；保持寄存器 40001→0。
支持功能码：`FC01 FC02 FC03 FC04 FC05 FC06 FC15 FC16`（其余回异常 01）。单次读上限 线圈 2000 / 寄存器 125。

### 线圈 Coils（读写）—— 命令 / 点动 / 交互输入

| 地址 | 名称 | 读/写 | 说明 |
|---|---|---|---|
| 00001 | SERVO_EN | R/W | 1=使能 PCA9685 输出。写 0 立即断使能 |
| 00002 | PRG_START | W(边沿) | 启动 `40007/40022` 选定的程序（要求 `CTRL_MODE≠0` 且无急停） |
| 00003 | PRG_PAUSE | R/W | 1=暂停（当前行走完停在段边界） |
| 00004 | ESTOP | R/W | 写 1 急停（断使能+冻结）；读 1=急停有效 |
| 00005 | ESTOP_CLR | W(边沿) | 复位急停锁存 |
| 00006 | HOME_START | W(边沿) | 回零 |
| 00007 | PRG_STEP | W(边沿) | 单步一行 |
| 00008 | MANUAL_EN | R/W | 1=允许 JOG / 示教运动（远程联锁） |
| 00009 | CYCLE_STOP | W(边沿) | 本循环结束后停 |
| 00010 | ALARM_ACK | W(边沿) | 报警确认（清 `40103`） |
| 00011..00015 | JOG_J1+ .. JOG_J5+ | W | =1 期间该轴正向点动 |
| 00016..00020 | JOG_J1− .. JOG_J5− | W | =1 期间该轴负向点动 |
| 00021..00024 | 预留 | — | 工具/吹气/安全门（映射 `CFG_EXT_COIL`） |
| **00101..00132** | **IN0 .. IN31** | **W/R** | **PLC→臂 的数字信号**。PLC 在这里写，示教程序 `WAITB IN5=1` 就在这里读 |
| **00201..00232** | **OUT0 .. OUT31** | **R/W** | **臂→PLC 的数字信号**。示教程序 `OUT OUT3=1` 写，PLC 轮询读走 |
| 00241..00248 | 程序选择位 P0..P7 | W | 等价于写 `40007` 的二进制位 |

### 离散输入 1x（只读）—— 状态位

| 地址 | 名称 | 地址 | 名称 |
|---|---|---|---|
| 10001 | POWER_ON | 10009 | MB_MASTER_ACTIVE |
| 10002 | SERVO_ON | 10010 | PLC_DATA_FRESH（age < 2×周期）|
| 10003 | RUN_ACTIVE | 10011 | WAITING_PLC（正卡在 WAITB/WAITW）|
| 10004 | IN_POSITION | 10012 | GRIP_OPEN |
| 10013 | PROGRAM_PAUSED | 10014 | AT_LINE_END? → 预留 |
| 10015 | ALARM_ACTIVE | 10016 | ESTOP_ACTIVE |
| 10017 | HOME_DONE | 10018 | LIMIT_J1..? 见下 |
| 10019 | LIMIT_J1 | 10020 | LIMIT_J2 |
| 10021 | LIMIT_J3 | 10022 | LIMIT_J4 |
| 10023 | LIMIT_J5 | 10024 | COM_WATCHDOG_TRIPPED |
| 10025 | ETH_LINK | 10026 | HOST_CONNECTED |
| 10027 | PLC_CONNECTED | 10028 | MODE_AUTO |
| 10029 | MODE_MANUAL | 10030 | MODE_TEACH |
| 10031 | PRG_FINISHED | 10032 | IO_MODULE_OK |

### 输入寄存器 3x（只读）—— 实时状态（`FC04`，一次读 30001..30032 即可全览）

| 地址 | 含义 | 单位/范围 |
|---|---|---|
| 30001 | run_state | 0=IDLE 1=RUN 2=HOLD 3=STEP 4=HOMING 5=ESTOP 6=ALARM |
| 30002 | 状态位图 | bit0 servo, bit1 mode(AUTO), bit2 plc_link, bit3 waiting_plc, bit4 in_pos, bit5 paused, bit6 finished, bit7 wdog |
| 30003 | alarm_code | 见 §错误码 |
| 30004 | line_cur | 1..（0=未运行） |
| 30005 | line_total | 装载程序行数 |
| 30006 | progress % | 0..100 |
| 30007..30011 | **J1..J5 实际角度** | 0.1°（int16，带符号） |
| 30012..30016 | **J1..J5 目标角度** | 0.1° |
| 30017..30021 | **J1..J5 输出脉宽** | µs |
| 30022..30024 | X, Y, Z | 0.1 mm（正解，Z 向上为负）|
| 30025 | 姿态角 A | 0.1° |
| 30026 | IN0..15 位图 | bit0=IN0 |
| 30027 | IN16..31 位图 | |
| 30028 | OUT0..15 位图 | |
| 30029 | OUT16..31 位图 | |
| 30030 | 运行时间 | s（高 16 位在 30031） |
| 30032 | 通讯看门狗剩余 | ms（−1=关） |
| 30033 | PLC 映像 age | ms |
| 30034 | Modbus 主站错误计数 | |
| 30035 | 从站已处理帧数 | |
| 30036 | 全局速度倍率 | % |
| 30037 | 剩余 Flash 写入寿命 | % |
| 30038 | 固件版本 | `0x0102` = v1.2 |
| 30039 | 空闲堆 | ×100 B |
| 30040 | W5500 socket 状态摘要 | bit0..7 = 各 socket 是否 ESTABLISHED |
| 30041..30056 | **EXT0..EXT15** | 外部脉冲/计数通道（见 §EXT 说明） |
| 30057..30072 | **W0..W15** | 交互字（只读镜像，可写区在 40040） |
| 30073..30088 | **R0..R15** | 程序变量（只读镜像，可写区在 40056） |

### 保持寄存器 4x（读写）—— 命令 / 脉冲直控 / 交换区

**命令与模式**
| 地址 | 名称 | 说明 |
|---|---|---|
| 40001 | CTRL_CMD | 写 1..16 触发命令（边沿），读=最后执行值 |
| 40002 | CTRL_ARG | 命令参数（程序号/速度/点位号） |
| 40003 | CTRL_MODE | **0=示教盒/ACP 控制；1=PLC 直控角度；2=PLC 直控脉宽 µs；3=PLC 直控脉冲计数；4=PLC 直控笛卡尔；5=跟随 EXT 脉冲通道** |
| 40004 | SPEED_OVR | 全局速度 % |
| 40005 | JOG_SPEED | 点动速度 % |
| 40006 | ACCEL | 加速度档 1..10（10=最硬） |
| 40007 | PRG_ID | 程序号 0..7（对应 `CFG_PRG_NAME_%d`） |
| 40008 | MB_MAP_CTRL | 写 1=立即重扫 `MBCFG MAP`；读=生效版本号 |
| 40009 | 保留 | |

**"给机械臂运行的脉冲"三选一（由 `40003` 决定谁生效）**
| 地址 | 名称 | 单位 | 用于 |
|---|---|---|---|
| **40010..40014** | J1..J5 目标角度 | 0.1° | `CTRL_MODE=1` |
| **40015..40019** | J1..J5 目标脉宽 | µs（500..2500）| `CTRL_MODE=2` |
| **40020..40024** | J1..J5 目标脉冲 | PCA9685 计数 125..625（对应 500..2500 µs @ 1526 Hz 内部分频）| `CTRL_MODE=3` |
| 40025..40028 | 插补时间 / 保持时间 | ms | 直控时每段过渡时间 / 到位后保持 |
| 40030..40033 | X,Y,Z mm(0.1),A 0.1° | | `CTRL_MODE=4` 走 `MOVL`（内部逆解） |

**交换区（示教程序也能读写，等价于 `W*/R*` 符号）**
| 地址 | 名称 | 示教程序里的名字 |
|---|---|---|
| 40040..40055 | W0..W15 | `W0..W15`（PLC↔臂 16 个字的数据总线）|
| 40056..40071 | R0..R15 | `R0..R15`（程序变量，掉电清零）|
| 40072..40087 | 用户自定义 U0..U15 | `U0..U15`（臂与上位机间的自由缓冲）|

**状态镜像**（为只有 `FC03` 的老 PLC 准备：把 30001..30040 原样镜像到 40100..40139，只读）

`错误码（40103 / 30003）`
```
0 无  1 ESTOP  2 JOINT_LIMIT  3 SERVO_FB_LOSS(超时无到位)  4 IK_FAIL  5 COM_TIMEOUT(wdog)
10 MBAP_LEN_BAD 11 MB_FC_UNSUPPORTED 12 MB_ADDR_INVALID 13 MB_VALUE_INVALID 14 MB_TIMEOUT
15 MB_GATEWAY_FAIL  20 PRG_SYNTAX  21 PRG_EMPTY  22 WAITB_TIMEOUT(仅当 CFG_WAITB_ACTION=ALARM)
30 PCA9685_I2C_FAIL  31 W5500_RESET_FAIL  32 FS_FAIL
```

---

## B 表：机械臂作为 Modbus TCP 主站去读 PLC

`MBCFG MODE ARM` 时，固件按 `MBCFG MAP` 做周期性搬运（默认周期 50 ms，一次一帧，串行、有超时重试）：

| 默认映射 | 方向 | PLC 区 | PLC 地址 | 臂内部 |
|---|---|---|---|---|
| M1 | 读 `FC01` | COIL | 0..15（0 基）| IN0..IN15 |
| M2 | **写** `FC15` | COIL | 16..31 | OUT0..OUT15 |
| M3 | 读 `FC04` | INPUT | 0..15 | EXT0..EXT15（外部脉冲/计数→臂跟随）|
| M4 | 读 `FC03` | HOLDING | 0..15 | W0..W15 |
| M5 | **写** `FC16` | HOLDING | 16..31 | R0..R15 回给 PLC |
| M6 | 读 `FC02` | DISC | 0..7 | 混入 IN16..IN23 |

改映射示例（ACP）：
```
MBCFG MAP COIL Z0..15>IN           # PLC 线圈 0-15 → 臂 IN0-15 (读 FC01)
MBCFG MAP COIL Z100..131>OUT       # 臂 OUT0-31 写回 PLC 线圈 100-131 (FC15)
MBCFG MAP HR   Z200..215>W         # PLC 保持寄存器 → W0..15
MBCFG MAP IR   Z0..15>EXT          # PLC 输入寄存器 → EXT0..15（脉冲通道）
MBCFG MAP CLEAR
MBCFG MAP SHOW
```
> ⚠️ 西门子 S7-1200/1500 需要先把 DB 块勾选 **Modbus TCP 可访问（偏移式）**，S7-200Smart 用 V 区映射；
> 三菱 FX5U / 信捷 AM/XD 用内置 Modbus TCP slave。具体每家的区写法见 `plc/` 目录。

## HOST 模式（上位机做主站）的数据流

`MBCFG MODE HOST` 时臂**不自己连 PLC**，而是等上位机搬运：

```
上位机 PlcBridge (Modbus 主站)              ESP32-S3 (持有 PLC 映像)
  | 1) PLC NEED ────────────────────────────> | 按 MBCFG MAP 回"要搬哪些"
  |    <─ NEED n=2 |PUSH IN 0 16 FC1 COIL Z0 |PULL OUT 0 16 FC15 COIL Z16 |
  | 2) 对 PLC 发 FC01/02/03/04（读）            |
  | 3) PLC PUSH <zone> <start> <v,v,...> ─────> | 写映像，plcAge 清零
  | 4) PLC PULL <zone> <start> <qty> ─────────> | 回映像里臂/程序写的值
  |    <─ PULL zone=OUT vals=0,0,1,...         |
  | 5) 对 PLC 发 FC05/06/15/16（写）            |
  | 6) 非映射地址的原始待办: PLCWQ ─────────────> | 回 |HR Z10 5| 形式
  |    PLCWQ CLR ─────────────────────────────> | 清待办
```
`zone` ∈ `IN(32bit) OUT(32bit) W(16) R(16) U(16) EXT(16)`，值一律十进制、位用 0/1。
示教程序完全无感知：`WAITB IN1=1` / `OUT OUT3=1` 照常工作。搬运周期/暂停/信号筛选由上位机决定
（默认 50 ms，见 `PlcBridge` / `host/abb_host.py` 的"PLC 桥"页）。
