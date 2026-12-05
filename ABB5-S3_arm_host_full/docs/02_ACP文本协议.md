# 02 ACP —— 机械臂 ↔ 上位机 文本协议

Arm Console Protocol。一行一条命令/一条应答，`\r\n` 结尾，纯 ASCII（值里允许中文注释不参与协议）。
承载方式三选一，**协议内容完全相同**：

* TCP `5000`（PC 上位机、`telnet 192.168.1.66 5000` 手敲调试）
* TCP `5002` 反向（臂做 client 连上位机开的监听口）
* WebSocket `/ws`（内嵌 Web 上位机）

应答规则
```
成功      "OK"  或  "OK <数据行...>"      (一条命令可回多行数据，最后一行才是 OK? → 不是：数据行在 OK 之前)
实际约定  命令的返回值行以 <TAG> 开头，随后紧跟一行 "OK"；失败只回 "ERR <code> <text>"
主动上报  EVT / TST / RUN 行，只有开监视时才发，上位机必须容忍"非应答行"
```

错误码
| code | 含义 |
|---|---|
| 10 | NOT_READY（网络/初始化未完成）|
| 20 | ESTOP_ACTIVE |
| 21 | IK_FAIL（逆解无解/奇异）|
| 22 | JOINT_LIMIT / WORKSPACE_LIMIT |
| 30 | PRG_SYNTAX（附 `line=<n>`）|
| 31 | PRG_NOT_LOADED |
| 32 | PT_NOT_FOUND |
| 40 | MB_TIMEOUT（PLC 无应答）|
| 41 | MB_EXCEPTION（附 `ex=<modbus异常码>`）|
| 42 | MB_MODE_MISMATCH（该命令只在 HOST 主站模式有效）|
| 50 | CFG_LOCKED（运行中禁止写配置）|
| 60 | SERVO_OFF |
| 90 | INTERNAL |

---

## 1. 身份 / 状态

```
HELLO                    -> INFO arm=ABB5S3 ver=1.0.0 sn=xxxxxxxxxxxx mac=... build=...
VER                      -> INFO ...
NET                      -> NET ip=192.168.1.66 gw=192.168.1.1 mask=... dhcp=OFF link=UP spi=20000 rssi=0
                            soc=0:ESTABLISHED,1:LISTEN,2:CLOSED,... mbm=ARM plc=192.168.1.10:502
STA                      -> STA run=IDLE servo=0 mode=AUTO alarm=0 line=0/0 prg=- pct=0
                            j=150.0,120.3,-45.2,10.5,900.0
                            cart=123.4,56.7,-89.0,12.3
                            us=500,1500,1500,1500,1500
                            t=123456 wdog=2900 plcAge=12 di=0000000000000000 do=0000000000000000
REBOOT                   -> OK
WDT <ms>                 设置通讯看门狗 (0=关闭) -> OK
```
`STA` 字段含义
| 键 | 类型 | 说明 |
|---|---|---|
| `run` | IDLE/RUN/HOLD/STEP/ESTOP/ALARM/HOMING | 执行器状态 |
| `servo` | 0/1 | PCA9685 使能 |
| `mode` | AUTO/MANUAL/TEACH | 运行模式（AUTO 才允许 PLC 起程序）|
| `alarm` | int | 0=无，非 0 见 `ALARM` |
| `line` | 当前/总数 | 示教程序行号 |
| `pct` | 0-100 | 当前行执行进度 |
| `j` | 5 × deg(0.1° 精度) | J1..J5 关节角（已按 DIR/RANGE 折算）|
| `cart` | x,y,z mm + a deg | 法兰位姿（正解结果，Z 向上为负）|
| `us` | 5 × µs | 实际输出脉宽 |
| `wdog` | ms | 距看门狗超时还剩多久（-1=关闭）|
| `plcAge` | ms | 距上次成功同步 PLC 映像的时间（-1=未启用）|
| `di`/`do` | 32 位二进制串，**最左为 IN0/OUT0** | PLC 映像位 |

监视（供上位机画曲线，臂主动推）
```
MON START [hz]     -> OK      默认 10 Hz 推 TST 行（字段同 STA，前缀换 TST）
MON STOP           -> OK
EVT ON|OFF         -> OK      事件/告警实时推送
```

## 2. 手动 / 点动 / 运动

```
SERVO 0|1          -> OK
ESTOP              -> OK            立即断使能，run=ESTOP
ESTOP CLR          -> OK
MODE AUTO|MANUAL|TEACH -> OK
SPEED <1..100>     -> OK            全局速度倍率（示教程序里的 V 再乘这个倍率）
ACCEL <1..10>      -> OK            加减速档位（1 最柔、10 最硬；梯形加减速时间占比）
JOG <ax> <dir> [v] [acc]  -> OK     ax=1..5, dir=-1/0/1, v=1..100 (0 停该轴)
JNT <j1>..<j5> [v] -> OK            绝对关节运动（度）。越界 -> ERR 22
POS <x> <y> <z> <a> [v] -> OK       笛卡尔直线（mm / 度），内部逆解；失败 ERR 21
GRIP <0..100>      -> OK            J5 夹具轴开度（0=闭合）
GRIP CLR                          -> GRIP state=OPEN pct=100
HOME               -> OK            回零（安全轨迹），完成后 run=IDLE
ALARM              -> ALARM code=40 text="MB_TIMEOUT ..."  或 ALARM none
ALARM CLR          -> OK
LOG [n]            -> LOG <n> 行，每行 "LOGT <seq> <ms> <级别> <文本>"
```

## 3. 点位 (Teach Points)

```
PT SAVE <name> [j1..j5]   -> OK        省略 j* 则存当前实测位姿
PT GET <name>             -> PT name=j1,j2,j3,j4,j5 us=... note=...
PT LIST                   -> PTN n=12 names=P_HOME,P_PICK,...
PT DEL <name>             -> OK
PT CLR                    -> OK
PT NOTE <name> <text>     -> OK
```
点位名 ≤ 12 字符，`A-Z a-z 0-9 _`，共 **32 个**（`P1..P32` 也可直接当序号用）。

## 4. 示教程序

```
PRG LIST          -> PRGS n=3 names=demo,pick01,palet
PRG GET <name>    -> 每行 "L<n> <源码>"，最后 "OK lines=<n>"
PRG BEGIN <name>  -> OK                进入上传模式（清缓冲）
<源码行>          -> （不回复，静默收下）
<源码行>
END.              -> OK bytes=412 lines=23
PRG COMMIT        -> OK                校验+落盘；语法错 -> ERR 30 line=<n> <原因>
PRG ABORT         -> OK
PRG LOAD <name>   -> OK                装入执行器但不运行
PRG RUN [name]    -> OK                运行（可带名字=先 LOAD 再 RUN）
PRG PAUSE         -> OK                当前行走完就停在边界
PRG RESUME        -> OK
PRG STOP          -> OK                停在当前位（断运动，不断使能）
PRG STEP [n]      -> OK                单步 n 行（默认 1），run=STEP
PRG STATE         -> RUN st=RUN line=12 total=34 instr="WAITB IN1=1 T5000" wait=PLC sig=IN1
PRG NEW <name>    -> OK                用模板创建
PRG DEL <name>    -> OK
```

## 5. Modbus / PLC（核心需求）

```
MBCFG                       -> MBCFG mode=ARM plc=192.168.1.10 port=502 period=50 timeout=300
                                 unit=1 conn=UP err=0 lastOK=12 age=34 map=COIL:0..15>IN,COIL:16..31>OUT,
                                 HR:40001..40010>PULSE,IR:30001..30008>COUNT
MBCFG MODE ARM|HOST|SLAVE|OFF -> OK
MBCFG PLC <ip> [port]       -> OK
MBCFG PERIOD <ms>           -> OK
MBCFG TIMEOUT <ms>          -> OK
MBCFG UNIT <n>              -> OK

MBRD <area> <addr> <qty>    -> MBRD area=HR addr=40011 qty=2 vals=1234,5678
MBWR <area> <addr> <v> [v..]-> OK
   area ∈ COIL | DISC | HR | IR | INPUT        （COIL: 1 值→FC05，多值→FC15；HR: 1→FC06，多→FC16）
   地址用 5/6 位"PLC 习惯地址"（40011 / 00021 / 30005），也接受 0 基（写 `Z` 前缀：Z40011）
   mode=ARM → 直接向 PLC 发标准帧；mode=HOST → 读写本地映像并打脏标记，等上位机取

PLC NEED                          -> NEED n=4 |PUSH IN 0 16 FC1 COIL Z0 |PUSH EXT 0 16 FC4 IR Z0 |PULL OUT 0 16 FC15 COIL Z16 |PULL R 0 16 FC16 HR Z16
                                    HOST 模式第一步：按当前 MBCFG MAP 告诉上位机"要搬哪些"（含 PLC 侧区/0基地址/功能码）
PLC PUSH <zone> <start> <v,v,...> -> OK      上位机把从 PLC 读到的值写进臂映像（zone 见下）
PLC PULL <zone> <start> <qty>     -> PULL zone=OUT start=0 vals=1,0,...   上位机取臂映像的值去写 PLC
PLCWQ                             -> PLCWQ n=1 |HR Z10 5|            示教程序 MBWR 指定了非映射地址时的原始待办
PLCWQ CLR                         -> OK      上位机已代发，清队列
PLC STAT                          -> PLCSTAT age=12 werr=0 rerr=0 pend=0 mode=HOST mapVer=7
PLC RESET                         -> OK      清错误计数、强制下轮 NEED 重发
zone ∈ IN(32位) OUT(32位) W(16) R(16) U(16) EXT(16)      —— 值一律十进制 int，位用 0/1
SIG <name>=<val>                  -> OK      调试直改映像：IN3=1 OUT2=0 W5=1200 EXT0=1500
SIG GET                           -> SIGS di=0x0003 do=0x0001 w=0,1,2,... r=... ext=...
```

## 6. 配置 / 标定 / 标定持久化

```
CFG                         -> 多行 "CFGK <key> <value> <说明>" + OK
CFG <key>                   -> CFGV <key>=<value>
CFG <key> <value>           -> OK
SAVE CFG | SAVE PT | SAVE PRG | SAVE ALL  -> OK
FACTORY                     -> 全部恢复默认并重启
CALIB <ax> MIN|MAX|MID [us] -> OK      手动示教标定行程
AXIS <ax> DIR 1|-1          -> OK
AXIS <ax> RANGE <0.1°>      -> OK      软限位
AXIS <ax> SPEED <deg/s*10>  -> OK      该轴最大速度
DH <L1> <L2> <L3> <L4> <Z0> -> OK      连杆尺寸（mm），MOVL 用
```

---

## 7. 典型交互示例

### 7.1 上位机做主站，代搬运 PLC 信号（`MBCFG MODE HOST`）
```
H: PLC STAT                             A: PLCSTAT age=-1 werr=0 rerr=0 pend=0 mode=HOST mapVer=7
H: PLC NEED                             A: NEED n=2 |PUSH IN 0 16 FC1 COIL Z0 |PULL OUT 0 16 FC15 COIL Z16
H: (上位机据此对 PLC 发 FC01 读线圈 0..15)
H: PLC PUSH IN 0 1,0,1,1,0,0,0,0,0,0,0,0,0,0,0,0        A: OK
H: PRG STATE                            A: RUN st=RUN line=7 instr="WAITB IN1=1 T5000" ...
   (示教程序 OUT OUT2=1 已写进映像，等搬运)
H: PLC PULL OUT 0 16                    A: PULL zone=OUT start=0 vals=0,0,1,0,...
H: (上位机用 FC15 把 vals 写到 PLC 线圈 16..31)          （这步不经过臂）
   —— 若示教程序用了非映射地址(MBWR HR 40100 3)，则出现在 PLCWQ 里由上位机原样代发
```

### 7.2 臂做主站（`MBCFG MODE ARM`），上位机只做示教
```
H: MBRD HR 40011 2            A: MBRD area=HR addr=40011 qty=2 vals=1200,-30
H: MBWR COIL 21 1            A: OK          （臂自己对 PLC 发 FC05）
```

### 7.3 手敲调试
```
$ nc 192.168.1.66 5000
OK? HELLO
INFO arm=ABB5S3 ver=1.0.0 sn=...
STA
STA run=IDLE servo=0 mode=MANUAL ...
SERVO 1
OK
JOG 1 1 30
OK
```
