# PLC 侧对接（每家怎么填地址）

机械臂这一侧的**从站点表**（臂=从站，PLC 来轮询）见 `docs/03` 的 A 表；
机械臂**去轮询 PLC** 时用的**映射**（`MBCFG MAP`）见 B 表。本目录只讲 PLC 程序怎么写。

统一约定：
- 线圈 00001.. = 臂的命令；00101.. = PLC 给臂的输入信号 IN0..；00201.. = 臂给 PLC 的输出 OUT0..
- 保持 40003 = 控制模式（1 角度 / 2 µs 脉冲 / 3 计数 / 4 笛卡尔）
- 保持 40010..14 = J1..J5 目标角（0.1°），40015..19 = 目标脉宽 µs，40020..24 = PCA9685 计数
- 保持 40040..55 = W0..15（PLC→臂 数据），40056..71 = R0..15（臂→PLC 数据）
- 输入 30001.. = 状态（30007..11 实际角，30017..21 当前 µs，30021..24 位姿）
- 离散 10001.. = 状态位（10004 到位 / 10015 报警 / 10016 急停 / 10019..23 各轴限位）

---

## 1. 西门子 S7-1200 / 1500（TIA Portal）

1. 新建 DB（如 `DB_ARM`），勾选 **From S7-1200/1500 → 属性 → 支持 Modbus TCP 的偏移**（
   `Optimized block access` 必须**取消勾选**，否则 Modbus Server 指令拿不到固定偏移）。
2. 用 **`MB_SERVER`**（Instructions → Communication → MODBUS → MODBUS TCP → MB_SERVER）建立从站，
   `MB_DATA_ADDR` 指向 DB 起始偏移。
3. 臂做主站时（`MBCFG MODE ARM`），在 S7 里用 **`MB_CLIENT`** 或让臂读你的 DB：
   区映射关系是 `M 区/Q 区` → Modbus 地址偏移按 TIA 版本而定，
   推荐**统一用一个 DB**，然后在臂侧：
   ```
   MBCFG MAP COIL Z0..31>IN        # DB1.X 0.0..3.7（DB1.Byte0..3 的位）→ 臂 IN0..31
   MBCFG MAP COIL Z100..131>OUT    # DB1.X 12.5.. 起 32 位 → 臂 OUT0..31 回写
   MBCFG MAP HR Z0..15>W           # DB1.DBW20..50 → W0..15
   MBCFG MAP IR Z0..15>EXT         # DB1.DBB60..91 作为输入寄存器映射 → 脉冲跟随
   ```
   > S7 的 Modbus 地址映射由 DB 偏移决定，改 DB 结构后要同步改臂侧 `MBCFG MAP`（`SAVE CFG`）。
4. 用 S7 做主站轮询臂：`MB_CLIENT` 的 `MODE=1`（读）/`MODE=0`（写），
   `MB_DATA_ADDR` 用**4x 区**对应 `docs/03` A 表（40001 → Modbus 地址 0）。

## 2. 西门子 S7-200 Smart

- 库指令 `MODBUS_MSG_PTK` / 或用 `MBUS_CTRL`+`MBUS_MSG`；V 区映射：`40001` ↔ `VB0`，`00001` ↔ `M0.0`（按项目设置）。
- 端口只支持 **有限主站连接** → 这正是用 **`MBCFG MODE HOST`**（让 PC 上位机当唯一主站）的典型场景。

## 3. 三菱 FX5U / FX5UC（内置 Modbus TCP 从站）

GX Works3 → 参数 → Module Parameter → Ethernet port → Modbus TCP → Simple mode setting：
| FX5U 设备 | 对应 Modbus | 本项目用法 |
|---|---|---|
| `M0..M31` | 线圈 0..31（00001..00032）| PLC→臂 IN0..31 |
| `M100..M131` | 线圈 100.. | 臂 OUT0..31 回写（`MBCFG MAP COIL Z100..131>OUT`）|
| `D0..D15` | 保持寄存器 0..15 | W0..15 |
| `D200..D215` | 保持寄存器 200.. | R0..15 |
| 输入寄存器区（FX5U Simple 模式默认把 `R` 区映射为 3x）| 3x | EXT0..15 脉冲通道 |

## 4. 信捷 AM/XD/XG（Easy 模式 Modbus TCP 从站）

- 一般 `M` → 线圈、`D` → 保持寄存器；`D0` = Modbus 地址 0（部分固件 `D0` = 4096 起，先读一次对比）。
- 连接数上限低 → 需要 PC 上位机当主站时用 `MBCFG MODE HOST`。

## 5. OpenPLC / Codesys / 树莓派做 PLC

用 `tools/plc_sim.py` 当被控端调试就够了；真 PLC 时只要保证：
- 支持 FC01/02/03/04/05/06/15/16（其余功能码臂侧会回异常，不影响）
- 允许 N 个 TCP 连接（臂做主站只用 1 条）
- 超时与重试：臂默认 `period=50ms timeout=300ms retry=2`

---

## 6. 现场一定要避开的两个坑（本项目自测抓到过）

1. **别把 PLC 自己的计数器/握手位放在被臂周期搬运覆盖的区段**。
   默认 `臂 OUT0..31 → PLC 线圈 16..47`、`臂 R0..15 → PLC HR16..31`。
   PLC 自己要用这些地址就会被臂每 50 ms 写没（`selftest` 里的 `MBPULSE` 用例就是把它放到线圈 200 才通过）。
2. **习惯地址 vs 0 基地址**：本文用 `40001/00001/30001` 习惯写法；线上 PDU 是 0 基。
   ACP/示教指令里加 `Z` 前缀就是 0 基（`MBPULSE COIL Z200` = 线圈 200）。
   各家 PLC 手册有时给"Modbus 地址"（0 基）有时给"元件号"（1 基），第一次联调用
   `plc/poll_arm.py` 对一次表最稳。

## 7. 用脚本代替 PLC 先把臂点通

```bash
python3 plc/poll_arm.py --arm-ip 192.168.1.66            # 像 PLC 一样轮询臂，打印状态表
python3 plc/poll_arm.py --arm-ip 192.168.1.66 --move     # 顺带演示 40003=1 + 40010.. 直控
```
