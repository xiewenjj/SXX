#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plc/poll_arm.py — 站在 PLC 的角度轮询机械臂（臂 = Modbus TCP 从站）

用途：
  · 现场没有 PLC 时，用它当"软 PLC"把臂点通、把点表对一遍
  · PLC 工程师看这个脚本 = 看 PLC 程序该写什么（每条对应一个功能码）
  · --move 演示"PLC 给机械臂运行的脉冲/角度"的完整序列

用法：
  python3 plc/poll_arm.py --arm-ip 192.168.1.66
  python3 plc/poll_arm.py --arm-ip 127.0.0.1 --arm-mb-port 5020 --move --once
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "host"))
from core import ModbusMaster, ModbusException, ModbusTimeout, habitual   # noqa: E402

# ---- A 表：docs/03 的 0 基地址 ----
COIL_SERVO, COIL_START, COIL_PAUSE, COIL_ESTOP, COIL_ESTOPCLR = 0, 1, 2, 3, 4
COIL_HOME, COIL_STEP, COIL_MANUAL, COIL_CSTOP, COIL_ACK = 5, 6, 7, 8, 9
COIL_JOGP, COIL_JOGM = 10, 15
COIL_IN, COIL_OUT, COIL_PRG = 100, 200, 240

HR_CMD, HR_ARG, HR_MODE, HR_SPEED, HR_JOGSPD, HR_ACCEL, HR_PRGID = 0, 1, 2, 3, 4, 5, 6
HR_TGT_ANG, HR_TGT_US, HR_TGT_CNT, HR_MOVE_MS, HR_DWELL, HR_CART = 9, 14, 19, 24, 25, 29
HR_W, HR_R, HR_U, HR_ST = 39, 55, 71, 99
IR_BASE = 0          # 30001 → 0 基 0


def s16(v):
    return v - 65536 if v > 32767 else v


def read_status(mb, unit=1):
    ir = mb.read_input_registers(IR_BASE, 40)
    di = mb.read_discrete_inputs(0, 32)
    coils = mb.read_coils(COIL_IN, 32)
    outs = mb.read_coils(COIL_OUT, 32)
    names = ["run_state", "bitmap", "alarm", "line_cur", "line_total", "progress",
             "J1", "J2", "J3", "J4", "J5", "J1t", "J2t", "J3t", "J4t", "J5t",
             "us1", "us2", "us3", "us4", "us5", "X.1mm", "Y.1mm", "Z.1mm", "A.1deg",
             "IN0-15", "IN16-31", "OUT0-15", "OUT16-31", "uptime_lo", "uptime_hi", "保留", "age_ms"]
    rows = []
    for i, nm in enumerate(names):
        v = ir[i] if i < len(ir) else 0
        sv = s16(v)
        if nm.startswith("us"):
            rows.append("%-10s %6d µs" % (nm, sv))
        elif nm in ("J1", "J2", "J3", "J4", "J5", "J1t", "J2t", "J3t", "J4t", "J5t", "A.1deg"):
            rows.append("%-10s %8.1f °" % (nm, sv / 10.0))
        elif nm.startswith(("X", "Y", "Z")):
            rows.append("%-10s %8.1f mm" % (nm, sv / 10.0))
        else:
            rows.append("%-10s %8d" % (nm, sv))
    return ir, di, coils, outs, rows


RUN = {0: "IDLE", 1: "RUN", 2: "HOLD", 3: "STEP", 4: "HOMING", 5: "ESTOP", 6: "ALARM"}
DIN = {0: "POWER", 1: "SERVO_ON", 2: "RUNNING", 3: "IN_POS", 4: "WAITING_PLC", 5: "ALARM",
       6: "ESTOP", 7: "MB_MASTER", 8: "MB_ACTIVE", 9: "PLC_FRESH", 11: "CYC_STOP",
       18: "LIMIT_J1", 19: "LIMIT_J2", 20: "LIMIT_J3", 21: "LIMIT_J4", 22: "LIMIT_J5",
       23: "WDOG", 24: "ETH_LINK", 25: "HOST_LINK", 26: "PLC_LINK", 27: "MODE_AUTO",
       30: "PRG_FINISHED"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm-ip", default="192.168.1.66")
    ap.add_argument("--arm-mb-port", type=int, default=502)
    ap.add_argument("--unit", type=int, default=1)
    ap.add_argument("--hz", type=float, default=2.0)
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--move", action="store_true", help="演示 PLC→臂 的角度/脉宽直控")
    a = ap.parse_args()

    mb = ModbusMaster(a.arm_ip, a.arm_mb_port, unit=a.unit, timeout=1.2)
    try:
        mb.read_input_registers(0, 1)
    except (ModbusTimeout, ModbusException) as e:
        print("连不上臂的 Modbus 从站（%s:%d）：%s" % (a.arm_ip, a.arm_mb_port, e))
        print("  确认 MBCFG MODE 不是 OFF、端口没被防火墙挡；仿真器默认在 5020")
        return 2

    if a.move:
        print("== PLC 侧写入序列（对应各家 PLC 的 MOVE_WRITE / 数据寄存器指令）==")
        mb.write_coil(COIL_SERVO, 1)                         # 00001 使能（上电默认断使能，不写就全部被拒绝）
        time.sleep(0.2)
        mb.write_register(HR_SPEED, 60)                      # 40004 全局速度 60%
        mb.write_register(HR_MODE, 1)                        # 40003 = 1 角度直控
        mb.write_registers(HR_TGT_ANG, [300, 400, -100, 100, 500])   # 40010.. 0.1°
        print("  00001=1(使能)  40004=60  40003=1  40010..14=30.0,40.0,-10.0,10.0,50.0")
        time.sleep(2.0)
        ir, _, _, _, _ = read_status(mb, a.unit)
        print("  实际角: %s" % [s16(ir[6 + i]) / 10.0 for i in range(5)])
        mb.write_register(HR_MODE, 2)                        # 40003 = 2 脉宽直控（"PLC 给脉冲"）
        mb.write_registers(HR_TGT_US, [1500, 1600, 1400, 1500, 900])
        print("  40003=2  40015..19=1500,1600,1400,1500,900 µs")
        time.sleep(2.0)
        ir, _, _, _, _ = read_status(mb, a.unit)
        print("  当前脉宽: %s" % [s16(ir[16 + i]) for i in range(5)])
        mb.write_registers(HR_W, [1, 2, 3, 4] + [0] * 12)     # 40040.. W0..15 → 给臂的数据
        mb.write_coil(COIL_HOME, 1); mb.write_coil(COIL_HOME, 0)   # 00006 回零
        print("  00006 上升沿 = 回零")

    try:
        while True:
            ir, di, ci, co, rows = read_status(mb, a.unit)
            st = RUN.get(ir[0], "?%d" % ir[0])
            flags = " ".join(n for i, n in DIN.items() if i < len(di) and di[i])
            print("\033[2J\033[H" if not a.once else "")
            print("机械臂 @ %s:%d   run=%s" % (a.arm_ip, a.arm_mb_port, st))
            print("-" * 66)
            for i in range(0, len(rows), 2):
                left = rows[i]
                right = rows[i + 1] if i + 1 < len(rows) else ""
                print("%-22s | %s" % (left, right))
            print("-" * 66)
            print("IN(PLC→臂) = %s" % "".join(str(x & 1) for x in ci))
            print("OUT(臂→PLC)= %s" % "".join(str(x & 1) for x in co))
            print("状态位     = %s" % (flags or "-"))
            print("W0..7      = %s" % [s16(v) for v in mb.read_holding_registers(HR_W, 8)])
            print("R0..7      = %s" % [s16(v) for v in mb.read_holding_registers(HR_R, 8)])
            print("对照: 30007=%s  40100 镜像=%s" % (habitual("IR", 6), habitual("HR", HR_ST)))
            if a.once:
                break
            time.sleep(1.0 / max(0.2, a.hz))
    except KeyboardInterrupt:
        pass
    finally:
        mb.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
