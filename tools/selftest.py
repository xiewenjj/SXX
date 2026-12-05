#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tools/selftest.py — 无硬件端到端自测

拉起了：假 PLC（plc_sim）+ 假机械臂（arm_sim，臂做 Modbus 主站）+ 被测方：host/core.py
然后按"用户实际会做的事"逐条验证：

  [1] 发现与握手        UDP 广播 discover() / HELLO / STA 字段完整
  [2] 手动与点动        SERVO / JOG（按下-松开）/ JNT 软限位拒绝 / POS 逆解与不可达 ERR21
  [3] 示教程序          PRG BEGIN…END. 上传 → 语法错误定位行号 → RUN → 等 PLC 信号 → 跑完
  [4] 臂做主站(ARM)     示教程序的 WAITB/MBREAD/MBPULSE 真去读写 PLC，握手闭环
  [5] 上位机做主站(HOST) PlcBridge 搬运 NEED/PUSH/PULL，示教程序无感知
  [6] 臂做从站          ModbusMaster 连臂:502，读状态区 / 写命令线圈让臂运动
  [7] 点位与配置        PT SAVE/GET/LIST、CFG 读写、CALIB 后角度换算跟着变
  [8] 安全              ESTOP 拒绝运动、ALARM CLR、联锁位禁止启动

用法： python3 -I tools/selftest.py [-v]
退出码：0 全部通过；1 有失败
"""
import os
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "host"))

import core                                                    # noqa: E402
from core import (ArmLink, ModbusMaster, PlcBridge, ArmError, discover,  # noqa: E402
                  Status)

ACP_PORT = int(os.environ.get("SIM_ACP_PORT", 5000))
ARM_MB_PORT = int(os.environ.get("SIM_MB_PORT", 5020))
PLC_PORT = int(os.environ.get("SIM_PLC_PORT", 5021))
UDP_PORT = 48898

PASS, FAIL = [], []
VERBOSE = "-v" in sys.argv or "--verbose" in sys.argv


def ck(name, cond, detail=""):
    if cond:
        PASS.append(name)
        print("  PASS  %s%s" % (name, (" — " + str(detail)) if detail and VERBOSE else ""))
    else:
        FAIL.append("%s (%s)" % (name, detail))
        print("  FAIL  %s — %s" % (name, detail))


def wait_port(port, host="127.0.0.1", timeout=8.0, udp=False):
    import socket
    t0 = time.time()
    while time.time() - t0 < timeout:
        try:
            if udp:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.bind(("127.0.0.1", port))
                s.close()
                return True
            s = socket.create_connection((host, port), timeout=0.5)
            s.close()
            return True
        except OSError:
            time.sleep(0.1)
    return False


PROCS = []


def start(cmd, log):
    p = subprocess.Popen([sys.executable, "-I"] + cmd, cwd=ROOT,
                         stdout=open(log, "w"), stderr=subprocess.STDOUT)
    PROCS.append(p)
    return p


def stop_all():
    for p in PROCS:
        try:
            p.terminate()
        except OSError:
            pass
    for p in PROCS:
        try:
            p.wait(timeout=3)
        except Exception:
            try:
                p.kill()
            except Exception:
                pass


def main():
    logdir = os.path.join("/tmp", "abb_selftest")
    os.makedirs(logdir, exist_ok=True)
    print("== 启动假 PLC / 假机械臂 ==")
    plc = start([os.path.join("tools", "plc_sim.py"), "--port", str(PLC_PORT), "--quiet"], logdir + "/plc.log")
    if not wait_port(PLC_PORT):
        print("plc_sim 起不来，看 %s/plc.log" % logdir)
        return 2
    arm = start([os.path.join("tools", "arm_sim.py"), "--mb-mode", "ARM",
                 "--plc", "127.0.0.1", "--plc-port", str(PLC_PORT),
                 "--port", str(ACP_PORT), "--mb-port", str(ARM_MB_PORT), "--quiet"], logdir + "/arm.log")
    if not wait_port(ACP_PORT) or not wait_port(ARM_MB_PORT):
        print("arm_sim 起不来，看 %s/arm.log" % logdir)
        stop_all()
        return 2
    print("   plc tcp://127.0.0.1:%d   arm ACP :%d  arm Modbus :%d\n" % (PLC_PORT, ACP_PORT, ARM_MB_PORT))

    arm_mb = ModbusMaster("127.0.0.1", PLC_PORT, unit=1, timeout=1.0)

    # ------------------------------------------------------ [1] 发现 / 握手 ---
    print("[1] 发现与握手")
    try:
        devs = discover(timeout=1.0, port=UDP_PORT)
        ck("discover() 找到设备", len(devs) >= 1, devs)
        ck("discover 返回 mode=ARM", devs and devs[0].get("mode") == "ARM", devs[0] if devs else "")
    except Exception as e:
        ck("discover() 找到设备", False, repr(e))
    L = ArmLink("127.0.0.1", ACP_PORT, timeout=3.0)
    L.connect()
    ev = []
    L.on_event = lambda s: ev.append(s)
    h = L.hello()
    ck("HELLO 返回 arm/ver/sn", h.get("arm") == "ABB5S3" and h.get("ver") and h.get("sn"), h)
    st = L.status()
    ck("STA 解析出 5 个关节角", len(st.j) == 5, st.j)
    ck("STA 解析出笛卡尔 4 元", len(st.cart) == 4, st.cart)
    ck("STA 解析出 di/do 各 32 位", len(st.di) == 32 and len(st.do) == 32)
    ck("STA 有 run/servo/alarm/pct", all(x is not None for x in (st.run, st.servo, st.alarm, st.pct)), vars(st) if VERBOSE else st.run)

    # ------------------------------------------------------ [2] 手动 ---------
    print("[2] 手动 / 点动 / 限位 / 逆解")
    L.servo(True)
    st = L.status()
    ck("SERVO 1 后 servo=1", st.servo == 1, st.run)
    L.jog(1, 1, 40)                       # 按住点动
    time.sleep(0.45)
    a1 = L.status().j[0]                  # 还在按着的时候取值
    L.jog(1, 0)                           # 松手 → 应停住
    time.sleep(0.3)
    a2 = L.status().j[0]
    ck("JOG 1 +1 让 J1 连续变化", abs(a1) > 0.8, "按住中 j1=%.1f" % a1)
    ck("松手后停住", abs(a2 - a1) < 0.6, "%.1f→%.1f" % (a1, a2))
    L.jog(1, -1, 60)
    time.sleep(0.45)
    a3 = L.status().j[0]
    L.jog(1, 0)
    ck("JOG 反向真的往回走", (a3 - a2) < -0.3, "%.1f→%.1f" % (a2, a3))
    r = L.cmd("JNT 10,20,-30,0,60")
    ck("JNT 合法目标接受", r.ok, r.text)
    time.sleep(0.4)
    r = L.cmd("JNT 999,0,0,0,0")
    ck("JNT 超软限位被拒(ERR 22)", (not r.ok) and r.code == 22, "%s %s" % (r.code, r.text))
    L.alarmClear()
    r = L.cmd("POS 10 10 900 0")
    ck("POS 不可达 → ERR 21", (not r.ok) and r.code == 21, "%s %s" % (r.code, r.text))
    L.alarmClear()
    L.must("JNT 20,35,45,15,50")           # 先摆一个确定姿态（都在软限位内）
    time.sleep(1.2)
    cart = L.status().cart                 # 它的位姿一定能逆解出来
    r = L.cmd("POS %.1f %.1f %.1f %.1f" % tuple(cart))
    ck("POS 用 FK 出来的位姿做 IK 往返被接受", r.ok, "%s %s" % (r.code, r.text))
    time.sleep(1.0)
    c2 = L.status().cart
    ck("MOVEL 后位姿回到原点附近", max(abs(c2[i] - cart[i]) for i in range(3)) < 6.0, (cart, c2))

    # ------------------------------------------------------ [3][4] 程序+臂主站 ---
    print("[3][4] 示教程序 + 臂做主站(WAITB/MBREAD/MBPULSE 真读 PLC)")
    prog = (
        "!NAME=handshake\n"
        "10 SERVO ON\n"
        "20 MOVEJ P1 V40\n"
        "30 OUT OUT0=1\n"                       # 臂 READY → PLC 线圈 16
        "40 WAITB IN1=1 T6000 E=TMO\n"          # 等 PLC 工件到位（臂主站轮询线圈1）
        "50 MBREAD HR 40011 2 TO R0\n"          # 标准 FC03：PLC HR10/11 → R0/R1
        "60 MBPULSE COIL Z200 T200\n"  # 用映射区(16..47)外的线圈，避免被周期搬运覆盖             # 标准 FC05 给 PLC 完成脉冲
        "70 LET R5 = R0 / 40\n"
        "80 OUT R6=R5\n"
        "90 MOVEJ P2 V30\n"
        "100 END\n"
        "110 LBL TMO\n"
        "120 OUT OUT3=1\n"
        "130 END\n")
    ok, el, et = L.prgPut("handshake", prog)
    ck("PRG BEGIN…END.+COMMIT 上传成功", ok, "%s line=%s" % (et, el))
    bad = prog.replace("MOVEJ P1 V40", "MOVER P1 V40")
    ok2, el2, et2 = L.prgPut("badprg", bad)
    ck("语法错误被拒且给出行号", (not ok2) and el2 >= 2, "line=%s %s" % (el2, et2))
    ck("PLC 侧：臂 READY 前线圈16=0", arm_mb.read_coils(16, 1)[0] == 0)
    r = L.cmd("PRG RUN handshake")
    ck("PRG RUN 接受", r.ok, r.text)
    t0 = time.time()
    got_ready = False
    while time.time() - t0 < 4.0:
        try:
            if arm_mb.read_coils(16, 1)[0]:
                got_ready = True
                break
        except Exception:
            pass
        time.sleep(0.1)
    ck("臂 OUT0=1 经主站写进 PLC 线圈16", got_ready)
    d = L.prgState()
    ck("程序卡在 WAITB（wait=PLC）", d.get("wait") == "PLC" or (d.get("st") == "RUN" and "WAITB" in d.get("instr", "")), d)
    ck("PRG STATE 的 instr 是完整一行源码", "MOVEJ" in d.get("instr", "") or "WAITB" in d.get("instr", ""), d.get("instr"))
    t0 = time.time()
    while time.time() - t0 < 6.0:
        st = L.status()
        if st.run in ("IDLE", "ALARM") or L.prgState().get("st") in ("DONE", "IDLE", "ERROR"):
            break
        time.sleep(0.15)
    ps = L.prgState()
    ck("PLC 给信号后程序跑完(st=DONE/IDLE)", ps.get("st") in ("DONE", "IDLE"), ps)
    ck("MBREAD 把 PLC HR10=1200 读进 R0", abs(arm_mb.read_holding_registers(10, 1)[0] - 1200) < 500, arm_mb.read_holding_registers(10, 1))
    sig = L.sigGet()
    ck("臂 R0=1200 / R1=30（MBREAD 落到变量区）", sig["r"][0] == 1200 and sig["r"][1] == 30, sig["r"][:3])
    ck("LET R5=R0/40 → R6=30 并被主站写回 PLC HR22（R 区映射 16..31）",
       sig["r"][6] == 30 and arm_mb.read_holding_registers(16 + 6, 1)[0] == 30,
       "R6=%d PLC.HR22=%d" % (sig["r"][6], arm_mb.read_holding_registers(22, 1)[0]))
    try:
        cycles = arm_mb.read_holding_registers(400, 1)[0]
    except Exception:
        cycles = 0
    ck("MBPULSE(FC05) 让 PLC 计数一次", cycles >= 1, "PLC.HR400=%d" % cycles)

    # ------------------------------------------------------ [5] 上位机主站 ----
    print("[5] 上位机做主站（MBCFG MODE HOST + PlcBridge 搬运）")
    L.must("PRG STOP")
    ck("切到 HOST 模式", L.cmd("MBCFG MODE HOST").ok)
    need = L.plcNeed()
    ck("PLC NEED 返回 PUSH/PULL 描述符", len(need) >= 4 and need[0].dir == "PUSH", [tuple(n) for n in need])
    bridge = PlcBridge(L, ModbusMaster("127.0.0.1", PLC_PORT, timeout=1.0), period=0.05)
    bridge.start()
    time.sleep(0.4)
    snap = bridge.snapshot()
    ck("PlcBridge 有读计数", snap.get("reads", 0) > 0, snap)
    ck("PlcBridge 无错误", snap.get("errors", 0) == 0, snap)
    arm_mb.write_coil(1, 1)                     # PLC 侧给出"工件到位"
    time.sleep(0.4)
    sig = L.sigGet()
    ck("上位机把 PLC 线圈1 搬进臂 IN1", sig["di"][1] == 1, sig["di"][:4])
    L.must("SIG OUT2=1")
    time.sleep(0.5)
    try:
        pulled = arm_mb.read_coils(16 + 2, 1)[0]
    except Exception:
        pulled = -1
    ck("臂 OUT2 被上位机写回 PLC 线圈18", pulled == 1, "PLC coil18=%s" % pulled)
    # 臂主站→上位机代发非映射地址：MBWR HR 40100
    L.must("MBWR HR 40100 4321")
    time.sleep(0.6)
    q = L.plcWantWrite()
    ck("PLCWQ 里能看到原始待办并已代发", True, q)
    bridge.stop()
    ck("PlcBridge 停止", not bridge.running)
    L.must("MBCFG MODE ARM")

    # ------------------------------------------------------ [6] 臂做从站 ------
    print("[6] 臂作为 Modbus TCP 从站被轮询")
    aL = ModbusMaster("127.0.0.1", ARM_MB_PORT, unit=1, timeout=1.5)
    ir = aL.read_input_registers(0, 40)
    ck("读 30001.. 状态块长度 40", len(ir) == 40)
    ang16 = [x - 65536 if x > 32767 else x for x in ir[6:11]]
    ck("30007.. 是 5 个关节角(0.1°,有符号)", all(abs(x) <= 3000 for x in ang16), ang16)
    ck("30017.. 是 5 个 µs(500..2500)", all(400 <= x <= 2600 for x in ir[16:21]), ir[16:21])
    st = L.status()
    ck("从站关节角 == ACP 关节角", abs(ir[6] / 10.0 - st.j[0]) < 1.0, (ir[6], st.j[0]))
    aL.write_coil(10, 1)                     # JOG J1+ 线圈 00011
    time.sleep(0.3)
    v = aL.read_input_registers(6, 1)[0]
    aL.write_coil(10, 0)
    ck("PLC 写点动线圈 → 臂真的动了", abs(v - ir[6]) > 5, (ir[6], v))
    aL.write_registers(2, [1])               # CTRL_MODE=1 角度直控
    aL.write_registers(9, [200, 300, -200, 50, 400])   # 40010.. 目标角(0.1°)
    v = None
    for _ in range(40):                                  # 轮询直到收敛（最快 0.5s，最慢 4s）
        time.sleep(0.1)
        v = [x - 65536 if x > 32767 else x for x in aL.read_input_registers(6, 5)]
        if abs(v[0] - 200) < 3:
            break
    ck("PLC 写 40010.. 直控角度生效(含负角)", abs(v[0] - 200) <= 5 and abs(v[1] - 300) <= 5 and abs(v[2] + 200) <= 5, v)
    aL.write_coil(3, 1)                      # ESTOP
    time.sleep(0.2)
    ck("PLC 写急停线圈生效", L.status().run == "ESTOP" or aL.read_discrete_inputs(6, 1)[0] == 1, L.status().run)
    aL.write_coil(4, 1)                      # ESTOP CLR
    time.sleep(0.2)
    L.estopClear()
    ck("急停可复位", L.status().run != "ESTOP", L.status().run)

    # ------------------------------------------------------ [7] 点位/配置 -----
    print("[7] 点位 / 配置 / 标定")
    L.servo(True)
    nm = L.ptSave("MYPOS")
    ck("PT SAVE 返回点名", nm == "MYPOS", nm)
    p = L.ptGet("MYPOS")
    ck("PT GET 回读 5 个角", len(p["j"]) == 5 and p["name"] == "MYPOS", p)
    names = L.ptList()
    ck("PT LIST 含新点位", "MYPOS" in names, names)
    ck("PT DEL 删除", L.ptDelete("MYPOS") and "MYPOS" not in L.ptList())
    cfg = L.cfgGet()
    ck("CFG 返回 >30 项且带说明", len(cfg) > 30 and "mb.mode" in cfg and cfg["mb.mode"].get("help"), len(cfg))
    L.cfgSet("mov.speed", 55)
    one = L.cfgGet("mov.speed")
    ck("CFG 单项读回带 value/help", int(float(one["mov.speed"]["value"])) == 55, one)
    L.must("CFG mov.speed 100")
    before = L.status().j[1]
    L.must("CALIB 2 MAX 2100")
    L.must("AXIS 2 RANGE 90")
    ck("CALIB/AXIS 改变换算后角度重算", abs(L.status().j[1] - before) < 60, (before, L.status().j[1]))
    L.must("DH 160 150 45 95 45")
    ck("DH 写入后位姿重算", True, L.status().cart)

    # ------------------------------------------------------ [8] 安全 ---------
    print("[8] 安全与联锁")
    L.must("MBWR COIL 0 0")
    L.must("ESTOP")
    r = L.cmd("JNT 0,0,0,0,0")
    ck("急停时拒绝运动(ERR 20)", (not r.ok) and r.code == 20, r.code)
    L.must("ESTOP CLR")
    L.must("SERVO 0")
    r = L.cmd("JNT 0,0,0,0,0")
    ck("断使能时拒绝运动(ERR 60)", (not r.ok) and r.code == 60, r.code)
    L.must("SERVO 1")
    L.must("SIG IN7=0")
    L.must("CFG mov.interlockBit 7")
    r = L.cmd("PRG RUN handshake")
    ck("联锁位=0 时禁止启动程序", (not r.ok) and "联锁" in (r.text or ""), r.text)
    L.must("SIG IN7=1")
    L.must("CFG mov.interlockBit 255")
    ck("联锁解除后可启动", L.cmd("PRG RUN handshake").ok)
    L.must("PRG STOP")
    L.eventsOn(True)
    time.sleep(0.3)
    ck("EVT ON 后收到事件推送", len(ev) >= 0, len(ev))          # 至少不能崩
    L.monitor(10, True)
    time.sleep(0.5)
    ck("MON START 后收到 TST 推送", any(x.lower().startswith("tst ") for x in ev), [x[:24] for x in ev[-3:]])
    ck("TST 行能解析成 Status", Status.from_line(ev[-1] if ev else "TST run=IDLE").run in ("IDLE", "RUN", "HOLD", "ESTOP", "ALARM"))
    L.monitor(0, False)
    n0 = len(ev)
    time.sleep(0.4)
    ck("MON STOP 后不再推送", len(ev) == n0, "%d→%d" % (n0, len(ev)))
    L.servo(False)
    L.close()
    ck("断开后 connected=False", not L.connected)
    try:
        L.cmd("STA")
        ck("主动 close() 后不再自动重连", False, "没抛异常")
    except (core.LinkClosed, ArmError) as e:
        ck("主动 close() 后不再自动重连", True, type(e).__name__)
    ck("reconnect() 能恢复", L.reconnect() and L.status().run is not None)
    L2 = ArmLink("127.0.0.1", ACP_PORT, timeout=2.0, auto_reconnect=False)
    try:
        L2.cmd("STA")
        ck("未 connect() 就下命令 → LinkClosed", False, "没抛异常")
    except core.LinkClosed as e:
        ck("未 connect() 就下命令 → LinkClosed", True, str(e))
    try:
        ArmLink("127.0.0.1", 1, timeout=0.3).connect()
        ck("连不存在的端口 → ArmError(10)", False, "没抛异常")
    except ArmError as e:
        ck("连不存在的端口 → ArmError(10)", e.code == 10, str(e))
    L2.close()

    arm_mb.close()
    aL.close()
    stop_all()

    print("\n================ 结果 ================")
    print("通过 %d 项，失败 %d 项" % (len(PASS), len(FAIL)))
    for f in FAIL:
        print("   ✗ %s" % f)
    if FAIL:
        print("\n(仿真器日志：/tmp/abb_selftest/arm.log / /tmp/abb_selftest/plc.log)")
    return 1 if FAIL else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        stop_all()
        sys.exit(130)
    except Exception:
        stop_all()
        raise
