#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tools/plc_sim.py — 假 PLC（Modbus TCP 从站），用来验证"臂做主站"和"上位机做主站"两条路

除了标准的 FC01/02/03/04/05/06/15/16，还带一个可配置的"小逻辑"（--auto）：
  · 看到臂把 OUT2（线圈 18）置 1 → 200 ms 后置 IN1（线圈 1）=1 并给保持寄存器 10 送一个工件号
  · 每 500 ms 让输入寄存器 0..3 输出锯齿波（模拟编码器/脉冲给臂跟随）
这样没有真 PLC 也能把整条握手链路跑通。

用法：
  python3 -I tools/plc_sim.py --port 5021 --auto
"""
import argparse
import os
import socket
import struct
import sys
import threading
import time

T0 = time.time()


class Store(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.coil = [0] * 1024
        self.disc = [0] * 256
        self.hr = [0] * 1024
        self.ir = [0] * 256
        self.rw_log = []

    def dump(self, n=12):
        with self.lock:
            return {"coil": self.coil[:n], "hr": self.hr[:n], "ir": self.ir[:n]}


class PLC(object):
    def __init__(self, store, auto=True, verbose=True):
        self.s = store
        self.auto = auto
        self.verbose = verbose
        self.t = None

    def start(self):
        self.t = threading.Thread(target=self.loop, daemon=True)
        self.t.start()

    def loop(self):
        last_saw = [False] * 1024
        while True:
            time.sleep(0.05)
            with self.s.lock:
                self.s.ir[0] = int(400 * (((time.time() * 0.5) % 2) - 1)) & 0xFFFF   # 模拟 ±400 偏移
                self.s.ir[1] = int(200 * (((time.time() * 0.3) % 2) - 1)) & 0xFFFF
                for i in range(4):
                    self.s.ir[i] = int(round(self.s.ir[i])) & 0xFFFF
                if self.auto:
                    # 工件到位握手：臂 READY(OUT0→线圈16)=1 → 200ms 后 PART(线圈1)=1
                    if self.s.coil[16] and not last_saw[16]:
                        last_saw[16] = True
                        threading.Timer(0.2, self._givePart).start()
                    if not self.s.coil[16]:
                        last_saw[16] = False
                        # 只有"是我们自己置的 1"才收回；外部(测试/上位机)直接写的线圈不抢
                        if self.s.coil[1] and getattr(self, "part_by_us", False):
                            self.s.coil[1] = 0
                            self.part_by_us = False
                    # 臂完成脉冲：用线圈 200（刻意避开 OUT0..31 的映射区 16..47，
                    # 否则会被臂自己的周期搬运覆盖 —— 这是接 PLC 时要避的坑）
                    if self.s.coil[200]:
                        # 计数器放 HR400：臂的 R0..15 默认映射到 PLC HR16..31，
                        # 放在那一段里会被臂每 50ms 回写覆盖掉（现场接 PLC 必须避开）
                        self.s.hr[400] += 1
                        self.s.coil[200] = 0
                        if self.verbose:
                            print("  [PLC] 臂完成第 %d 次循环" % self.s.hr[400])

    def _givePart(self):
        with self.s.lock:
            self.s.coil[1] = 1
            self.part_by_us = True
            self.s.hr[10] = 1200                    # 工件高度（给 MBREAD 读）
            self.s.hr[11] = 30
            if self.verbose:
                print("  [PLC] 工件到位 → 线圈1=1, HR10=1200")


def handle(conn, store, unit_filter):
    buf = b""
    tid_seen = 0
    try:
        while True:
            d = conn.recv(1024)
            if not d:
                return
            buf += d
            while len(buf) >= 8:
                ln = struct.unpack(">H", buf[4:6])[0]
                if ln < 2 or 6 + ln > len(buf):
                    break
                adu, buf = buf[:6 + ln], buf[6 + ln:]
                tid, pid, _, unit, fc = struct.unpack(">HHHBB", adu[:8])
                if pid != 0:
                    continue
                if unit_filter and unit != unit_filter:
                    continue
                b = adu[8:]
                with store.lock:
                    rsp = dispatch(fc, b, store)
                pdu = struct.pack(">B", fc) + rsp if isinstance(rsp, bytes) else struct.pack(">BB", fc | 0x80, rsp[1])
                conn.sendall(struct.pack(">HHHB", tid, 0, len(pdu) + 1, unit) + pdu)
    except OSError:
        return


def dispatch(fc, b, s):
    if fc in (1, 2):
        addr, qty = struct.unpack(">HH", b[:4])
        if not 1 <= qty <= 2000:
            return (fc, 3)
        arr = s.coil if fc == 1 else s.disc
        nb = (qty + 7) // 8
        data = bytearray(nb)
        for i in range(qty):
            v = arr[addr + i] if addr + i < len(arr) else 0
            if v:
                data[i >> 3] |= 1 << (i & 7)
        return struct.pack(">B", nb) + bytes(data)
    if fc in (3, 4):
        addr, qty = struct.unpack(">HH", b[:4])
        if not 1 <= qty <= 125:
            return (fc, 3)
        arr = s.hr if fc == 3 else s.ir
        out = b""
        for i in range(qty):
            out += struct.pack(">H", (arr[addr + i] if addr + i < len(arr) else 0) & 0xFFFF)
        return struct.pack(">B", len(out)) + out
    if fc == 5:
        addr, val = struct.unpack(">HH", b[:4])
        if val not in (0, 0xFF00):
            return (fc, 3)
        if addr < len(s.coil):
            s.coil[addr] = 1 if val else 0
        return b""
    if fc == 6:
        addr, val = struct.unpack(">HH", b[:4])
        if addr < len(s.hr):
            s.hr[addr] = val
        return b""
    if fc == 15:
        addr, qty, nb = struct.unpack(">HHB", b[:5])
        data = b[5:5 + nb]                      # addr2+qty2+字节数1 → 数据从第 5 字节起
        for i in range(qty):
            if addr + i < len(s.coil):
                s.coil[addr + i] = (data[i >> 3] >> (i & 7)) & 1
        return b""
    if fc == 16:
        addr, qty, nb = struct.unpack(">HHB", b[:5])
        data = b[5:5 + nb]
        for i in range(qty):
            if addr + i < len(s.hr):
                s.hr[addr + i] = struct.unpack(">H", data[2 * i:2 * i + 2])[0]
        return b""
    return (fc, 1)


def serve(store, host, port, unit_filter=0):
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(8)
    while True:
        c, a = srv.accept()
        threading.Thread(target=handle, args=(c, store, unit_filter), daemon=True).start()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=502)
    ap.add_argument("--unit", type=int, default=0, help="0=不检查单元号")
    ap.add_argument("--no-auto", action="store_true", help="关掉握手逻辑，只做纯寄存器")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()
    if os.geteuid() != 0 and a.port < 1024:
        print("(非 root，端口改用 %d)" % (a.port + 4500))
        a.port += 4500
    st = Store()
    plc = PLC(st, auto=not a.no_auto, verbose=not a.quiet)
    plc.start()
    print("假 PLC 监听 tcp://%s:%d  (MB_MODE=ARM 时把它填到 mb.plcIp/mb.plcPort)" % (a.host, a.port))
    try:
        serve(st, a.host, a.port, a.unit)
    except OSError as e:
        print("启动失败: %s" % e, file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
