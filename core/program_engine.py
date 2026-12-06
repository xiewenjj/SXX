# host/core/program_engine.py
from __future__ import annotations
import threading
import time
from core.program_model import Program, Instr
from core.robot_client import RobotClient
from core.plc_client import PLCClient


class EngineState:
    IDLE    = "IDLE"
    RUNNING = "RUNNING"
    PAUSED  = "PAUSED"
    ERROR   = "ERROR"


class ProgramEngine:
    def __init__(self, robot: RobotClient, plc: PLCClient):
        self.robot   = robot
        self.plc     = plc
        self.program: Program | None = None
        self.state        = EngineState.IDLE
        self.current_line = -1self._thread: threading.Thread | None = None
        self._stop_event  = threading.Event()
        self._pause_event = threading.Event()
        self._pause_event.set()   # 未暂停时保持置位# 外部回调（由 UI 层赋值）
        self.on_state_change = None   # callable(state: str, line: int)
        self.on_log= None   # callable(msg: str)

    # ── 控制接口 ──────────────────────────────────────
    def run(self, program: Program):
        if self.state == EngineState.RUNNING:
            return
        self.program = program
        self._stop_event.clear()
        self._pause_event.set()
        self._thread = threading.Thread(
            target=self._run_loop, daemon=True, name="EngineThread"
        )
        self._thread.start()

    def pause(self):
        if self.state == EngineState.RUNNING:
            self._pause_event.clear()
            self._set_state(EngineState.PAUSED)

    def resume(self):
        if self.state == EngineState.PAUSED:
            self._pause_event.set()
            self._set_state(EngineState.RUNNING, self.current_line)

    def stop(self):
        self._stop_event.set()
        self._pause_event.set()   # 解除暂停阻塞，让线程可以退出

    def is_busy(self) -> bool:
        return self.state in (EngineState.RUNNING, EngineState.PAUSED)

    # ── 执行主循环 ────────────────────────────────────
    def _run_loop(self):
        self._set_state(EngineState.RUNNING, 0)
        instrs = self.program.instructions
        labels = self.program.label_map()
        pc = 0

        while pc < len(instrs):
            # 检查停止
            if self._stop_event.is_set():
                self._log("程序已停止")
                self._set_state(EngineState.IDLE, -1)
                return

            # 等待恢复（暂停中）
            self._pause_event.wait()

            # 二次检查（resume 时可能同时收到 stop）
            if self._stop_event.is_set():
                self._log("程序已停止")
                self._set_state(EngineState.IDLE, -1)
                return

            instr = instrs[pc]
            self.current_line = pc
            self._set_state(EngineState.RUNNING, pc)
            self._log(f"[{pc+1:03d}] {instr.label()}")

            ok, next_pc = self._execute(instr, pc, labels)

            if not ok:
                self._log(f"[ERROR] 第 {pc+1} 行执行失败: {instr.label()}")
                self._set_state(EngineState.ERROR, pc)
                return

            pc = next_pc if next_pc is not None else pc + 1

        self._log("── 程序执行完毕 ──")
        self._set_state(EngineState.IDLE, -1)

    # ── 单条指令执行 ──────────────────────────────────
    def _execute(self, instr: Instr, pc: int,
                 labels: dict) -> tuple[bool, int | None]:
        p = instr.params

        match instr.type:

            case "MOVJ":
                joints = p.get("joints", {})
                speed  = int(p.get("speed", 50))
                if not self.robot.connected:
                    self._log("[WARN] 机器人未连接，MoveJ 跳过")
                    return True, None
                ok = self.robot.move_to(joints, speed)
                if not ok:
                    self._log("[WARN] MoveJ 指令无响应，继续执行")
                return True, None   # 运动失败不中断程序，仅记录警告

            case "GRIP":
                value = float(p.get("value", 0.0))
                if not self.robot.connected:
                    self._log("[WARN] 机器人未连接，Gripper 跳过")
                    return True, None
                self.robot.set_gripper(value)
                return True, None

            case "WAIT_TIME":
                secs = float(p.get("seconds", 1.0))
                self._log(f"  等待 {secs:.2f} s …")
                deadline = time.monotonic() + secs
                while time.monotonic() < deadline:
                    if self._stop_event.is_set():
                        return False, None
                    self._pause_event.wait()time.sleep(0.05)
                return True, None

            case "WAIT_DI":
                addr    = int(p.get("address", 0))
                expect  = bool(p.get("value", True))
                timeout = float(p.get("timeout", 0))
                label   = "ON" if expect else "OFF"
                self._log(f"  等待 DI[{addr}] = {label} …")
                start = time.monotonic()
                while True:
                    if self._stop_event.is_set():
                        return False, None
                    self._pause_event.wait()
                    if not self.plc.connected:
                        self._log("[WARN] PLC 未连接，WaitDI 跳过")
                        return True, None
                    val = self.plc.read_di(addr)
                    if val == expect:
                        self._log(f"  DI[{addr}] 条件满足")
                        return True, None
                    elapsed = time.monotonic() - start
                    if timeout > 0 and elapsed >= timeout:
                        self._log(
                            f"[ERROR] WaitDI addr={addr} 超时 {timeout}s"
                        )
                        return False, None
                    time.sleep(0.05)

            case "SET_DO":
                addr  = int(p.get("address", 0))
                value = bool(p.get("value", False))
                if not self.plc.connected:
                    self._log("[WARN] PLC 未连接，SetDO 跳过")
                    return True, None
                ok = self.plc.write_coil(addr, value)
                if not ok:
                    self._log(f"[ERROR] SetDO addr={addr} 写入失败")
                    return False, None
                return True, None

            case "LABEL":
                return True, None   # 标签本身不执行任何动作

            case "JUMP":
                target = p.get("target", "")
                if target in labels:
                    self._log(f"  跳转 → '{target}' (行 {labels[target]+1})")
                    return True, labels[target]
                self._log(f"[ERROR] 找不到标签 '{target}'")
                return False, None

            case "COMMENT":
                return True, None   # 注释直接跳过

            case _:
                self._log(f"[WARN] 未知指令 '{instr.type}'，跳过")
                return True, None

    # ── 内部工具 ──────────────────────────────────────
    def _set_state(self, state: str, line: int = -1):
        self.state = state
        if callable(self.on_state_change):
            self.on_state_change(state, line)

    def _log(self, msg: str):
        if callable(self.on_log):
            self.on_log(msg)
