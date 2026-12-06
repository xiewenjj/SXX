# host/core/robot_client.py
import socket
import json
import threading
from config import ROBOT_IP, ROBOT_PORT


class RobotClient:
    def __init__(self):
        self.sock: socket.socket | None = None
        self.connected = False
        self._lock = threading.Lock()

    # ── 连接管理 ──────────────────────────────────────
    def connect(self) -> bool:
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.settimeout(3.0)
            s.connect((ROBOT_IP, ROBOT_PORT))
            s.settimeout(5.0)
            self.sock = s
            self.connected = True
            return True
        except OSError:
            self.connected = False
            return False

    def disconnect(self):
        self.connected = False
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    # ── 底层收发 ──────────────────────────────────────────
    def _send(self, cmd: dict) -> dict | None:
        with self._lock:
            if not self.connected or self.sock is None:
                return None
            try:
                self.sock.sendall((json.dumps(cmd) + "\n").encode())
                raw = b""
                while b"\n" not in raw:
                    chunk = self.sock.recv(1024)
                    if not chunk:
                        raise ConnectionError("connection closed")
                    raw += chunk
                return json.loads(raw.split(b"\n")[0])
            except (OSError, json.JSONDecodeError):
                self.connected = False
                return None

    # ── 指令接口 ──────────────────────────────────────────
    def set_angle(self, axis: str, angle: float) -> bool:
        """单轴立即到位（点动用）"""
        resp = self._send({"cmd": "SET_ANGLE", "axis": axis, "angle": round(angle, 2)})
        return bool(resp and resp.get("ok"))

    def move_to(self, joints: dict, speed: int = 50) -> bool:
        """多轴同步插补运动（程序执行用）"""
        payload = {
            "cmd": "MOVE_TO",
            "joints": {k: round(v, 2) for k, v in joints.items()},
            "speed": max(1, min(100, int(speed))),
        }
        resp = self._send(payload)
        return bool(resp and resp.get("ok"))

    def set_gripper(self, value: float) -> bool:
        """value: 0.0=全开, 1.0=全闭"""
        angle = round(value * 90.0, 1)
        return self.set_angle("GRIP", angle)

    def get_position(self) -> dict | None:
        """返回 {"ok":True, "joints":{"J1":...,"J2":...,...}}"""
        return self._send({"cmd": "GET_POS"})
