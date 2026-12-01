import os
import sys
import re
import json
import math
import time
import random
import struct
import socket
import threading
import numpy as np
import serial
import serial.tools.list_ports

import matplotlib
matplotlib.use("QtAgg")
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure

from PySide6.QtCore import Qt, QTimer, QThread, Signal, QRect, QSize, QPointF, QObject
from PySide6.QtGui import QFont, QColor, QPainter, QPolygonF, QPen, QTextFormat, QBrush, QSurfaceFormat
from viewport_3d import StudioRobotViewport
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QPushButton, QLabel, QComboBox, QGroupBox, QSlider, QDoubleSpinBox, QSpinBox,
    QMessageBox, QFileDialog, QTextEdit, QPlainTextEdit, QButtonGroup,
    QRadioButton, QSplitter, QLineEdit, QFrame, QCheckBox, QDialog
)

# =====================================================================
# 1. 机械臂与 RDS3120 硬件参数配置（共 5 个舵机：4运动轴 J1~J4 + 1开合夹爪）
# =====================================================================
NUM_JOINTS = 4           # J1底座 + J2大臂 + J3小臂 + J4腕俯仰（+ CH4 夹爪开合 = 共5舵机）
SERVO_MAX_ANGLE = 270.0  # RDS3120 270°版；若是 180°版请改为 180.0 并把下方偏移改为 90.0

JOINT_OFFSETS = np.array([135.0, 135.0, 135.0, 135.0])
JOINT_DIRS    = np.array([1.0,   1.0,   1.0,   1.0])

JOINT_LIMITS = np.array([
    [-180.0, 180.0],  # J1 底座旋转 (CH15 / A0，软件放开至 ±180° 全周；实物受舵机物理行程约束)
    [-85.0,  85.0],   # J2 大臂俯仰 (CH1 / A1)
    [-110.0,  30.0],  # J3 小臂俯仰 (默认零位75°，+30°对应相对大臂105°防穿模撞大臂)
    [-125.0,   5.0],  # J4 腕部俯仰 (默认零位90°垂直朝下，+5°对应相对小臂95°防撞小臂；可在标定窗口自定义)
])

DEFAULT_JOINT_LIMITS = JOINT_LIMITS.copy()


def compute_safe_j4_limits(j4_zero_deg: float, max_rel_bend_deg: float = 95.0):
    """根据当前 J4 机械零位角，按相对小臂中心线 ±max_rel_bend_deg 自动换算不撞小臂的 J4 软限位"""
    lo = max(-125.0, round(-float(max_rel_bend_deg) - float(j4_zero_deg), 1))
    hi = min(125.0, round(float(max_rel_bend_deg) - float(j4_zero_deg), 1))
    if lo >= hi:
        lo, hi = -90.0, 90.0
    return lo, hi

HOME_JOINTS = np.array([0.0, 0.0, 0.0, 0.0], dtype=float)
HOME_AXIS_ORDER = [3, 2, 1, 0]
HOME_BASE_DEG_PER_SEC = 60.0

DEFAULT_DEMO_PROGRAM = """# ABB OmniCore 风格示教程序 (支持外置5电位器示教同步 + 逐轴回零 + Modbus RTU/TCP)
# 拧动 A0~A4 电位器调好姿态后，点击上方 [+ 插入 MOVJ] 即可直接录制当前物理姿态

HOME(80)
GRIPPER(100)

# 1. 读取当前配置 PLC 的保持寄存器 HR0 与线圈 Coil0
hr_vals = MODBUS_READ_HR(0, 2)
coil0 = MODBUS_READ_COIL(0)
PRINT("PLC HR0~1:", hr_vals, "Coil0:", coil0)

# 2. 快速关节移动 (J1~J4, 自定义速度 85%)
MOVJ(25.0, 15.0, -10.0, -5.0, 85)
GRIPPER(15)
delay(250)

# 3. 慢速精密直线插补 (J1~J4, 自定义速度 v30)
MOVL(-20.0, 18.0, -15.0, -3.0, v30)
delay(250)
GRIPPER(90)

# 4. 动作完成后写入 PLC 保持寄存器 HR2 = 1 与线圈 Coil1 = True
MODBUS_WRITE_HR(2, 1)
MODBUS_WRITE_COIL(1, True)
tone(8, 1000, 150)

# 5. 中速逐轴顺序回零 (J4→J3→J2→J1)
HOME(v60)
"""


# =====================================================================
# 2. 4-DOF 解析闭式运动学、工具坐标系 (TCP) 标定与四坐标系变换引擎
# =====================================================================
TCP_ORIENT_PRESETS = [
    ("ABB 标准 (Z+沿夹爪向前, X+朝上, Y+朝右)", (0.0, 0.0, 180.0)),
    ("前向 X 规范 (X+沿夹爪向前, Z+朝上, Y+朝左)", (0.0, -90.0, 0.0)),
    ("旧版默认 (Z+沿夹爪向前, X+朝下, Y+朝左)", (0.0, 0.0, 0.0)),
    ("自定义工具姿态 (手动输入 Rx/Ry/Rz)", None),
]


def get_app_config_dir() -> str:
    if getattr(sys, "frozen", False):
        return os.path.dirname(os.path.abspath(sys.executable))
    return os.path.dirname(os.path.abspath(__file__))


class RobotKinematics:
    def __init__(self):
        self.d1 = 95.0    # 底座高度 (mm)
        self.L2 = 120.0   # 大臂长度 (mm)
        self.L3 = 115.0   # 小臂长度 (mm)
        self.L4 = 65.0    # 兼容字段：沿法兰 +Z 的工具长度 (mm)
        self.zero_pose_deg = np.array([0.0, 15.0, 75.0, 90.0], dtype=float)

        # 可标定工具坐标系 (TCP)：相对 J4 腕轴法兰中心的偏移 (mm) 与姿态 ZYX 欧拉角 (deg)
        self.tcp_name = "tool_gripper"
        self.tcp_xyz = np.array([0.0, 0.0, 65.0], dtype=float)
        self.tcp_rpy_deg = np.array([0.0, 0.0, 180.0], dtype=float)  # 默认 ABB 标准

    @staticmethod
    def _Rx(rad):
        c, s = math.cos(rad), math.sin(rad)
        return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]], dtype=float)

    @staticmethod
    def _Ry(rad):
        c, s = math.cos(rad), math.sin(rad)
        return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]], dtype=float)

    @staticmethod
    def _Rz(rad):
        c, s = math.cos(rad), math.sin(rad)
        return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]], dtype=float)

    @staticmethod
    def _Tz(d):
        T = np.eye(4, dtype=float); T[2, 3] = d; return T

    @staticmethod
    def _Trans(x, y, z):
        T = np.eye(4, dtype=float)
        T[0, 3], T[1, 3], T[2, 3] = float(x), float(y), float(z)
        return T

    def set_tcp(self, xyz, rpy_deg=None, j4_zero_deg=None, name=None):
        self.tcp_xyz = np.array([float(xyz[0]), float(xyz[1]), float(xyz[2])], dtype=float)
        self.L4 = float(self.tcp_xyz[2])
        if rpy_deg is not None:
            self.tcp_rpy_deg = np.array([float(rpy_deg[0]), float(rpy_deg[1]), float(rpy_deg[2])], dtype=float)
        if j4_zero_deg is not None:
            self.zero_pose_deg[3] = float(j4_zero_deg)
        if name is not None and str(name).strip():
            self.tcp_name = str(name).strip()

    def get_tcp_dict(self) -> dict:
        return {
            "tcp_name": self.tcp_name,
            "tcp_xyz": [round(float(v), 3) for v in self.tcp_xyz],
            "tcp_rpy_deg": [round(float(v), 3) for v in self.tcp_rpy_deg],
            "j4_zero_deg": round(float(self.zero_pose_deg[3]), 3),
            "limits_schema_ver": 3,
            "joint_limits": [[round(float(lo), 2), round(float(hi), 2)] for lo, hi in JOINT_LIMITS],
        }

    def tool_transform(self):
        rx, ry, rz = np.radians(self.tcp_rpy_deg)
        return self._Trans(*self.tcp_xyz) @ self._Rz(rz) @ self._Ry(ry) @ self._Rx(rx)

    def forward_kinematics_full(self, q_deg):
        """返回 ([T0, T1, T2, T3, T_tcp], T_flange)，其中 T_flange 为 J4 腕轴机械安装基准"""
        q_eff = np.radians(np.array(q_deg[:NUM_JOINTS], dtype=float) + self.zero_pose_deg)
        T0 = np.eye(4, dtype=float)
        T1 = self._Rz(q_eff[0]) @ self._Tz(self.d1)
        T2 = T1 @ self._Ry(q_eff[1]) @ self._Tz(self.L2)
        T3 = T2 @ self._Ry(q_eff[2]) @ self._Tz(self.L3)
        T_flange = T3 @ self._Ry(q_eff[3])
        T_tcp = T_flange @ self.tool_transform()
        return [T0, T1, T2, T3, T_tcp], T_flange

    def forward_kinematics_all(self, q_deg):
        frames, _ = self.forward_kinematics_full(q_deg)
        return frames

    def forward_kinematics(self, q_deg):
        return self.forward_kinematics_all(q_deg)[-1]

    def pose_vector(self, q_deg):
        T = self.forward_kinematics(q_deg)
        p = T[:3, 3]
        q_eff = np.array(q_deg[:NUM_JOINTS], dtype=float) + self.zero_pose_deg
        pitch = 90.0 - (q_eff[1] + q_eff[2] + q_eff[3])
        yaw = float(q_eff[0])
        return np.array([p[0], p[1], p[2], pitch, yaw], dtype=float)

    def apply_frame_jog(self, q_curr, frame_mode, delta_xyz, delta_pitch, T_user):
        T_curr = self.forward_kinematics(q_curr)
        pv_curr = self.pose_vector(q_curr)
        p_curr = T_curr[:3, 3]
        dp = np.array(delta_xyz, dtype=float)

        if frame_mode == "Base":
            p_target = p_curr + dp
        elif frame_mode == "Tool":
            p_target = p_curr + T_curr[:3, :3] @ dp
        elif frame_mode == "User":
            p_target = p_curr + T_user[:3, :3] @ dp
        else:
            p_target = p_curr + dp

        pitch_target = float(pv_curr[3]) + float(delta_pitch)
        return p_target, pitch_target

    def inverse_kinematics(self, target_xyz, target_pitch_deg, q_init_deg):
        """支持任意 3D 工具偏移 (tcp_x, tcp_y, tcp_z) 的 4-DOF 闭式解析逆解"""
        x, y, z = float(target_xyz[0]), float(target_xyz[1]), float(target_xyz[2])
        tx, ty, tz = float(self.tcp_xyz[0]), float(self.tcp_xyz[1]), float(self.tcp_xyz[2])

        r_sq = x * x + y * y
        if r_sq < ty * ty - 1e-6:
            return False, q_init_deg, f"目标在工具侧向偏置死区内 (|Y_tcp|={abs(ty):.1f}mm)"

        R_abs = math.sqrt(max(0.0, r_sq - ty * ty))
        beta_rad = math.radians(90.0 - float(target_pitch_deg))
        r_tool = tx * math.cos(beta_rad) + tz * math.sin(beta_rad)
        z_tool = -tx * math.sin(beta_rad) + tz * math.cos(beta_rad)
        zw = (z - self.d1) - z_tool

        candidates = []
        q_init = np.array(q_init_deg[:NUM_JOINTS], dtype=float)

        for r_sign in (+1.0, -1.0):
            if r_sign < 0 and R_abs < 1e-4:
                continue
            R_total = r_sign * R_abs
            if r_sq < 1e-8:
                q1_eff_deg = float(q_init[0]) + self.zero_pose_deg[0]
            else:
                q1_eff_deg = math.degrees(math.atan2(y, x) - math.atan2(ty, R_total))

            rw = R_total - r_tool
            dist_sq = rw * rw + zw * zw
            dist = math.sqrt(dist_sq)
            if dist > (self.L2 + self.L3) - 1e-6 or dist < abs(self.L2 - self.L3) + 1e-6:
                continue

            cos_q3 = max(-1.0, min(1.0, (dist_sq - self.L2 ** 2 - self.L3 ** 2) / (2.0 * self.L2 * self.L3)))
            for sign in (+1.0, -1.0):
                q3_eff = sign * math.acos(cos_q3)
                k1 = self.L2 + self.L3 * math.cos(q3_eff)
                k2 = self.L3 * math.sin(q3_eff)
                q2_eff = math.atan2(rw, zw) - math.atan2(k2, k1)
                q4_eff = beta_rad - q2_eff - q3_eff

                cand_eff = np.array([q1_eff_deg, math.degrees(q2_eff), math.degrees(q3_eff), math.degrees(q4_eff)], dtype=float)
                cand = cand_eff - self.zero_pose_deg
                cand = (cand + 180.0) % 360.0 - 180.0

                if all(JOINT_LIMITS[i, 0] - 1e-4 <= cand[i] <= JOINT_LIMITS[i, 1] + 1e-4 for i in range(NUM_JOINTS)):
                    cand = np.clip(cand, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
                    cost = float(np.linalg.norm(cand - q_init))
                    candidates.append((cost, cand))

        if not candidates:
            return False, q_init_deg, "超出工作空间或关节角度软限位"
        candidates.sort(key=lambda item: item[0])
        return True, candidates[0][1], "OK"

    def calibrate_tcp_from_poses(self, q_list, lock_y_zero=True):
        """工业四点法 (N>=3) 最小二乘 TCP 自动标定，返回 (ok, tcp_xyz, stats, msg)"""
        if len(q_list) < 3:
            return False, None, None, "至少需要记录 3 个不同姿态的标定点（推荐 4 个）"

        A_rows, b_rows, flanges = [], [], []
        for q in q_list:
            _, Tf = self.forward_kinematics_full(q)
            flanges.append(Tf)
            R, p = Tf[:3, :3], Tf[:3, 3]
            A_blk = np.hstack([R[:, [0, 2]], -np.eye(3)]) if lock_y_zero else np.hstack([R, -np.eye(3)])
            A_rows.append(A_blk)
            b_rows.append(-p)

        A = np.vstack(A_rows)
        b = np.concatenate(b_rows)
        svals = np.linalg.svd(A, compute_uv=False)
        if svals[-1] < 1e-2:
            return False, None, None, (
                "各标定点的腕部俯仰姿态差异太小，无法唯一解出 TCP！\n"
                "请保持夹爪尖端触碰桌面同一个固定尖点，同时让 J4 俯仰角在各点间变化 20° 以上。"
            )

        sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
        if lock_y_zero:
            tcp = np.array([sol[0], 0.0, sol[1]], dtype=float)
            p_ref = sol[2:5]
        else:
            tcp = sol[0:3]
            p_ref = sol[3:6]

        errs = [float(np.linalg.norm(Tf[:3, :3] @ tcp + Tf[:3, 3] - p_ref)) for Tf in flanges]
        stats = {
            "p_ref": p_ref,
            "rms_mm": float(np.sqrt(np.mean(np.square(errs)))),
            "max_mm": float(np.max(errs)),
            "errs_mm": errs,
        }
        return True, tcp, stats, "OK"

    def interpolate_movl(self, q_start, q_end, steps):
        pv0 = self.pose_vector(q_start)
        pv1 = self.pose_vector(q_end)
        traj = []
        for s in range(1, steps + 1):
            t = s / float(steps)
            p = (1.0 - t) * pv0[:3] + t * pv1[:3]
            pitch = (1.0 - t) * pv0[3] + t * pv1[3]
            traj.append((p, pitch))
        return traj


# =====================================================================
# 3. 通用 Modbus RTU / TCP 编解码引擎（供 R3/ESP32 控制板 与 PLC 共用）
# =====================================================================
def modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def modbus_tcp_exchange_sock(sock: socket.socket, tid: int, unit: int, pdu: bytes):
    """在已建立的 TCP socket 上收发一帧标准 Modbus TCP 报文，返回 (ok, resp_pdu)"""
    mbap = struct.pack(">HHHB", tid & 0xFFFF, 0, len(pdu) + 1, unit & 0xFF)
    sock.sendall(mbap + pdu)

    def _recv_exact(n):
        buf = bytearray()
        while len(buf) < n:
            chunk = sock.recv(n - len(buf))
            if not chunk:
                return b""
            buf.extend(chunk)
        return bytes(buf)

    hdr = _recv_exact(7)
    if len(hdr) < 7:
        return False, b""
    _, _, length, _ = struct.unpack(">HHHB", hdr)
    if length < 2 or length > 256:
        return False, b""
    resp_pdu = _recv_exact(length - 1)
    if len(resp_pdu) < length - 1 or (resp_pdu[0] & 0x80):
        return False, b""
    return True, resp_pdu


def modbus_rtu_exchange_ser(ser, unit: int, pdu: bytes):
    """在串口/485上收发一帧标准 Modbus RTU 报文，返回 (ok, resp_pdu)"""
    frame_no_crc = bytes([unit & 0xFF]) + pdu
    adu = frame_no_crc + struct.pack("<H", modbus_crc16(frame_no_crc))
    ser.reset_input_buffer()
    ser.write(adu)

    hdr = ser.read(2)
    if len(hdr) < 2 or hdr[0] != (unit & 0xFF):
        return False, b""
    fc = hdr[1]
    if fc & 0x80:
        ser.read(3)
        return False, b""

    if fc in (0x01, 0x03):
        b_cnt = ser.read(1)
        if len(b_cnt) < 1:
            return False, b""
        n = b_cnt[0]
        body = ser.read(n + 2)
        if len(body) < n + 2:
            return False, b""
        data, rx_crc = body[:-2], struct.unpack("<H", body[-2:])[0]
        if modbus_crc16(hdr + b_cnt + data) != rx_crc:
            return False, b""
        return True, bytes([fc]) + b_cnt + data
    else:
        body = ser.read(6)
        if len(body) < 6:
            return False, b""
        echo, rx_crc = body[:-2], struct.unpack("<H", body[-2:])[0]
        if modbus_crc16(hdr + echo) != rx_crc:
            return False, b""
        return True, bytes([fc]) + echo


# =====================================================================
# 3B. R3 / ESP32-S3 执行器四模通信驱动类
#     支持: USB 二进制串口 / 以太网 UDP / Modbus TCP (连R3) / Modbus RTU (连R3)
# =====================================================================
class ArduinoBoard:
    HEADER = 0xAA

    def __init__(self):
        self.ser = None
        self.sock = None
        self.udp_addr = None
        self.tcp_addr = None
        self.rtu_port_name = ""
        self.mb_unit = 1
        self.mb_tid = 1
        self.adc_max = 1023.0       # Uno R3 = 1023, 未来升级 ESP32-S3 自动识别为 4095
        self.is_esp32 = False
        self.transport = "SERIAL"   # "SERIAL" | "UDP" | "MODBUS_TCP" | "MODBUS_RTU"
        self.lock = threading.Lock()
        self.connected = False
        self.pot_callback = None

    def connect(self, port, baudrate=115200):
        self.connect_serial(port, baudrate)

    def connect_serial(self, port, baudrate=115200):
        self.disconnect()
        self.ser = serial.Serial(port, baudrate, timeout=0.05)
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.transport = "SERIAL"
        self.rtu_port_name = port
        self.connected = True
        ok, data = self._send_and_wait(0x00, b"", wait_reply=True)
        if ok and len(data) >= 3:
            self.adc_max = float(max(1023, data[1] | (data[2] << 8)))
            self.is_esp32 = (self.adc_max > 2000)

    def connect_udp(self, ip_str: str, port: int = 8888):
        self.disconnect()
        ip_str = ip_str.strip()
        self._validate_ip(ip_str)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("0.0.0.0", 0))
        sock.settimeout(0.45)
        self.sock = sock
        self.udp_addr = (ip_str, int(port))
        self.transport = "UDP"
        self.connected = True

        ok, data = False, b""
        for _ in range(2):
            ok, data = self._send_and_wait(0x00, b"", wait_reply=True)
            if ok:
                break
        if not ok:
            self.disconnect()
            raise TimeoutError(
                f"无法通过以太网 UDP 连接 R3 ({ip_str}:{port})。\n"
                f"请检查网线、同网段 IP (如 192.168.1.x) 及控制器已烧录 v13 固件。"
            )
        if len(data) >= 3:
            self.adc_max = float(max(1023, data[1] | (data[2] << 8)))
            self.is_esp32 = (self.adc_max > 2000)

    def connect_modbus_tcp(self, ip_str: str, port: int = 502, slave_id: int = 1):
        self.disconnect()
        ip_str = ip_str.strip()
        self._validate_ip(ip_str)
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(1.2)
        try:
            sock.connect((ip_str, int(port)))
            sock.settimeout(0.45)
        except Exception as e:
            sock.close()
            raise ConnectionError(f"无法通过 Modbus TCP 连接控制板 ({ip_str}:{port}): {e}")

        self.sock = sock
        self.tcp_addr = (ip_str, int(port))
        self.mb_unit = int(slave_id)
        self.transport = "MODBUS_TCP"
        self.connected = True

        # 读取 HR6(状态字), HR7(ADC量程) 验证 Modbus TCP 通信并自动识别 R3 / ESP32-S3
        vals = self.mb_read_hr(6, 2)
        if len(vals) < 2:
            self.disconnect()
            raise TimeoutError(f"Modbus TCP 已建立连接，但控制板(ID={slave_id})未响应 HR6~7 读取，请确认已烧录 v13 固件且站号匹配。")
        self.is_esp32 = bool(vals[0] & (1 << 3))
        self.adc_max = float(vals[1]) if vals[1] >= 1000 else 1023.0

    def connect_modbus_rtu(self, port: str, baudrate: int = 115200, parity: str = "N", slave_id: int = 1):
        self.disconnect()
        parity_map = {"N": serial.PARITY_NONE, "E": serial.PARITY_EVEN, "O": serial.PARITY_ODD}
        self.ser = serial.Serial(
            port=port,
            baudrate=int(baudrate),
            bytesize=serial.EIGHTBITS,
            parity=parity_map.get(parity, serial.PARITY_NONE),
            stopbits=serial.STOPBITS_ONE,
            timeout=0.35,
        )
        time.sleep(2.0)
        self.ser.reset_input_buffer()
        self.rtu_port_name = port
        self.mb_unit = int(slave_id)
        self.transport = "MODBUS_RTU"
        self.connected = True

        vals = self.mb_read_hr(6, 2)
        if len(vals) < 2:
            self.disconnect()
            raise TimeoutError(f"无法通过 Modbus RTU ({port}, ID={slave_id}) 读取控制板状态寄存器 HR6~7，请确认波特率、校验位、站号及 v13 固件。")
        self.is_esp32 = bool(vals[0] & (1 << 3))
        self.adc_max = float(vals[1]) if vals[1] >= 1000 else 1023.0

    @staticmethod
    def _validate_ip(ip_str: str):
        parts = ip_str.split(".")
        if len(parts) != 4 or not all(p.isdigit() and 0 <= int(p) <= 255 for p in parts):
            raise ValueError(f"非法 IP 地址: {ip_str}")

    def disconnect(self):
        with self.lock:
            if self.ser:
                try:
                    if self.ser.is_open:
                        self.ser.close()
                except Exception:
                    pass
                self.ser = None
            if self.sock:
                try:
                    self.sock.close()
                except Exception:
                    pass
                self.sock = None
            self.udp_addr = None
            self.tcp_addr = None
            self.rtu_port_name = ""
            self.connected = False

    def _is_modbus_transport(self) -> bool:
        return self.transport in ("MODBUS_TCP", "MODBUS_RTU")

    # ---- 控制板 Modbus 读写底层 (MODBUS_TCP / MODBUS_RTU 共用) ----
    def _mb_exchange(self, pdu: bytes):
        if not self.connected or not self._is_modbus_transport():
            return False, b""
        with self.lock:
            if not self.connected:
                return False, b""
            try:
                if self.transport == "MODBUS_TCP":
                    if not self.sock:
                        return False, b""
                    self.mb_tid = (self.mb_tid + 1) & 0xFFFF or 1
                    try:
                        return modbus_tcp_exchange_sock(self.sock, self.mb_tid, self.mb_unit, pdu)
                    except OSError:
                        # 自动尝试重连一次 TCP
                        try:
                            self.sock.close()
                        except Exception:
                            pass
                        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                        s.settimeout(0.6)
                        s.connect(self.tcp_addr)
                        s.settimeout(0.45)
                        self.sock = s
                        return modbus_tcp_exchange_sock(self.sock, self.mb_tid, self.mb_unit, pdu)
                else:
                    if not self.ser or not self.ser.is_open:
                        return False, b""
                    return modbus_rtu_exchange_ser(self.ser, self.mb_unit, pdu)
            except Exception:
                return False, b""

    def mb_read_hr(self, addr: int, count: int = 1):
        count = max(1, min(12, int(count)))
        pdu = struct.pack(">BHH", 0x03, int(addr) & 0xFFFF, count)
        ok, resp = self._mb_exchange(pdu)
        if not ok or len(resp) < 2 + count * 2:
            return []
        return list(struct.unpack(f">{count}H", resp[2:2 + count * 2]))

    def mb_write_hr(self, addr: int, val: int):
        pdu = struct.pack(">BHH", 0x06, int(addr) & 0xFFFF, int(val) & 0xFFFF)
        ok, _ = self._mb_exchange(pdu)
        return ok

    def mb_write_multi_hr(self, addr: int, values):
        cnt = len(values)
        pdu = struct.pack(f">BHHB{cnt}H", 0x10, int(addr) & 0xFFFF, cnt, cnt * 2, *[int(v) & 0xFFFF for v in values])
        ok, _ = self._mb_exchange(pdu)
        return ok

    def mb_read_coil(self, addr: int):
        pdu = struct.pack(">BHH", 0x01, int(addr) & 0xFFFF, 1)
        ok, resp = self._mb_exchange(pdu)
        if not ok or len(resp) < 3:
            return 0
        return int(resp[2] & 0x01)

    def mb_write_coil(self, addr: int, state: bool):
        pdu = struct.pack(">BHH", 0x05, int(addr) & 0xFFFF, 0xFF00 if state else 0x0000)
        ok, _ = self._mb_exchange(pdu)
        return ok

    # ---- 二进制帧编解码 (SERIAL / UDP 共用) ----
    def _build_frame(self, cmd, payload=b""):
        head = bytes([self.HEADER, len(payload), cmd]) + payload
        return head + bytes([sum(head) & 0xFF])

    def _parse_udp_packet(self, pkt: bytes):
        if len(pkt) < 4 or pkt[0] != self.HEADER:
            return False, 0, b""
        rlen, rcmd = pkt[1], pkt[2]
        if rlen > 30 or len(pkt) < rlen + 4:
            return False, 0, b""
        rpay = pkt[3:3 + rlen]
        rchk = pkt[3 + rlen]
        if ((self.HEADER + rlen + rcmd + sum(rpay)) & 0xFF) == rchk:
            return True, rcmd, rpay
        return False, 0, b""

    def _read_one_serial_frame_nolock(self, timeout_sec=0.45):
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            b = self.ser.read(1)
            if not b or b[0] != self.HEADER:
                continue
            hdr = self.ser.read(2)
            if len(hdr) < 2:
                continue
            rlen, rcmd = hdr[0], hdr[1]
            if rlen > 30:
                continue
            body = self.ser.read(rlen + 1)
            if len(body) < rlen + 1:
                continue
            rpay, rchk = body[:-1], body[-1]
            if ((self.HEADER + rlen + rcmd + sum(rpay)) & 0xFF) == rchk:
                return True, rcmd, rpay
        return False, 0, b""

    def _drain_udp_nolock(self):
        if not self.sock:
            return
        prev_timeout = self.sock.gettimeout()
        self.sock.setblocking(False)
        try:
            while True:
                pkt, _ = self.sock.recvfrom(64)
                ok, rcmd, rpay = self._parse_udp_packet(pkt)
                if ok:
                    self._dispatch_async_frame(rcmd, rpay)
        except (BlockingIOError, OSError):
            pass
        finally:
            self.sock.settimeout(prev_timeout if prev_timeout is not None else 0.45)

    def _dispatch_async_frame(self, rcmd, rpay):
        if rcmd == 0x81 and len(rpay) == 10 and self.pot_callback:
            adcs = struct.unpack("<5H", rpay)
            try:
                self.pot_callback(adcs)
            except Exception:
                pass

    def poll_incoming(self):
        """电位器接管模式下周期调用：二进制模式读取异步 0x81 帧；Modbus 模式主动轮询 HR10~14"""
        if not self.connected:
            return
        if self._is_modbus_transport():
            vals = self.mb_read_hr(10, 5)
            if len(vals) == 5 and self.pot_callback:
                try:
                    self.pot_callback(tuple(vals))
                except Exception:
                    pass
            return

        with self.lock:
            if not self.connected:
                return
            try:
                if self.transport == "UDP":
                    self._drain_udp_nolock()
                elif self.ser and self.ser.is_open:
                    while self.ser.in_waiting >= 14:
                        ok, rcmd, rpay = self._read_one_serial_frame_nolock(timeout_sec=0.03)
                        if not ok:
                            break
                        self._dispatch_async_frame(rcmd, rpay)
            except Exception:
                pass

    def _send_and_wait(self, cmd, payload=b"", wait_reply=True):
        if not self.connected or self._is_modbus_transport():
            return False, b""
        frame = self._build_frame(cmd, payload)
        with self.lock:
            if not self.connected:
                return False, b""
            try:
                if self.transport == "UDP":
                    if not self.sock or not self.udp_addr:
                        return False, b""
                    self._drain_udp_nolock()
                    self.sock.sendto(frame, self.udp_addr)
                    if not wait_reply:
                        return True, b""
                    deadline = time.time() + 0.50
                    while time.time() < deadline:
                        rem_t = max(0.02, deadline - time.time())
                        self.sock.settimeout(rem_t)
                        try:
                            pkt, _ = self.sock.recvfrom(64)
                        except socket.timeout:
                            break
                        ok, rcmd, rpay = self._parse_udp_packet(pkt)
                        if not ok:
                            continue
                        if rcmd == cmd:
                            return True, rpay
                        self._dispatch_async_frame(rcmd, rpay)
                    return False, b""
                else:
                    if not self.ser or not self.ser.is_open:
                        return False, b""
                    while self.ser.in_waiting >= 14:
                        ok_a, rcmd_a, rpay_a = self._read_one_serial_frame_nolock(timeout_sec=0.02)
                        if not ok_a:
                            break
                        self._dispatch_async_frame(rcmd_a, rpay_a)
                    self.ser.write(frame)
                    if not wait_reply:
                        return True, b""
                    deadline = time.time() + 0.50
                    while time.time() < deadline:
                        rem_t = max(0.02, deadline - time.time())
                        ok, rcmd, rpay = self._read_one_serial_frame_nolock(timeout_sec=rem_t)
                        if not ok:
                            continue
                        if rcmd == cmd:
                            return True, rpay
                        self._dispatch_async_frame(rcmd, rpay)
                    return False, b""
            except Exception:
                return False, b""

    # ---- 统一对外控制 API（自动适配 4 种传输通道） ----
    def set_potentiometer_mode(self, enabled: bool):
        if self._is_modbus_transport():
            return self.mb_write_coil(1, enabled)
        return self._send_and_wait(0x80, bytes([1 if enabled else 0]), wait_reply=True)[0]

    def send_joints(self, q_deg, gripper_pct):
        servo_deg = np.clip(JOINT_OFFSETS + JOINT_DIRS * np.array(q_deg[:NUM_JOINTS]), 0.0, SERVO_MAX_ANGLE)
        raw_vals = [int(round(a * 100.0)) for a in servo_deg]
        grip_int = int(np.clip(gripper_pct, 0, 100))
        if self._is_modbus_transport():
            # 单帧 FC16 原子写入 HR0~HR4 (4关节 + 夹爪)
            return self.mb_write_multi_hr(0, raw_vals + [grip_int])
        payload = struct.pack("<4hB", *raw_vals, grip_int)
        return self._send_and_wait(0x01, payload, wait_reply=False)[0]

    def emergency_stop(self):
        if self._is_modbus_transport():
            return self.mb_write_coil(0, True)
        return self._send_and_wait(0x02, b"", wait_reply=True)[0]

    def clear_estop(self):
        if self._is_modbus_transport():
            return self.mb_write_coil(0, False)
        return self._send_and_wait(0x04, b"", wait_reply=True)[0]

    def read_realtime_state(self):
        """读取控制板当前真实物理姿态与状态 -> (ok, q_deg_list, gripper_pct, flags)"""
        if not self.connected:
            return False, None, None, 0
        if self._is_modbus_transport():
            vals = self.mb_read_hr(20, 5)
            st = self.mb_read_hr(6, 1)
            if len(vals) == 5:
                q_deg = [((vals[i] / 100.0) - JOINT_OFFSETS[i]) * JOINT_DIRS[i] for i in range(NUM_JOINTS)]
                grip = int(max(0, min(100, vals[4])))
                flags = int(st[0]) if st else 0
                return True, q_deg, grip, flags
            return False, None, None, 0
        ok, data = self._send_and_wait(0x84, b"", wait_reply=True)
        if not ok or len(data) < 10:
            return False, None, None, 0
        raw_j = struct.unpack("<4H", data[:8])
        q_deg = [((raw_j[i] / 100.0) - JOINT_OFFSETS[i]) * JOINT_DIRS[i] for i in range(NUM_JOINTS)]
        grip = int(max(0, min(100, data[8])))
        flags = int(data[9])
        return True, q_deg, grip, flags

    def get_servo_config(self):
        """读取板卡 EEPROM 硬件映射配置 (0x82)"""
        if not self.connected or self._is_modbus_transport():
            return None
        ok, data = self._send_and_wait(0x82, b"", wait_reply=True)
        if not ok or len(data) < 25:
            return None
        chs = list(data[0:5])
        dirs = list(struct.unpack("<5b", data[5:10]))
        inits = [v / 10.0 for v in struct.unpack("<5H", data[10:20])]
        pot_map = list(data[20:24])
        auto_wake = bool(data[24])
        return {"ch": chs, "dir": dirs, "init": inits, "pot_map": pot_map, "auto_wake": auto_wake}

    def set_servo_config(self, cfg: dict):
        """下发硬件配置并保存至板卡 EEPROM (0x83)"""
        if not self.connected or self._is_modbus_transport():
            return False
        chs = [int(max(0, min(15, x))) for x in cfg["ch"][:5]]
        dirs = [-1 if int(x) < 0 else 1 for x in cfg["dir"][:5]]
        inits10 = [int(round(max(0.0, min(SERVO_MAX_ANGLE, float(x))) * 10.0)) for x in cfg["init"][:5]]
        pot_map = [int(max(0, min(3, x))) for x in cfg["pot_map"][:4]]
        auto_wake = 1 if cfg.get("auto_wake", True) else 0
        payload = (
            bytes(chs)
            + struct.pack("<5b", *dirs)
            + struct.pack("<5H", *inits10)
            + bytes(pot_map)
            + bytes([auto_wake])
        )
        return self._send_and_wait(0x83, payload, wait_reply=True)[0]

    def reset_servo_config(self):
        if not self.connected or self._is_modbus_transport():
            return False
        return self._send_and_wait(0x85, b"", wait_reply=True)[0]

    def set_current_pose_as_zero(self):
        if not self.connected or self._is_modbus_transport():
            return None
        ok, data = self._send_and_wait(0x86, b"", wait_reply=True)
        if not ok or len(data) < 25:
            return None
        chs = list(data[0:5])
        dirs = list(struct.unpack("<5b", data[5:10]))
        inits = [v / 10.0 for v in struct.unpack("<5H", data[10:20])]
        pot_map = list(data[20:24])
        auto_wake = bool(data[24])
        return {"ch": chs, "dir": dirs, "init": inits, "pot_map": pot_map, "auto_wake": auto_wake}

    def pinMode(self, pin: int, mode: int):
        if self._is_modbus_transport():
            return True  # Modbus Coil 2~9 写入时自动设 OUTPUT
        return self._send_and_wait(0x10, bytes([pin & 0xFF, mode & 0xFF]))[0]

    def digitalWrite(self, pin: int, val: int):
        if self._is_modbus_transport():
            if 2 <= int(pin) <= 9:
                return self.mb_write_coil(int(pin), bool(val))
            return False
        return self._send_and_wait(0x11, bytes([pin & 0xFF, 1 if val else 0]))[0]

    def digitalRead(self, pin: int):
        if self._is_modbus_transport():
            if 2 <= int(pin) <= 9:
                return self.mb_read_coil(int(pin))
            return 0
        ok, data = self._send_and_wait(0x12, bytes([pin & 0xFF]))
        return int(data[1]) if (ok and len(data) >= 2) else 0

    def analogWrite(self, pin: int, duty: int):
        return self._send_and_wait(0x13, bytes([pin & 0xFF, max(0, min(255, int(duty)))]))[0]

    def analogRead(self, pin: int):
        if self._is_modbus_transport():
            # 14~18 对应 A0~A4 -> HR10~14
            if 14 <= int(pin) <= 18:
                vals = self.mb_read_hr(10 + (int(pin) - 14), 1)
                return vals[0] if vals else 0
            return 0
        ok, data = self._send_and_wait(0x14, bytes([pin & 0xFF]))
        return int(data[1] | (data[2] << 8)) if (ok and len(data) >= 3) else 0

    def pulseIn(self, pin: int, state: int, timeout_us: int = 30000):
        ok, data = self._send_and_wait(0x15, struct.pack("<BBH", pin & 0xFF, 1 if state else 0, min(65535, int(timeout_us // 10))))
        return int(struct.unpack("<I", data[:4])[0]) if (ok and len(data) >= 4) else 0

    def servoWriteUs(self, channel: int, us: int):
        return self._send_and_wait(0x20, struct.pack("<BH", channel & 0xFF, max(500, min(2500, int(us)))))[0]

    def i2cWrite(self, addr: int, reg: int, data_bytes):
        if isinstance(data_bytes, int):
            data_bytes = bytes([data_bytes & 0xFF])
        elif isinstance(data_bytes, (list, tuple)):
            data_bytes = bytes([x & 0xFF for x in data_bytes])
        ok, data = self._send_and_wait(0x30, bytes([addr & 0xFF, reg & 0xFF]) + data_bytes)
        return int(data[0]) if (ok and len(data) >= 1) else -1

    def i2cRead(self, addr: int, reg: int, length: int = 1):
        ok, data = self._send_and_wait(0x31, bytes([addr & 0xFF, reg & 0xFF, length & 0xFF]))
        return list(data) if ok else []

    def spiTransfer(self, cs_pin: int, tx_bytes):
        if isinstance(tx_bytes, int):
            tx_bytes = bytes([tx_bytes & 0xFF])
        elif isinstance(tx_bytes, (list, tuple)):
            tx_bytes = bytes([x & 0xFF for x in tx_bytes])
        ok, data = self._send_and_wait(0x40, bytes([cs_pin & 0xFF]) + tx_bytes)
        return list(data) if ok else []

    def tone(self, pin: int, freq: int, duration_ms: int = 0):
        return self._send_and_wait(0x50, struct.pack("<BHH", pin & 0xFF, int(freq), int(duration_ms)))[0]

    def noTone(self, pin: int):
        return self.tone(pin, 0, 0)

    def eepromWrite(self, addr: int, val: int):
        return self._send_and_wait(0x60, struct.pack("<BHB", 1, int(addr), int(val) & 0xFF))[0]

    def eepromRead(self, addr: int):
        ok, data = self._send_and_wait(0x60, struct.pack("<BH", 0, int(addr)))
        return int(data[0]) if (ok and len(data) >= 1) else 0

    def w5500_modbus_req(self, ip_str: str, port: int, unit: int, func: int, reg: int, val_or_cnt: int):
        if self._is_modbus_transport():
            return False, b""
        ip_bytes = bytes(int(x) & 0xFF for x in ip_str.strip().split("."))
        if len(ip_bytes) != 4:
            raise ValueError(f"非法 IP 地址: {ip_str}")
        payload = ip_bytes + struct.pack("<HBBHH", int(port), int(unit) & 0xFF, int(func) & 0xFF, int(reg), int(val_or_cnt))
        ok, data = self._send_and_wait(0x70, payload)
        if not ok or len(data) < 1 or data[0] != 1:
            return False, b""
        return True, data[1:]


# =====================================================================
# 4. 上位机统一 PLC Modbus 主站管理器
#    支持 3 种路径：
#      - PC_RTU    : PC 上位机直连 USB 转 RS485 (支持与 R3 RTU 同口异站号共用485总线)
#      - PC_TCP    : PC 上位机网卡直接 Modbus TCP 连 PLC (不依赖 R3 是否在线)
#      - BOARD_TCP : 经 R3/ESP32 作为主站通过 W5500/Wi-Fi 代读写 PLC
# =====================================================================
class ModbusPLCClient:
    def __init__(self, board: ArduinoBoard):
        self.board = board
        self.lock = threading.Lock()
        self.rtu_ser = None
        self.tcp_sock = None
        self.tcp_tid = 1
        self.config = {
            "mode": "PC_RTU",       # "PC_RTU" | "PC_TCP" | "BOARD_TCP"
            "rtu_port": "",
            "rtu_baud": 9600,
            "rtu_parity": "N",
            "tcp_ip": "192.168.1.10",
            "tcp_port": 502,
            "slave_id": 1,
        }

    def update_config(self, cfg: dict):
        with self.lock:
            if (cfg.get("mode") != self.config.get("mode") or
                cfg.get("rtu_port") != self.config.get("rtu_port") or
                cfg.get("rtu_baud") != self.config.get("rtu_baud") or
                cfg.get("rtu_parity") != self.config.get("rtu_parity")):
                self._close_rtu_nolock()
            if (cfg.get("mode") != self.config.get("mode") or
                cfg.get("tcp_ip") != self.config.get("tcp_ip") or
                cfg.get("tcp_port") != self.config.get("tcp_port")):
                self._close_tcp_nolock()
            self.config.update(cfg)

    def _close_rtu_nolock(self):
        if self.rtu_ser:
            try:
                if self.rtu_ser.is_open:
                    self.rtu_ser.close()
            except Exception:
                pass
            self.rtu_ser = None

    def _close_tcp_nolock(self):
        if self.tcp_sock:
            try:
                self.tcp_sock.close()
            except Exception:
                pass
            self.tcp_sock = None

    def close(self):
        with self.lock:
            self._close_rtu_nolock()
            self._close_tcp_nolock()

    def _ensure_rtu_open(self):
        port = self.config.get("rtu_port", "")
        if not port:
            raise RuntimeError("未选择 PLC 的 Modbus RTU 串口 (USB转RS485)")
        if self.rtu_ser and self.rtu_ser.is_open:
            return
        parity_map = {"N": serial.PARITY_NONE, "E": serial.PARITY_EVEN, "O": serial.PARITY_ODD}
        self.rtu_ser = serial.Serial(
            port=port,
            baudrate=int(self.config.get("rtu_baud", 9600)),
            bytesize=serial.EIGHTBITS,
            parity=parity_map.get(self.config.get("rtu_parity", "N"), serial.PARITY_NONE),
            stopbits=serial.STOPBITS_ONE,
            timeout=0.35,
        )

    def _pc_tcp_exchange(self, ip_str: str, port: int, unit: int, pdu: bytes):
        with self.lock:
            target = (ip_str.strip(), int(port))
            for attempt in range(2):
                try:
                    if self.tcp_sock is None:
                        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                        s.settimeout(0.8)
                        s.connect(target)
                        s.settimeout(0.45)
                        self.tcp_sock = s
                    self.tcp_tid = (self.tcp_tid + 1) & 0xFFFF or 1
                    ok, resp_pdu = modbus_tcp_exchange_sock(self.tcp_sock, self.tcp_tid, unit, pdu)
                    if ok:
                        return True, resp_pdu
                    self._close_tcp_nolock()
                except Exception:
                    self._close_tcp_nolock()
                    if attempt == 1:
                        return False, b""
            return False, b""

    def _pc_rtu_exchange(self, unit: int, pdu: bytes):
        port = self.config.get("rtu_port", "")
        # 若 R3 与 PLC 挂在同一根 RS485 总线（同 COM 口、不同从站 ID），自动共享 board.ser 串口与锁
        if (self.board.connected and self.board.transport == "MODBUS_RTU" and
                self.board.rtu_port_name == port and self.board.ser and self.board.ser.is_open):
            with self.board.lock:
                try:
                    return modbus_rtu_exchange_ser(self.board.ser, unit, pdu)
                except Exception:
                    return False, b""
        with self.lock:
            try:
                self._ensure_rtu_open()
                return modbus_rtu_exchange_ser(self.rtu_ser, unit, pdu)
            except Exception:
                return False, b""

    def _exchange(self, func: int, reg: int, val_or_cnt: int, slave_id=None, ip_override=None):
        unit = int(slave_id) if slave_id is not None else int(self.config.get("slave_id", 1))
        mode = self.config.get("mode", "PC_RTU")
        if ip_override and mode == "PC_RTU":
            mode = "PC_TCP"

        pdu = struct.pack(">BHH", func & 0xFF, reg & 0xFFFF, val_or_cnt & 0xFFFF)

        if mode == "PC_RTU":
            if not self.config.get("rtu_port"):
                return True, b"\x00" * 20, True
            ok, resp_pdu = self._pc_rtu_exchange(unit, pdu)
            if not ok:
                return False, b"", False
            data = resp_pdu[2:] if func in (0x01, 0x03) else b"\x01"
            return True, data, False

        elif mode == "PC_TCP":
            ip = ip_override if ip_override else self.config.get("tcp_ip", "192.168.1.10")
            port = int(self.config.get("tcp_port", 502))
            if not ip:
                return True, b"\x00" * 20, True
            ok, resp_pdu = self._pc_tcp_exchange(ip, port, unit, pdu)
            if not ok:
                return False, b"", False
            data = resp_pdu[2:] if func in (0x01, 0x03) else b"\x01"
            return True, data, False

        else:  # BOARD_TCP: 经 R3/ESP32 作为主站通过 W5500/Wi-Fi 读写 PLC
            if not self.board.connected:
                return True, b"\x00" * 20, True
            if self.board._is_modbus_transport():
                raise RuntimeError("使用[R3主站代读写]时，请将顶部 R3 连接设为 USB 二进制或以太网 UDP；若直连 PLC 请选[PC直连 Modbus TCP]。")
            ip = ip_override if ip_override else self.config.get("tcp_ip", "192.168.1.10")
            port = int(self.config.get("tcp_port", 502))
            ok, data = self.board.w5500_modbus_req(ip, port, unit, func, reg, val_or_cnt)
            return ok, data, False

    def read_holding(self, addr: int, count: int = 1, slave_id=None, ip_override=None):
        count = max(1, min(10, int(count)))
        ok, raw, is_sim = self._exchange(0x03, addr, count, slave_id, ip_override)
        if is_sim:
            return [0] * count, True
        if not ok or len(raw) < count * 2:
            return [], False
        return list(struct.unpack(f">{count}H", raw[:count * 2])), False

    def write_holding(self, addr: int, val: int, slave_id=None, ip_override=None):
        ok, _, is_sim = self._exchange(0x06, addr, int(val) & 0xFFFF, slave_id, ip_override)
        return ok, is_sim

    def read_coil(self, addr: int, slave_id=None, ip_override=None):
        ok, raw, is_sim = self._exchange(0x01, addr, 1, slave_id, ip_override)
        if is_sim:
            return 0, True
        if not ok or len(raw) < 1:
            return 0, False
        return int(raw[0] & 0x01), False

    def write_coil(self, addr: int, state: bool, slave_id=None, ip_override=None):
        coil_val = 0xFF00 if state else 0x0000
        ok, _, is_sim = self._exchange(0x05, addr, coil_val, slave_id, ip_override)
        return ok, is_sim


# =====================================================================
# 5. ABB OmniCore 风格带左侧程序指针 (PP) 的代码编辑器
# =====================================================================
class ProgramPointerGutter(QWidget):
    def __init__(self, editor):
        super().__init__(editor)
        self.editor = editor

    def sizeHint(self):
        return QSize(self.editor.gutter_width(), 0)

    def paintEvent(self, event):
        self.editor.paint_gutter(event)


class OmniCoreCodeEditor(QPlainTextEdit):
    def __init__(self, text="", parent=None):
        super().__init__(text, parent)
        self.pp_line = 1
        self.is_running = False
        self.gutter = ProgramPointerGutter(self)

        self.blockCountChanged.connect(self._update_gutter_width)
        self.updateRequest.connect(self._update_gutter)
        self.cursorPositionChanged.connect(self._refresh_highlights)

        self.setFont(QFont("Consolas", 10))
        self.setLineWrapMode(QPlainTextEdit.NoWrap)
        self._update_gutter_width(0)
        self._refresh_highlights()

    def gutter_width(self):
        digits = max(2, len(str(max(1, self.blockCount()))))
        return 30 + self.fontMetrics().horizontalAdvance("9") * digits + 10

    def _update_gutter_width(self, _):
        self.setViewportMargins(self.gutter_width(), 0, 0, 0)

    def _update_gutter(self, rect, dy):
        if dy:
            self.gutter.scroll(0, dy)
        else:
            self.gutter.update(0, rect.y(), self.gutter.width(), rect.height())
        if rect.contains(self.viewport().rect()):
            self._update_gutter_width(0)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        cr = self.contentsRect()
        self.gutter.setGeometry(QRect(cr.left(), cr.top(), self.gutter_width(), cr.height()))

    def set_program_pointer(self, line_no: int, running: bool = None, scroll: bool = True):
        max_line = max(1, self.blockCount())
        self.pp_line = max(1, min(int(line_no), max_line))
        if running is not None:
            self.is_running = running
        self._refresh_highlights()
        self.gutter.update()
        if scroll:
            block = self.document().findBlockByNumber(self.pp_line - 1)
            if block.isValid():
                cursor = self.textCursor()
                cursor.setPosition(block.position())
                self.setTextCursor(cursor)
                self.centerCursor()

    def set_running_state(self, running: bool):
        self.is_running = running
        self._refresh_highlights()
        self.gutter.update()

    def _refresh_highlights(self):
        selections = []
        cur_sel = QTextEdit.ExtraSelection()
        cur_sel.format.setBackground(QColor("#F3F6FA"))
        cur_sel.format.setProperty(QTextFormat.FullWidthSelection, True)
        cur_sel.cursor = self.textCursor()
        cur_sel.cursor.clearSelection()
        selections.append(cur_sel)

        block = self.document().findBlockByNumber(self.pp_line - 1)
        if block.isValid():
            pp_sel = QTextEdit.ExtraSelection()
            pp_sel.format.setBackground(QColor("#FEF08A") if self.is_running else QColor("#FEF9C3"))
            pp_sel.format.setProperty(QTextFormat.FullWidthSelection, True)
            pp_cursor = self.textCursor()
            pp_cursor.setPosition(block.position())
            pp_cursor.clearSelection()
            pp_sel.cursor = pp_cursor
            selections.append(pp_sel)

        self.setExtraSelections(selections)

    def paint_gutter(self, event):
        painter = QPainter(self.gutter)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.fillRect(event.rect(), QColor("#F3F5F8"))
        painter.setPen(QPen(QColor("#D8DEE6"), 1))
        painter.drawLine(self.gutter.width() - 1, event.rect().top(), self.gutter.width() - 1, event.rect().bottom())

        block = self.firstVisibleBlock()
        block_num = block.blockNumber()
        top = round(self.blockBoundingGeometry(block).translated(self.contentOffset()).top())
        bottom = top + round(self.blockBoundingRect(block).height())
        line_h = self.fontMetrics().height()

        while block.isValid() and top <= event.rect().bottom():
            if block.isVisible() and bottom >= event.rect().top():
                line_no = block_num + 1
                is_pp = (line_no == self.pp_line)
                if is_pp:
                    painter.fillRect(QRect(0, top, self.gutter.width() - 1, line_h), QColor("#FDE68A" if self.is_running else "#FEF3C7"))
                    cy = top + line_h / 2.0
                    arrow = QPolygonF([
                        QPointF(4,  cy - 4.5), QPointF(14, cy - 4.5), QPointF(14, cy - 7.5),
                        QPointF(23, cy),
                        QPointF(14, cy + 7.5), QPointF(14, cy + 4.5), QPointF(4,  cy + 4.5),
                    ])
                    painter.setBrush(QBrush(QColor("#F59E0B" if self.is_running else "#FBBF24")))
                    painter.setPen(QPen(QColor("#B45309"), 1.2))
                    painter.drawPolygon(arrow)

                painter.setPen(QColor("#111827") if is_pp else QColor("#6B7280"))
                f = self.font(); f.setBold(is_pp); painter.setFont(f)
                painter.drawText(24, top, self.gutter.width() - 30, line_h, Qt.AlignRight | Qt.AlignVCenter, str(line_no))

            block = block.next()
            top = bottom
            bottom = top + round(self.blockBoundingRect(block).height())
            block_num += 1


# =====================================================================
# 6. 机器人程序执行线程
# =====================================================================
class ProgramAbortedError(Exception):
    pass


SPEED_PRESETS = {
    "v5": 5.0, "v10": 10.0, "v20": 20.0, "v30": 30.0, "v40": 40.0,
    "v50": 50.0, "v60": 60.0, "v70": 70.0, "v80": 80.0, "v90": 90.0,
    "v100": 100.0, "v200": 100.0, "v500": 100.0, "v1000": 100.0, "vmax": 100.0,
}


def parse_custom_speed(val, default=100.0) -> float:
    if val is None:
        return float(default)
    if isinstance(val, (int, float)):
        return float(max(1.0, min(100.0, val)))
    if isinstance(val, str):
        s = val.strip().lower().rstrip("%")
        if s in SPEED_PRESETS:
            return SPEED_PRESETS[s]
        if s.startswith("v") and s[1:].isdigit():
            return float(max(1.0, min(100.0, int(s[1:]))))
        return float(max(1.0, min(100.0, float(s))))
    raise ValueError(f"无法识别的速度参数: {val}")


class ProgramRunnerThread(QThread):
    pose_updated = Signal(object, int)
    line_changed = Signal(int)
    log_message = Signal(str)
    finished_signal = Signal(str)

    def __init__(self, code_text, kin, board, plc, start_q, start_grip, get_speed_fn, loop=False, line_offset=0):
        super().__init__()
        self.code_text = code_text
        self.kin = kin
        self.board = board
        self.plc = plc
        self.q_curr = start_q.copy()
        self.grip_curr = int(start_grip)
        self.get_speed_fn = get_speed_fn
        self.loop = loop
        self.line_offset = int(line_offset)
        self._stop_event = threading.Event()
        self._pause_event = threading.Event()
        self._pause_event.set()
        self._start_time = time.perf_counter()

    def stop(self):
        self._pause_event.set()
        self._stop_event.set()

    def set_paused(self, paused: bool):
        if paused:
            self._pause_event.clear()
        else:
            self._pause_event.set()

    def is_paused(self) -> bool:
        return not self._pause_event.is_set()

    def _check_control(self):
        while not self._pause_event.is_set():
            if self._stop_event.is_set():
                raise ProgramAbortedError()
            time.sleep(0.02)
        if self._stop_event.is_set():
            raise ProgramAbortedError()

    def _sleep_interruptible(self, seconds):
        end = time.perf_counter() + seconds
        while time.perf_counter() < end:
            self._check_control()
            time.sleep(min(0.01, max(0.0, end - time.perf_counter())))

    def _emit_and_send(self, q, grip, draw=True):
        self.q_curr = np.array(q, dtype=float)
        self.grip_curr = int(np.clip(grip, 0, 100))
        if self.board.connected:
            self.board.send_joints(self.q_curr, self.grip_curr)
        if draw:
            self.pose_updated.emit(self.q_curr.copy(), self.grip_curr)

    def _parse_joints_and_speed(self, args, kw_speed=None):
        cmd_speed_raw = kw_speed
        if len(args) >= 1 and isinstance(args[0], (list, tuple, np.ndarray)):
            arr = list(args[0])
            if len(args) >= 2 and cmd_speed_raw is None:
                cmd_speed_raw = args[1]
        elif len(args) == 5:
            arr = list(args[:4])
            if cmd_speed_raw is None:
                cmd_speed_raw = args[4]
        elif len(args) == 4:
            arr = list(args)
        else:
            raise ValueError("5舵机(4运动轴) MOVJ / MOVL 需要 4 个关节角 (J1~J4)，可选第 5 个自定义速度参数")

        if len(arr) != NUM_JOINTS:
            raise ValueError(f"关节角数量必须为 {NUM_JOINTS} 个 (J1~J4)")
        q_target = np.clip(np.array(arr, dtype=float), JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
        cmd_speed = parse_custom_speed(cmd_speed_raw, default=100.0)
        return q_target, cmd_speed

    def _compute_effective_speed(self, cmd_speed: float):
        override = float(max(5.0, min(100.0, self.get_speed_fn())))
        eff = max(4.0, cmd_speed * (override / 100.0))
        return override, eff

    def _build_sandbox(self):
        b = self.board
        plc = self.plc
        sim_tag = "" if b.connected else "[仿真]"

        def MOVJ(*args, speed=None):
            self._check_control()
            q_end, cmd_spd = self._parse_joints_and_speed(args, kw_speed=speed)
            override, eff_spd = self._compute_effective_speed(cmd_spd)
            steps = min(350, max(10, int(round(48.0 / (eff_spd / 100.0)))))
            q_start = self.q_curr.copy()
            self.log_message.emit(
                f"▶ MOVJ -> {[round(x,1) for x in q_end]} (速度:{cmd_spd:.0f}%×{override:.0f}%={eff_spd:.0f}%)"
            )
            for s in range(1, steps + 1):
                self._check_control()
                t = s / float(steps)
                q = (1.0 - t) * q_start + t * q_end
                self._emit_and_send(q, self.grip_curr, draw=(s % 2 == 0 or s == steps))
                self._sleep_interruptible(0.02)

        def MOVL(*args, speed=None):
            self._check_control()
            q_end, cmd_spd = self._parse_joints_and_speed(args, kw_speed=speed)
            override, eff_spd = self._compute_effective_speed(cmd_spd)
            steps = min(380, max(12, int(round(52.0 / (eff_spd / 100.0)))))
            traj = self.kin.interpolate_movl(self.q_curr, q_end, steps)
            q_prev = self.q_curr.copy()
            self.log_message.emit(
                f"▶ MOVL -> {[round(x,1) for x in q_end]} (速度:{cmd_spd:.0f}%×{override:.0f}%={eff_spd:.0f}%)"
            )
            for idx, (p_tgt, pitch_tgt) in enumerate(traj):
                self._check_control()
                ok, q_sol, msg = self.kin.inverse_kinematics(p_tgt, pitch_tgt, q_prev)
                if not ok:
                    raise RuntimeError(f"MOVL 逆解失败: {msg}")
                q_prev = q_sol
                self._emit_and_send(q_sol, self.grip_curr, draw=(idx % 2 == 0 or idx == len(traj) - 1))
                self._sleep_interruptible(0.02)

        def MOVL_POSE(x, y, z, pitch=-90.0, speed=None):
            self._check_control()
            ok, q_end, msg = self.kin.inverse_kinematics([x, y, z], pitch, self.q_curr)
            if not ok:
                raise RuntimeError(f"MOVL_POSE 目标不可达: {msg}")
            MOVL(q_end, speed=speed)

        def GRIPPER(pct):
            self._check_control()
            self.log_message.emit(f"▶ GRIPPER({int(pct)}%) [CH4 夹爪开合]")
            self._emit_and_send(self.q_curr, int(pct), draw=True)
            self._sleep_interruptible(0.14)

        def HOME(speed=None, order=None, gripper=None):
            self._check_control()
            cmd_spd = parse_custom_speed(speed, default=100.0)
            override, eff_spd = self._compute_effective_speed(cmd_spd)
            if order is None:
                axis_order = list(HOME_AXIS_ORDER)
            else:
                axis_order = [int(a) - 1 for a in order if 1 <= int(a) <= NUM_JOINTS]
                if not axis_order:
                    axis_order = list(HOME_AXIS_ORDER)

            order_str = "→".join(f"J{i+1}" for i in axis_order)
            self.log_message.emit(
                f"▶ HOME 逐轴回零 (顺序:{order_str}, 速度:{cmd_spd:.0f}%×{override:.0f}%={eff_spd:.0f}%)"
            )
            deg_per_step = max(0.08, HOME_BASE_DEG_PER_SEC * (eff_spd / 100.0) * 0.02)

            for idx in axis_order:
                self._check_control()
                start_val = float(self.q_curr[idx])
                target_val = float(HOME_JOINTS[idx])
                diff = target_val - start_val
                if abs(diff) < 0.05:
                    continue
                steps = min(350, max(8, int(math.ceil(abs(diff) / deg_per_step))))
                self.log_message.emit(f"  ↳ 回零 J{idx+1}: {start_val:.1f}° → {target_val:.1f}°")
                for s in range(1, steps + 1):
                    self._check_control()
                    t = s / float(steps)
                    q_step = self.q_curr.copy()
                    q_step[idx] = start_val + diff * t
                    self._emit_and_send(q_step, self.grip_curr, draw=(s % 2 == 0 or s == steps))
                    self._sleep_interruptible(0.02)

            if gripper is not None:
                target_g = int(np.clip(gripper, 0, 100))
                start_g = int(self.grip_curr)
                g_diff = target_g - start_g
                if abs(g_diff) >= 1:
                    g_steps = min(150, max(6, int(math.ceil(abs(g_diff) / max(0.5, 60.0 * (eff_spd / 100.0) * 0.02)))))
                    self.log_message.emit(f"  ↳ 回零 夹爪: {start_g}% → {target_g}%")
                    for s in range(1, g_steps + 1):
                        self._check_control()
                        g_val = int(round(start_g + g_diff * (s / float(g_steps))))
                        self._emit_and_send(self.q_curr, g_val, draw=(s % 2 == 0 or s == g_steps))
                        self._sleep_interruptible(0.02)

        def WAIT_DI(pin, state, timeout_ms=0):
            self._check_control()
            self.log_message.emit(f"⏳ WAIT_DI(D{pin} == {state}) {sim_tag}")
            if not b.connected:
                self._sleep_interruptible(0.25)
                return True
            t0 = time.perf_counter()
            while True:
                self._check_control()
                if b.digitalRead(pin) == (1 if state else 0):
                    return True
                if timeout_ms > 0 and (time.perf_counter() - t0) * 1000.0 >= timeout_ms:
                    self.log_message.emit(f"⚠ WAIT_DI(D{pin}) 超时")
                    return False
                self._sleep_interruptible(0.03)

        # ---- Modbus RTU / TCP 统一读写指令 ----
        def MODBUS_READ_HR(addr_or_ip, count_or_addr=1, extra=1, slave_id=None):
            self._check_control()
            if isinstance(addr_or_ip, str):
                ip_ov, addr, cnt, sid = addr_or_ip, int(count_or_addr), int(extra), slave_id
            else:
                ip_ov, addr, cnt, sid = None, int(addr_or_ip), int(count_or_addr), slave_id
            vals, is_sim = plc.read_holding(addr, cnt, slave_id=sid, ip_override=ip_ov)
            tag = "[仿真]" if is_sim else f"[{plc.config['mode']}]"
            self.log_message.emit(f"• {tag} MODBUS_READ_HR(HR{addr}, cnt={cnt}) -> {vals}")
            return vals

        def MODBUS_WRITE_HR(addr_or_ip, val_or_addr, extra=0, slave_id=None):
            self._check_control()
            if isinstance(addr_or_ip, str):
                ip_ov, addr, val, sid = addr_or_ip, int(val_or_addr), int(extra), slave_id
            else:
                ip_ov, addr, val, sid = None, int(addr_or_ip), int(val_or_addr), slave_id
            ok, is_sim = plc.write_holding(addr, val, slave_id=sid, ip_override=ip_ov)
            tag = "[仿真]" if is_sim else f"[{plc.config['mode']}]"
            self.log_message.emit(f"• {tag} MODBUS_WRITE_HR(HR{addr} = {val}) -> {'成功' if ok else '失败'}")
            return ok

        def MODBUS_WRITE_MULTI_HR(addr, values, slave_id=None):
            self._check_control()
            all_ok = True
            for idx, v in enumerate(values):
                ok, _ = plc.write_holding(int(addr) + idx, int(v), slave_id=slave_id)
                all_ok = all_ok and ok
            self.log_message.emit(f"• [{plc.config['mode']}] MODBUS_WRITE_MULTI_HR(HR{addr}, {list(values)}) -> {'成功' if all_ok else '失败'}")
            return all_ok

        def MODBUS_READ_COIL(addr_or_ip, addr_if_ip=0, slave_id=None):
            self._check_control()
            if isinstance(addr_or_ip, str):
                ip_ov, addr, sid = addr_or_ip, int(addr_if_ip), slave_id
            else:
                ip_ov, addr, sid = None, int(addr_or_ip), slave_id
            val, is_sim = plc.read_coil(addr, slave_id=sid, ip_override=ip_ov)
            tag = "[仿真]" if is_sim else f"[{plc.config['mode']}]"
            self.log_message.emit(f"• {tag} MODBUS_READ_COIL(Coil{addr}) -> {val}")
            return val

        def MODBUS_WRITE_COIL(addr_or_ip, state_or_addr, extra=False, slave_id=None):
            self._check_control()
            if isinstance(addr_or_ip, str):
                ip_ov, addr, st, sid = addr_or_ip, int(state_or_addr), bool(extra), slave_id
            else:
                ip_ov, addr, st, sid = None, int(addr_or_ip), bool(state_or_addr), slave_id
            ok, is_sim = plc.write_coil(addr, st, slave_id=sid, ip_override=ip_ov)
            tag = "[仿真]" if is_sim else f"[{plc.config['mode']}]"
            self.log_message.emit(f"• {tag} MODBUS_WRITE_COIL(Coil{addr} = {int(st)}) -> {'成功' if ok else '失败'}")
            return ok

        def WAIT_MODBUS_HR(addr, target_val, timeout_ms=0, slave_id=None):
            self._check_control()
            self.log_message.emit(f"⏳ WAIT_MODBUS_HR(HR{addr} == {target_val}) [{plc.config['mode']}]")
            t0 = time.perf_counter()
            while True:
                self._check_control()
                vals, is_sim = plc.read_holding(int(addr), 1, slave_id=slave_id)
                if is_sim:
                    self._sleep_interruptible(0.25)
                    return True
                if vals and vals[0] == int(target_val):
                    return True
                if timeout_ms > 0 and (time.perf_counter() - t0) * 1000.0 >= timeout_ms:
                    self.log_message.emit(f"⚠ WAIT_MODBUS_HR(HR{addr}) 超时")
                    return False
                self._sleep_interruptible(0.05)

        def WAIT_MODBUS_COIL(addr, target_state, timeout_ms=0, slave_id=None):
            self._check_control()
            want = 1 if target_state else 0
            self.log_message.emit(f"⏳ WAIT_MODBUS_COIL(Coil{addr} == {want}) [{plc.config['mode']}]")
            t0 = time.perf_counter()
            while True:
                self._check_control()
                val, is_sim = plc.read_coil(int(addr), slave_id=slave_id)
                if is_sim:
                    self._sleep_interruptible(0.25)
                    return True
                if val == want:
                    return True
                if timeout_ms > 0 and (time.perf_counter() - t0) * 1000.0 >= timeout_ms:
                    self.log_message.emit(f"⚠ WAIT_MODBUS_COIL(Coil{addr}) 超时")
                    return False
                self._sleep_interruptible(0.05)

        # ---- Arduino 底层执行指令 ----
        def pinMode(pin, mode):
            self._check_control(); b.pinMode(pin, mode)
            self.log_message.emit(f"• {sim_tag} pinMode({pin}, {mode})")

        def digitalWrite(pin, val):
            self._check_control(); b.digitalWrite(pin, val)
            self.log_message.emit(f"• {sim_tag} digitalWrite({pin}, {val})")

        def digitalRead(pin):
            self._check_control(); v = b.digitalRead(pin)
            self.log_message.emit(f"• {sim_tag} digitalRead({pin}) -> {v}"); return v

        def analogWrite(pin, val):
            self._check_control(); b.analogWrite(pin, val)
            self.log_message.emit(f"• {sim_tag} analogWrite({pin}, {val})")

        def analogRead(pin):
            self._check_control(); v = b.analogRead(pin)
            self.log_message.emit(f"• {sim_tag} analogRead({pin}) -> {v}"); return v

        def pulseIn(pin, state, timeout_us=30000):
            self._check_control(); v = b.pulseIn(pin, state, timeout_us)
            self.log_message.emit(f"• {sim_tag} pulseIn({pin}, {state}) -> {v}us"); return v

        def servoWriteUs(ch, us):
            self._check_control(); b.servoWriteUs(ch, us)
            self.log_message.emit(f"• {sim_tag} servoWriteUs(CH{ch}, {us}us)")

        def i2cWrite(addr, reg, data):
            self._check_control(); st = b.i2cWrite(addr, reg, data)
            self.log_message.emit(f"• {sim_tag} i2cWrite(0x{addr:02X}, 0x{reg:02X}) -> {st}"); return st

        def i2cRead(addr, reg, length=1):
            self._check_control(); res = b.i2cRead(addr, reg, length)
            self.log_message.emit(f"• {sim_tag} i2cRead(0x{addr:02X}, 0x{reg:02X}) -> {res}"); return res

        def spiTransfer(cs_pin, data):
            self._check_control(); res = b.spiTransfer(cs_pin, data)
            self.log_message.emit(f"• {sim_tag} spiTransfer(CS={cs_pin}) -> {res}"); return res

        def tone(pin, freq, dur=0):
            self._check_control(); b.tone(pin, freq, dur)
            self.log_message.emit(f"• {sim_tag} tone(D{pin}, {freq}Hz, {dur}ms)")

        def noTone(pin):
            self._check_control(); b.noTone(pin)
            self.log_message.emit(f"• {sim_tag} noTone(D{pin})")

        def eepromWrite(addr, val):
            self._check_control(); b.eepromWrite(addr, val)
            self.log_message.emit(f"• {sim_tag} eepromWrite({addr}, {val})")

        def eepromRead(addr):
            self._check_control(); v = b.eepromRead(addr)
            self.log_message.emit(f"• {sim_tag} eepromRead({addr}) -> {v}"); return v

        def delay(ms):
            self._sleep_interruptible(max(0.0, ms / 1000.0))

        def delayMicroseconds(us):
            self._sleep_interruptible(max(0.0, us / 1_000_000.0))

        def millis():
            return int((time.perf_counter() - self._start_time) * 1000.0)

        def micros():
            return int((time.perf_counter() - self._start_time) * 1_000_000.0)

        def arduino_map(x, in_min, in_max, out_min, out_max):
            return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min

        def constrain(x, a, b_val):
            return max(a, min(b_val, x))

        def arduino_random(a, b_val=None):
            return random.randint(0, int(a) - 1) if b_val is None else random.randint(int(a), int(b_val) - 1)

        def PRINT(*args):
            self.log_message.emit("📝 " + " ".join(str(a) for a in args))


        # ---- 直接读写 R3/ESP32 控制板自身的 Modbus 寄存器与线圈 ----
        def R3_READ_HR(addr, count=1):
            self._check_control()
            vals = [0] * int(count) if not b.connected else b.mb_read_hr(int(addr), int(count))
            self.log_message.emit(f"• {sim_tag} R3_READ_HR(HR{addr}, cnt={count}) -> {vals}")
            return vals

        def R3_WRITE_HR(addr, val):
            self._check_control()
            ok = True if not b.connected else b.mb_write_hr(int(addr), int(val))
            self.log_message.emit(f"• {sim_tag} R3_WRITE_HR(HR{addr} = {val}) -> {'成功' if ok else '失败'}")
            return ok

        def R3_READ_COIL(addr):
            self._check_control()
            v = 0 if not b.connected else b.mb_read_coil(int(addr))
            self.log_message.emit(f"• {sim_tag} R3_READ_COIL(Coil{addr}) -> {v}")
            return v

        def R3_WRITE_COIL(addr, state):
            self._check_control()
            ok = True if not b.connected else b.mb_write_coil(int(addr), bool(state))
            self.log_message.emit(f"• {sim_tag} R3_WRITE_COIL(Coil{addr} = {int(bool(state))}) -> {'成功' if ok else '失败'}")
            return ok


        def SET_TCP(x=0.0, y=0.0, z=65.0, rx=0.0, ry=0.0, rz=180.0):
            self._check_control()
            self.kin.set_tcp([x, y, z], [rx, ry, rz])
            self.log_message.emit(f"• {sim_tag} SET_TCP(XYZ=({x:.1f},{y:.1f},{z:.1f})mm, RPY=({rx:.0f},{ry:.0f},{rz:.0f})°)")
            self.pose_updated.emit(self.q_curr.copy(), self.gripper_pct)

        env = {
            "MOVJ": MOVJ, "MOVL": MOVL, "MOVL_POSE": MOVL_POSE,
            "GRIPPER": GRIPPER, "HOME": HOME, "WAIT_DI": WAIT_DI, "PRINT": PRINT,
            "MODBUS_READ_HR": MODBUS_READ_HR, "MODBUS_WRITE_HR": MODBUS_WRITE_HR,
            "MODBUS_WRITE_MULTI_HR": MODBUS_WRITE_MULTI_HR,
            "MODBUS_READ_COIL": MODBUS_READ_COIL, "MODBUS_WRITE_COIL": MODBUS_WRITE_COIL,
            "WAIT_MODBUS_HR": WAIT_MODBUS_HR, "WAIT_MODBUS_COIL": WAIT_MODBUS_COIL,
            "R3_READ_HR": R3_READ_HR, "R3_WRITE_HR": R3_WRITE_HR, "R3_READ_COIL": R3_READ_COIL, "R3_WRITE_COIL": R3_WRITE_COIL, "SET_TCP": SET_TCP,
            "HIGH": 1, "LOW": 0, "INPUT": 0, "OUTPUT": 1, "INPUT_PULLUP": 2,
            "A0": 14, "A1": 15, "A2": 16, "A3": 17, "A4": 18, "A5": 19,
            "LSBFIRST": 0, "MSBFIRST": 1,
            "PI": math.pi, "HALF_PI": math.pi / 2, "TWO_PI": math.pi * 2,
            "DEG_TO_RAD": math.pi / 180.0, "RAD_TO_DEG": 180.0 / math.pi,
            "pinMode": pinMode, "digitalWrite": digitalWrite, "digitalRead": digitalRead,
            "analogWrite": analogWrite, "analogRead": analogRead, "pulseIn": pulseIn,
            "servoWriteUs": servoWriteUs, "i2cWrite": i2cWrite, "i2cRead": i2cRead,
            "spiTransfer": spiTransfer, "tone": tone, "noTone": noTone,
            "eepromWrite": eepromWrite, "eepromRead": eepromRead,
            "delay": delay, "delayMicroseconds": delayMicroseconds,
            "millis": millis, "micros": micros,
            "map": arduino_map, "constrain": constrain,
            "abs": abs, "min": min, "max": max, "pow": pow, "sq": lambda x: x * x,
            "sqrt": math.sqrt, "sin": math.sin, "cos": math.cos, "tan": math.tan,
            "radians": math.radians, "degrees": math.degrees,
            "bitRead": lambda x, n: (int(x) >> int(n)) & 1,
            "bitSet": lambda x, n: int(x) | (1 << int(n)),
            "bitClear": lambda x, n: int(x) & ~(1 << int(n)),
            "bitWrite": lambda x, n, v: (int(x) | (1 << int(n))) if v else (int(x) & ~(1 << int(n))),
            "lowByte": lambda x: int(x) & 0xFF, "highByte": lambda x: (int(x) >> 8) & 0xFF,
            "random": arduino_random, "randomSeed": random.seed,
            "math": math, "np": np,
        }
        env.update(SPEED_PRESETS)
        return env

    def run(self):
        self._start_time = time.perf_counter()
        env = self._build_sandbox()

        def _tracer(frame, event, arg):
            self._check_control()
            if frame.f_code.co_filename == "<robot_program>":
                if event == "line":
                    self.line_changed.emit(frame.f_lineno + self.line_offset)
                return _tracer
            return None

        try:
            compiled = compile(self.code_text, "<robot_program>", "exec")
            cycle = 0
            while True:
                cycle += 1
                self.log_message.emit(f"=== 开始执行机器人程序 (第 {cycle} 轮) ===")
                sys.settrace(_tracer)
                try:
                    exec(compiled, env, env)
                finally:
                    sys.settrace(None)
                if not self.loop or self._stop_event.is_set():
                    break
            self.finished_signal.emit("程序运行完成")
        except ProgramAbortedError:
            self.finished_signal.emit("程序已中止")
        except Exception as e:
            self.log_message.emit(f"❌ 程序语法或运行错误: {e}")
            self.finished_signal.emit(f"运行出错: {e}")


# =====================================================================
# 7. ABB OmniCore 浅色风格 3D 数字孪生视口
# =====================================================================
class RobotCanvas3D(FigureCanvasQTAgg):
    def __init__(self, parent=None):
        self.fig = Figure(figsize=(6, 4.4), dpi=100, facecolor="#F7F9FC")
        self.ax = self.fig.add_subplot(111, projection="3d", facecolor="#F7F9FC")
        super().__init__(self.fig)
        self.setParent(parent)
        self.fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        self.elev, self.azim = 24, -50

    def update_scene(self, frames, active_frame, T_user, waypoints_xyz, gripper_pct=50):
        self.elev = self.ax.elev if self.ax.elev is not None else self.elev
        self.azim = self.ax.azim if self.ax.azim is not None else self.azim
        self.ax.cla()
        self.ax.set_facecolor("#F7F9FC")

        for axis in (self.ax.xaxis, self.ax.yaxis, self.ax.zaxis):
            axis.set_pane_color((0.95, 0.96, 0.98, 1.0))

        self._draw_axes(np.eye(4), length=55, alpha=0.75, lw=1.6)
        if active_frame == "User":
            self._draw_axes(T_user, length=65, alpha=0.95, lw=2.4)

        pts = np.array([f[:3, 3] for f in frames])
        self.ax.plot(pts[:-1, 0], pts[:-1, 1], pts[:-1, 2], color="#FF6A00", linewidth=5.5, solid_capstyle="round")
        self.ax.plot(pts[-2:, 0], pts[-2:, 1], pts[-2:, 2], color="#4B5563", linewidth=4.0, solid_capstyle="round")
        self.ax.scatter(pts[:-1, 0], pts[:-1, 1], pts[:-1, 2], color="#1F2937", s=56, depthshade=False)

        self._draw_gripper(frames[-1], gripper_pct)
        self._draw_axes(frames[-1], length=(62 if active_frame == "Tool" else 38), alpha=1.0, lw=2.0)

        if len(waypoints_xyz) > 0:
            w = np.array(waypoints_xyz)
            self.ax.plot(w[:, 0], w[:, 1], w[:, 2], "--", color="#059669", linewidth=1.8)
            self.ax.scatter(w[:, 0], w[:, 1], w[:, 2], color="#059669", s=28)

        lim = 260
        self.ax.set_xlim(-lim, lim)
        self.ax.set_ylim(-lim, lim)
        self.ax.set_zlim(0, 360)
        self.ax.set_xlabel("X (mm)", color="#4B5563", fontsize=8)
        self.ax.set_ylabel("Y (mm)", color="#4B5563", fontsize=8)
        self.ax.set_zlabel("Z (mm)", color="#4B5563", fontsize=8)
        self.ax.tick_params(colors="#6B7280", labelsize=7)
        self.ax.view_init(elev=self.elev, azim=self.azim)
        self.draw_idle()

    def _draw_gripper(self, T_ee, gripper_pct):
        tip = T_ee[:3, 3]
        y_dir = T_ee[:3, 1]
        z_dir = T_ee[:3, 2]
        palm = tip - z_dir * 26.0
        half_gap = 6.0 + (float(np.clip(gripper_pct, 0, 100)) / 100.0) * 20.0

        p_left_base  = palm + y_dir * half_gap
        p_right_base = palm - y_dir * half_gap
        p_left_tip   = tip  + y_dir * half_gap
        p_right_tip  = tip  - y_dir * half_gap

        self.ax.plot([p_left_base[0], p_right_base[0]], [p_left_base[1], p_right_base[1]], [p_left_base[2], p_right_base[2]],
                     color="#111827", linewidth=3.2)
        self.ax.plot([p_left_base[0], p_left_tip[0]], [p_left_base[1], p_left_tip[1]], [p_left_base[2], p_left_tip[2]],
                     color="#E60012", linewidth=3.2)
        self.ax.plot([p_right_base[0], p_right_tip[0]], [p_right_base[1], p_right_tip[1]], [p_right_base[2], p_right_tip[2]],
                     color="#E60012", linewidth=3.2)

    def _draw_axes(self, T, length=50, alpha=1.0, lw=2.0):
        o = T[:3, 3]
        for idx, col in enumerate(["#E60012", "#16A34A", "#0066CC"]):
            end = o + T[:3, idx] * length
            self.ax.plot([o[0], end[0]], [o[1], end[1]], [o[2], end[2]], color=col, linewidth=lw, alpha=alpha)


# =====================================================================
# 7B. ABB OmniCore 风格工具坐标系 (TCP) 标定窗口（支持四点法 + 轴向模板 + 实时预览）
# =====================================================================
class TcpCalibrationDialog(QDialog):
    def __init__(self, parent_win):
        super().__init__(parent_win)
        self.parent_win = parent_win
        self.setWindowTitle("工具坐标系 (TCP) 与关节软限位（防撞保护）标定")
        self.setMinimumWidth(520)
        self.setWindowFlags(self.windowFlags() | Qt.WindowStaysOnTopHint)
        self.recorded_poses = [None, None, None, None]
        self._syncing = False

        lay = QVBoxLayout(self)
        lay.setSpacing(10)

        tip = QLabel(
            "本窗口支持边开着边操作主界面点动或【电位器手轮】。\n"
            "• 直接修改偏移/轴向/J4零位会实时刷新 3D 视口中的三色工具坐标箭头（红X / 绿Y / 蓝Z）。\n"
            "• 若不知实际尺寸，可切到下方【四点法自动标定】，用夹爪尖端从 4 个俯仰角度触碰同一尖点自动求解。"
        )
        tip.setWordWrap(True)
        tip.setStyleSheet("background:#F0F6FC; color:#1E3A5F; border:1px solid #BFDBFE; border-radius:6px; padding:8px; font-size:12px;")
        lay.addWidget(tip)

        grp_param = QGroupBox("1. 工具 TCP 偏置、三轴方向与 J4 机械零位（相对 J4 腕轴中心）")
        gl = QGridLayout(grp_param)
        gl.setSpacing(6)

        gl.addWidget(QLabel("工具名称:"), 0, 0)
        self.ed_name = QLineEdit()
        gl.addWidget(self.ed_name, 0, 1, 1, 2)

        gl.addWidget(QLabel("轴向模板:"), 0, 3)
        self.combo_preset = QComboBox()
        for label, _ in TCP_ORIENT_PRESETS:
            self.combo_preset.addItem(label)
        self.combo_preset.currentIndexChanged.connect(self._on_preset_changed)
        gl.addWidget(self.combo_preset, 0, 4, 1, 2)

        gl.addWidget(QLabel("TCP X (mm):"), 1, 0)
        self.sp_tx = self._make_spin(-200.0, 200.0, 0.5)
        gl.addWidget(self.sp_tx, 1, 1)

        gl.addWidget(QLabel("TCP Y (mm):"), 1, 2)
        self.sp_ty = self._make_spin(-200.0, 200.0, 0.5)
        gl.addWidget(self.sp_ty, 1, 3)

        gl.addWidget(QLabel("TCP Z (mm):"), 1, 4)
        self.sp_tz = self._make_spin(-200.0, 250.0, 0.5)
        gl.addWidget(self.sp_tz, 1, 5)

        gl.addWidget(QLabel("姿态 Rx (°):"), 2, 0)
        self.sp_rx = self._make_spin(-180.0, 180.0, 5.0)
        gl.addWidget(self.sp_rx, 2, 1)

        gl.addWidget(QLabel("姿态 Ry (°):"), 2, 2)
        self.sp_ry = self._make_spin(-180.0, 180.0, 5.0)
        gl.addWidget(self.sp_ry, 2, 3)

        gl.addWidget(QLabel("姿态 Rz (°):"), 2, 4)
        self.sp_rz = self._make_spin(-180.0, 180.0, 5.0)
        gl.addWidget(self.sp_rz, 2, 5)

        gl.addWidget(QLabel("J4 零位角 (°):"), 3, 0)
        self.sp_j4z = self._make_spin(-180.0, 180.0, 1.0)
        self.sp_j4z.setToolTip("软件回零时 J4 腕部相对小臂的默认角度：90°=垂直朝下，0°=与小臂顺直朝前")
        gl.addWidget(self.sp_j4z, 3, 1)

        b_j4_0 = QPushButton("设为 0° (顺直+防撞限位)")
        b_j4_0.clicked.connect(lambda: self._set_j4_zero_and_safe_limits(0.0))
        gl.addWidget(b_j4_0, 3, 2, 1, 2)

        b_j4_90 = QPushButton("设为 90° (朝下+防撞限位)")
        b_j4_90.clicked.connect(lambda: self._set_j4_zero_and_safe_limits(90.0))
        gl.addWidget(b_j4_90, 3, 4, 1, 2)

        lay.addWidget(grp_param)

        grp_4pt = QGroupBox("2. 四点法自动标定 TCP（用夹爪尖端以 4 种不同俯仰角触碰桌面同一固定点）")
        v4 = QVBoxLayout(grp_4pt)
        v4.setSpacing(5)

        self.pt_labels = []
        for idx in range(4):
            row = QHBoxLayout()
            b_rec = QPushButton(f"📍 记录标定点 P{idx + 1}")
            b_rec.setFixedWidth(132)
            b_rec.clicked.connect(lambda _=False, i=idx: self._record_point(i))
            lbl = QLabel("未记录")
            lbl.setStyleSheet("font-family: Consolas; font-size: 11px; color: #64748B;")
            b_clr = QPushButton("清除")
            b_clr.setFixedWidth(52)
            b_clr.clicked.connect(lambda _=False, i=idx: self._clear_point(i))
            row.addWidget(b_rec)
            row.addWidget(lbl, 1)
            row.addWidget(b_clr)
            v4.addLayout(row)
            self.pt_labels.append(lbl)

        calc_bar = QHBoxLayout()
        self.chk_lock_y = QCheckBox("锁定侧向偏置 Y = 0（4轴对称夹爪推荐）")
        self.chk_lock_y.setChecked(True)
        calc_bar.addWidget(self.chk_lock_y)
        calc_bar.addStretch()
        b_calc = QPushButton("⚡ 四点法计算 TCP")
        b_calc.setStyleSheet("background:#0066CC; color:#FFFFFF; font-weight:700; padding:6px 14px;")
        b_calc.clicked.connect(self._solve_4pt)
        calc_bar.addWidget(b_calc)
        v4.addLayout(calc_bar)

        self.lbl_4pt_result = QLabel("标定结果：请至少记录 3 个不同俯仰姿态的标定点（推荐 4 个）。")
        self.lbl_4pt_result.setWordWrap(True)
        self.lbl_4pt_result.setStyleSheet("font-family: Consolas; font-size: 12px; color:#334155; background:#F8FAFC; padding:6px 8px; border:1px solid #E2E8F0; border-radius:4px;")
        v4.addWidget(self.lbl_4pt_result)
        lay.addWidget(grp_4pt)

        # ---- 区块 3：J1~J4 关节软限位（防撞小臂与结构干涉） ----
        grp_lim = QGroupBox("3. J1~J4 关节软限位（防碰撞小臂/底座保护，修改实时生效）")
        lg = QGridLayout(grp_lim)
        lg.setSpacing(5)
        self.lim_spins = []
        axis_names = ["J1 底座", "J2 大臂", "J3 小臂", "J4 腕俯仰"]
        for i, aname in enumerate(axis_names):
            r = i // 2
            c = (i % 2) * 3
            lg.addWidget(QLabel(f"{aname}:"), r, c)
            sp_lo = self._make_spin(-360.0 if i == 0 else -135.0, 360.0 if i == 0 else 135.0, 1.0)
            sp_hi = self._make_spin(-360.0 if i == 0 else -135.0, 360.0 if i == 0 else 135.0, 1.0)
            sp_lo.setPrefix("下 "); sp_lo.setSuffix("°")
            sp_hi.setPrefix("上 "); sp_hi.setSuffix("°")
            lg.addWidget(sp_lo, r, c + 1)
            lg.addWidget(sp_hi, r, c + 2)
            self.lim_spins.append((sp_lo, sp_hi))

        j4_tool_bar = QHBoxLayout()
        b_auto_j4 = QPushButton("🛡 按J4零位自动算防撞限位 (±95°)")
        b_auto_j4.setToolTip("确保 J4 相对小臂弯曲不超过 ±95°，避免夹爪/腕座撞击小臂外壳")
        b_auto_j4.clicked.connect(self._auto_compute_j4_safe_limits)
        b_set_j4_lo = QPushButton("以当前J4设为下限")
        b_set_j4_lo.clicked.connect(lambda: self._capture_curr_j4_limit(is_upper=False))
        b_set_j3_hi = QPushButton("以当前J3设为上限")
        b_set_j3_hi.clicked.connect(lambda: self._capture_curr_axis_limit(2, is_upper=True))
        b_set_j4_hi = QPushButton("以当前J4设为上限")
        b_set_j4_hi.clicked.connect(lambda: self._capture_curr_axis_limit(3, is_upper=True))
        j4_tool_bar.addWidget(b_auto_j4)
        j4_tool_bar.addWidget(b_set_j3_hi)
        j4_tool_bar.addWidget(b_set_j4_lo)
        j4_tool_bar.addWidget(b_set_j4_hi)
        lg.addLayout(j4_tool_bar, 2, 0, 1, 6)
        lay.addWidget(grp_lim)

        bot = QHBoxLayout()
        b_reset = QPushButton("恢复默认")
        b_reset.clicked.connect(self._reset_defaults)
        bot.addWidget(b_reset)
        bot.addStretch()
        b_save = QPushButton("💾 保存到配置并应用")
        b_save.setStyleSheet("background:#059669; color:#FFFFFF; font-weight:700; padding:7px 16px;")
        b_save.clicked.connect(self._save_and_apply)
        bot.addWidget(b_save)
        b_close = QPushButton("关闭")
        b_close.clicked.connect(self.close)
        bot.addWidget(b_close)
        lay.addLayout(bot)

        self.load_from_kin()

    def _make_spin(self, lo, hi, step):
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setDecimals(2)
        sp.setSingleStep(step)
        sp.valueChanged.connect(self._on_param_live_changed)
        return sp

    def load_from_kin(self):
        self._syncing = True
        k = self.parent_win.kin
        self.ed_name.setText(k.tcp_name)
        self.sp_tx.setValue(float(k.tcp_xyz[0]))
        self.sp_ty.setValue(float(k.tcp_xyz[1]))
        self.sp_tz.setValue(float(k.tcp_xyz[2]))
        self.sp_rx.setValue(float(k.tcp_rpy_deg[0]))
        self.sp_ry.setValue(float(k.tcp_rpy_deg[1]))
        self.sp_rz.setValue(float(k.tcp_rpy_deg[2]))
        self.sp_j4z.setValue(float(k.zero_pose_deg[3]))
        for i, (sp_lo, sp_hi) in enumerate(self.lim_spins):
            sp_lo.setValue(float(JOINT_LIMITS[i, 0]))
            sp_hi.setValue(float(JOINT_LIMITS[i, 1]))
        self._match_preset_dropdown()
        self._syncing = False

    def _match_preset_dropdown(self):
        cur = np.array([self.sp_rx.value(), self.sp_ry.value(), self.sp_rz.value()], float)
        matched = len(TCP_ORIENT_PRESETS) - 1
        for i, (_, vals) in enumerate(TCP_ORIENT_PRESETS):
            if vals is not None and np.allclose(cur, vals, atol=0.1):
                matched = i
                break
        self.combo_preset.blockSignals(True)
        self.combo_preset.setCurrentIndex(matched)
        self.combo_preset.blockSignals(False)

    def _on_preset_changed(self, idx: int):
        if self._syncing:
            return
        vals = TCP_ORIENT_PRESETS[idx][1]
        if vals is not None:
            self._syncing = True
            self.sp_rx.setValue(vals[0])
            self.sp_ry.setValue(vals[1])
            self.sp_rz.setValue(vals[2])
            self._syncing = False
            self._apply_live_to_kin()

    def _on_param_live_changed(self):
        if self._syncing:
            return
        self._match_preset_dropdown()
        self._apply_live_to_kin()

    def _set_j4_zero_and_safe_limits(self, j4_zero_deg: float):
        lo, hi = compute_safe_j4_limits(j4_zero_deg, max_rel_bend_deg=95.0)
        self._syncing = True
        self.sp_j4z.setValue(float(j4_zero_deg))
        self.lim_spins[3][0].setValue(lo)
        self.lim_spins[3][1].setValue(hi)
        self._syncing = False
        self._apply_live_to_kin()
        self.parent_win._append_log(f"🛡 已将 J4 零位设为 {j4_zero_deg:.0f}°，自动更新防撞软限位为 [{lo:.1f}°, {hi:.1f}°]")

    def _auto_compute_j4_safe_limits(self):
        self._set_j4_zero_and_safe_limits(self.sp_j4z.value())

    def _capture_curr_axis_limit(self, axis_idx: int, is_upper: bool):
        val = round(float(self.parent_win.q_curr[axis_idx]), 1)
        self._syncing = True
        if is_upper:
            self.lim_spins[axis_idx][1].setValue(val)
        else:
            self.lim_spins[axis_idx][0].setValue(val)
        self._syncing = False
        self._apply_live_to_kin()
        tag = "上限" if is_upper else "下限"
        self.parent_win._append_log(f"🛡 已将当前 J{axis_idx + 1} 角度 ({val:.1f}°) 设为 J{axis_idx + 1} 软限位{tag}")

    def _capture_curr_j4_limit(self, is_upper: bool):
        self._capture_curr_axis_limit(3, is_upper=is_upper)

    def _apply_live_to_kin(self):
        for i, (sp_lo, sp_hi) in enumerate(self.lim_spins):
            lo, hi = float(sp_lo.value()), float(sp_hi.value())
            if lo < hi:
                JOINT_LIMITS[i, 0] = lo
                JOINT_LIMITS[i, 1] = hi
        self.parent_win.q_curr = np.clip(self.parent_win.q_curr, JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
        self.parent_win.kin.set_tcp(
            [self.sp_tx.value(), self.sp_ty.value(), self.sp_tz.value()],
            [self.sp_rx.value(), self.sp_ry.value(), self.sp_rz.value()],
            j4_zero_deg=self.sp_j4z.value(),
            name=self.ed_name.text().strip() or "tool_gripper",
        )
        self.parent_win._sync_to_hardware()
        self.parent_win._update_all_displays()

    def _record_point(self, idx: int):
        q = self.parent_win.q_curr.copy()
        pv = self.parent_win.kin.pose_vector(q)
        self.recorded_poses[idx] = q
        self.pt_labels[idx].setText(
            f"J=[{q[0]:5.1f}, {q[1]:5.1f}, {q[2]:5.1f}, {q[3]:5.1f}]° | Pitch={pv[3]:5.1f}°"
        )
        self.pt_labels[idx].setStyleSheet("font-family: Consolas; font-size: 11px; color: #065F46; font-weight: 600;")

    def _clear_point(self, idx: int):
        self.recorded_poses[idx] = None
        self.pt_labels[idx].setText("未记录")
        self.pt_labels[idx].setStyleSheet("font-family: Consolas; font-size: 11px; color: #64748B;")

    def _solve_4pt(self):
        valid = [q for q in self.recorded_poses if q is not None]
        ok, tcp, stats, msg = self.parent_win.kin.calibrate_tcp_from_poses(
            valid, lock_y_zero=self.chk_lock_y.isChecked()
        )
        if not ok:
            self.lbl_4pt_result.setText(f"❌ 标定失败：{msg}")
            self.lbl_4pt_result.setStyleSheet("font-family: Consolas; font-size: 12px; color:#B91C1C; background:#FEF2F2; padding:6px 8px; border:1px solid #FECACA; border-radius:4px;")
            return

        self._syncing = True
        self.sp_tx.setValue(float(tcp[0]))
        self.sp_ty.setValue(float(tcp[1]))
        self.sp_tz.setValue(float(tcp[2]))
        self._syncing = False
        self._apply_live_to_kin()

        rms, mx = stats["rms_mm"], stats["max_mm"]
        grade = "✅ 精度优良" if rms <= 2.0 else ("⚠ 误差中等（建议微调后复测）" if rms <= 5.0 else "⚠ 误差偏大（请检查舵机回差或重新对点）")
        self.lbl_4pt_result.setText(
            f"{grade}\n"
            f"解算 TCP = (X:{tcp[0]:.2f}, Y:{tcp[1]:.2f}, Z:{tcp[2]:.2f}) mm | "
            f"平均残差 RMS = {rms:.2f} mm, 最大误差 = {mx:.2f} mm\n"
            f"参考固定尖点估算坐标: ({stats['p_ref'][0]:.1f}, {stats['p_ref'][1]:.1f}, {stats['p_ref'][2]:.1f}) mm"
        )
        self.lbl_4pt_result.setStyleSheet("font-family: Consolas; font-size: 12px; color:#065F46; background:#ECFDF5; padding:6px 8px; border:1px solid #A7F3D0; border-radius:4px;")
        self.parent_win._append_log(f"🎯 四点法 TCP 标定完成: XYZ=({tcp[0]:.2f}, {tcp[1]:.2f}, {tcp[2]:.2f})mm, RMS={rms:.2f}mm")

    def _reset_defaults(self):
        self._syncing = True
        self.ed_name.setText("tool_gripper")
        self.sp_tx.setValue(0.0); self.sp_ty.setValue(0.0); self.sp_tz.setValue(65.0)
        self.sp_rx.setValue(0.0); self.sp_ry.setValue(0.0); self.sp_rz.setValue(180.0)
        self.sp_j4z.setValue(90.0)
        for i, (sp_lo, sp_hi) in enumerate(self.lim_spins):
            sp_lo.setValue(float(DEFAULT_JOINT_LIMITS[i, 0]))
            sp_hi.setValue(float(DEFAULT_JOINT_LIMITS[i, 1]))
        self._match_preset_dropdown()
        self._syncing = False
        self._apply_live_to_kin()

    def _save_and_apply(self):
        self._apply_live_to_kin()
        ok, path_or_err = self.parent_win._save_tcp_config()
        if ok:
            QMessageBox.information(self, "TCP 已保存", f"工具坐标系 [{self.parent_win.kin.tcp_name}] 已应用并保存至：\n{path_or_err}")
        else:
            QMessageBox.warning(self, "保存提示", f"TCP 参数已生效，但写入配置文件失败：{path_or_err}")


# =====================================================================
# 8. ABB OmniCore FlexPendant 风格主窗口（支持外置 5 路电位器同步控制与 3D 孪生）
# =====================================================================

class HardwareCalibDialog(QDialog):
    """板卡硬件通道、方向、机械零位与电位器映射在线校准窗口（直写 Arduino EEPROM）"""

    def __init__(self, parent_win):
        super().__init__(parent_win)
        self.parent_win = parent_win
        self.setWindowTitle("⚙ 舵机通道、方向与电位器硬件校准 (同步 Arduino EEPROM)")
        self.setMinimumWidth(680)

        lay = QVBoxLayout(self)
        lay.setSpacing(8)

        tip = QLabel(
            "• 实测默认接线：J1底座=CH15、J2大臂=CH14、J3小臂=CH13、J4腕俯仰=CH12、夹爪=CH11 (脉宽 650~2350us, 夹爪 180闭/90开)。\n"
            "• 修改后点击【💾 写入板卡 EEPROM】立即生效且断电不丢失；可把机械臂手拖到与 3D 零位一致后点【📍 设当前姿态为机械零位】。"
        )
        tip.setWordWrap(True)
        tip.setStyleSheet("background:#F0F6FC; color:#1E3A5F; border:1px solid #BFDBFE; border-radius:6px; padding:8px;")
        lay.addWidget(tip)

        grp1 = QGroupBox("1. PCA9685 舵机通道 (CH0~15)、转动方向与机械零位角 (0~270°)")
        g1 = QGridLayout(grp1)
        g1.addWidget(QLabel("关节轴"), 0, 0)
        g1.addWidget(QLabel("PCA9685 通道"), 0, 1)
        g1.addWidget(QLabel("转动方向"), 0, 2)
        g1.addWidget(QLabel("机械零位角 (°)"), 0, 3)
        g1.addWidget(QLabel("单通道测试"), 0, 4)

        self.ch_spins = []
        self.dir_combos = []
        self.init_spins = []
        names = ["J1 底座 (base)", "J2 大臂 (shoulder)", "J3 小臂 (elbow)", "J4 腕俯仰 (wrist)", "夹爪 (hand)"]
        def_chs = [15, 14, 13, 12, 11]
        def_inits = [135.0, 135.0, 135.0, 135.0, 100.0]

        for i, name in enumerate(names):
            g1.addWidget(QLabel(name), i + 1, 0)
            sp_ch = QSpinBox(); sp_ch.setRange(0, 15); sp_ch.setValue(def_chs[i]); sp_ch.setPrefix("CH")
            g1.addWidget(sp_ch, i + 1, 1)
            self.ch_spins.append(sp_ch)

            cb_dir = QComboBox(); cb_dir.addItems(["正向 (+1)", "反向 (-1)"])
            g1.addWidget(cb_dir, i + 1, 2)
            self.dir_combos.append(cb_dir)

            sp_init = QDoubleSpinBox(); sp_init.setRange(0.0, SERVO_MAX_ANGLE); sp_init.setDecimals(1); sp_init.setSingleStep(2.0); sp_init.setValue(def_inits[i]); sp_init.setSuffix("°")
            g1.addWidget(sp_init, i + 1, 3)
            self.init_spins.append(sp_init)

            b_test = QPushButton("测试轻摆" if i < 4 else "测试抓放")
            b_test.clicked.connect(lambda _=False, idx=i: self._test_channel(idx))
            g1.addWidget(b_test, i + 1, 4)

        lay.addWidget(grp1)

        grp2 = QGroupBox("2. 外置电位器 (A0~A3) 对应关节与无感拖拽设置 (Uno R3 夹爪由 D13 按钮控制)")
        g2 = QGridLayout(grp2)
        self.pot_combos = []
        for p_idx in range(4):
            g2.addWidget(QLabel(f"模拟口 A{p_idx} →"), 0, p_idx * 2)
            cb = QComboBox()
            cb.addItems(["J1 底座", "J2 大臂", "J3 小臂", "J4 腕俯仰"])
            cb.setCurrentIndex(p_idx)
            g2.addWidget(cb, 0, p_idx * 2 + 1)
            self.pot_combos.append(cb)

        self.chk_auto_wake = QCheckBox("开启手拧电位器自动唤醒手动拖拽（上位机控制后拧动 A0~A3 超 5° 自动切回手拖并同步 3D）")
        self.chk_auto_wake.setChecked(True)
        g2.addWidget(self.chk_auto_wake, 1, 0, 1, 8)
        lay.addWidget(grp2)

        btn_bar = QHBoxLayout()
        b_read = QPushButton("🔄 从板卡读取")
        b_read.clicked.connect(self.load_from_board)
        b_zero = QPushButton("📍 设当前实物姿态为机械零位")
        b_zero.setToolTip("先把机械臂手拖到与 3D 零位一致的姿势，点击后自动将当前各轴物理角度存为软件 [0,0,0,0] 零位")
        b_zero.clicked.connect(self._set_current_as_zero)
        b_reset = QPushButton("↺ 恢复默认(CH15~11)")
        b_reset.clicked.connect(self._reset_defaults)
        b_save = QPushButton("💾 写入板卡 EEPROM")
        b_save.setStyleSheet("background:#0066CC; color:white; font-weight:bold; padding:6px 14px; border-radius:4px;")
        b_save.clicked.connect(self._save_to_board)
        b_close = QPushButton("关闭")
        b_close.clicked.connect(self.accept)

        for b in [b_read, b_zero, b_reset, b_save, b_close]:
            btn_bar.addWidget(b)
        lay.addLayout(btn_bar)

        self.load_from_board()

    def _apply_dict(self, cfg: dict):
        for i in range(5):
            self.ch_spins[i].setValue(int(cfg["ch"][i]))
            self.dir_combos[i].setCurrentIndex(1 if int(cfg["dir"][i]) < 0 else 0)
            self.init_spins[i].setValue(float(cfg["init"][i]))
        for i in range(4):
            self.pot_combos[i].setCurrentIndex(int(cfg["pot_map"][i]))
        self.chk_auto_wake.setChecked(bool(cfg.get("auto_wake", True)))

    def load_from_board(self):
        b = self.parent_win.board
        if not b.connected:
            return
        if b._is_modbus_transport():
            QMessageBox.information(self, "提示", "在线 EEPROM 校准需使用 USB 串口或 UDP 二进制连接模式。")
            return
        cfg = b.get_servo_config()
        if cfg:
            self._apply_dict(cfg)
            self.parent_win._append_log(f"⚙ 已读取板卡配置: CH={cfg['ch']}, DIR={cfg['dir']}, INIT={[round(x,1) for x in cfg['init']]}")
        else:
            QMessageBox.warning(self, "未响应", "板卡未响应 0x82 配置查询，请确认已烧录 v13.4 固件。")

    def _test_channel(self, idx: int):
        b = self.parent_win.board
        if not b.connected or b._is_modbus_transport():
            QMessageBox.warning(self, "提示", "请先通过 USB 串口或 UDP 连接控制板。")
            return
        ch = self.ch_spins[idx].value()
        if idx == 4:
            b.servoWriteUs(ch, 880)
            QTimer.singleShot(420, lambda: b.servoWriteUs(ch, 440))
            self.parent_win._append_log(f"🔧 已测试夹爪 CH{ch} (闭合→张开)")
        else:
            b.servoWriteUs(ch, 1500)
            QTimer.singleShot(280, lambda: b.servoWriteUs(ch, 1650))
            QTimer.singleShot(650, lambda: b.servoWriteUs(ch, 1500))
            self.parent_win._append_log(f"🔧 已测试通道 CH{ch} (1500us→1650us→1500us)")

    def _set_current_as_zero(self):
        b = self.parent_win.board
        if not b.connected or b._is_modbus_transport():
            QMessageBox.warning(self, "提示", "请先通过 USB 串口或 UDP 连接控制板。")
            return
        cfg = b.set_current_pose_as_zero()
        if cfg:
            self._apply_dict(cfg)
            self.parent_win.q_curr = HOME_JOINTS.copy()
            self.parent_win._update_all_displays()
            self.parent_win._append_log(f"📍 已将当前物理姿态设为机械零位并存 EEPROM: INIT={[round(x,1) for x in cfg['init'][:4]]}")
            QMessageBox.information(self, "标定成功", "已将当前物理姿态保存为软件 [0, 0, 0, 0] 零位！")
        else:
            QMessageBox.warning(self, "失败", "未收到板卡应答，请确认已烧录 v13.4 固件。")

    def _reset_defaults(self):
        b = self.parent_win.board
        if b.connected and not b._is_modbus_transport():
            if b.reset_servo_config():
                self.load_from_board()
                self.parent_win._append_log("↺ 已恢复实测默认配置 (CH15~11) 并写入板卡 EEPROM")
                return
        self._apply_dict({"ch": [15, 14, 13, 12, 11], "dir": [1, 1, 1, 1, 1], "init": [135.0, 135.0, 135.0, 135.0, 100.0], "pot_map": [0, 1, 2, 3], "auto_wake": True})

    def _save_to_board(self):
        b = self.parent_win.board
        if not b.connected or b._is_modbus_transport():
            QMessageBox.warning(self, "提示", "请先通过 USB 串口或 UDP 连接控制板再写入 EEPROM。")
            return
        cfg = {
            "ch": [s.value() for s in self.ch_spins],
            "dir": [-1 if c.currentIndex() == 1 else 1 for c in self.dir_combos],
            "init": [s.value() for s in self.init_spins],
            "pot_map": [c.currentIndex() for c in self.pot_combos],
            "auto_wake": self.chk_auto_wake.isChecked(),
        }
        if b.set_servo_config(cfg):
            self.parent_win._append_log(f"💾 已写入板卡 EEPROM: CH={cfg['ch']}, DIR={cfg['dir']}, POTMAP={cfg['pot_map']}, AutoWake={cfg['auto_wake']}")
            QMessageBox.information(self, "保存成功", "硬件通道、方向与零位配置已写入 Arduino EEPROM 并立即生效！")
        else:
            QMessageBox.warning(self, "写入失败", "控制板未应答 0x83 指令，请确认已烧录 v13.4 固件。")


class TeachPendantWindow(QMainWindow):
    pot_telemetry_received = Signal(object)  # thread-safe bridge from serial read to GUI

    ARDUINO_TEMPLATES = {
        "MOVJ (4轴 + 自定义速度 80%)": "MOVJ(25.0, 15.0, -10.0, -5.0, 80)",
        "MOVL (4轴 + 自定义速度 v30)": "MOVL(-20.0, 18.0, -15.0, -3.0, v30)",
        "MOVL_POSE (笛卡尔坐标+俯仰+速度)": "MOVL_POSE(150.0, 20.0, 130.0, -90.0, 60)",
        "GRIPPER (夹爪开合 0~100%)": "GRIPPER(100)",
        "HOME (逐轴顺序回零, 默认 J4→J1)": "HOME(60)",
        "HOME (指定顺序 J1→J4 逐轴回零)": "HOME(60, order=[1, 2, 3, 4])",
        "MODBUS_READ_HR (读PLC保持寄存器)": "vals = MODBUS_READ_HR(0, 1)\nPRINT('PLC_HR0=', vals)",
        "MODBUS_WRITE_HR (写PLC保持寄存器)": "MODBUS_WRITE_HR(1, 100)",
        "MODBUS_WRITE_MULTI_HR (批量写寄存器)": "MODBUS_WRITE_MULTI_HR(0, [10, 20, 30])",
        "MODBUS_READ_COIL (读PLC线圈)": "c = MODBUS_READ_COIL(0)\nPRINT('PLC_Coil0=', c)",
        "MODBUS_WRITE_COIL (写PLC线圈)": "MODBUS_WRITE_COIL(0, True)",
        "WAIT_MODBUS_HR (等待PLC寄存器触发)": "WAIT_MODBUS_HR(0, 1, timeout_ms=5000)",
        "WAIT_MODBUS_COIL (等待PLC线圈触发)": "WAIT_MODBUS_COIL(0, True, timeout_ms=5000)",
        "R3_READ_HR (读控制板Modbus寄存器)": "st = R3_READ_HR(6, 2)\nPRINT('R3状态/量程=', st)",
        "R3_WRITE_COIL (写控制板Coil 2~9输出)": "R3_WRITE_COIL(7, True)",
        "SET_TCP (程序内切换工具坐标系偏移)": "SET_TCP(0.0, 0.0, 65.0, 0, 0, 180)",
        "pinMode (设置引脚模式)": "pinMode(7, OUTPUT)",
        "digitalWrite (数字输出)": "digitalWrite(7, HIGH)",
        "digitalRead (读取数字输入)": "state = digitalRead(2)\nPRINT('D2=', state)",
        "WAIT_DI (等待传感器信号)": "WAIT_DI(2, HIGH, timeout_ms=5000)",
        "analogWrite (PWM 输出)": "analogWrite(9, 128)",
        "analogRead (模拟量采样)": "adc = analogRead(A0)\nPRINT('A0=', adc)",
        "delay (延时 ms)": "delay(500)",
        "servoWriteUs (舵机脉宽)": "servoWriteUs(4, 1500)",
        "i2cWrite (Wire 写寄存器)": "i2cWrite(0x40, 0x00, [0x01])",
        "i2cRead (Wire 读寄存器)": "data = i2cRead(0x40, 0x00, 1)\nPRINT('I2C=', data)",
        "spiTransfer (SPI 收发)": "rx = spiTransfer(9, [0x01, 0x02])\nPRINT('SPI=', rx)",
        "pulseIn (脉冲/超声波测距)": "us = pulseIn(7, HIGH)\nPRINT('us=', us)",
        "tone (蜂鸣器发声)": "tone(8, 1000, 200)",
        "noTone (关闭发声)": "noTone(8)",
        "eepromWrite (写掉电存储)": "eepromWrite(0, 88)",
        "eepromRead (读掉电存储)": "v = eepromRead(0)\nPRINT('EEPROM[0]=', v)",
        "IF 条件分支 (PLC寄存器判断)": "if MODBUS_READ_HR(0, 1)[0] == 1:\n    MOVJ(25.0, 15.0, -10.0, -5.0, 80)\nelse:\n    HOME(50)",
        "FOR 循环块 (重复动作)": "for i in range(3):\n    MODBUS_WRITE_HR(1, i + 1)\n    delay(300)",
    }

    def __init__(self):
        super().__init__()
        self.setWindowTitle("ABB OmniCore FlexPendant v16.4.1 | 硬件EEPROM校准 + 电位器无感双控 + GPU PBR孪生")
        self.resize(1380, 910)

        self.kin = RobotKinematics()
        self.tcp_dialog = None
        self._load_tcp_config()
        self.board = ArduinoBoard()
        self.plc = ModbusPLCClient(self.board)

        self.q_curr = HOME_JOINTS.copy()
        self.gripper_pct = 50
        self.active_frame = "Base"
        self.T_user = np.eye(4)
        self.estop_active = False
        self.pot_mode = False
        self.op_mode = "MANUAL"
        self.runner = None

        self.jog_axis = None
        self.jog_dir = 0
        self.jog_timer = QTimer(self)
        self.jog_timer.setInterval(50)
        self.jog_timer.timeout.connect(self._on_jog_tick)

        self.home_queue = []
        self.home_last_axis = None
        self.home_timer = QTimer(self)
        self.home_timer.setInterval(20)
        self.home_timer.timeout.connect(self._on_home_tick)

        # 外置 5 路电位器串口轮询定时器 (30ms)
        self.pot_poll_timer = QTimer(self)
        self.pot_poll_timer.setInterval(30)
        self.pot_poll_timer.timeout.connect(self.board.poll_incoming)
        self.board.pot_callback = lambda adcs: self.pot_telemetry_received.emit(adcs)
        self.pot_telemetry_received.connect(self._on_pot_telemetry)

        self._apply_omnicore_style()
        self._build_ui()
        self._refresh_ports()
        self._on_r3_mode_changed()
        self._on_plc_mode_changed()
        self._on_frame_changed("Base")
        self._pp_to_main()

    def _apply_omnicore_style(self):
        self.setStyleSheet("""
            QMainWindow, QWidget#workspace {
                background-color: #ECEFF3;
                color: #1F2937;
                font-family: "Microsoft YaHei", "Segoe UI", sans-serif;
                font-size: 13px;
            }
            QFrame#topHeader {
                background-color: #1A1D21;
                border-top: 3px solid #FF000F;
                border-bottom: 1px solid #2D323A;
            }
            QFrame#topHeader QLabel { color: #E5E7EB; background: transparent; }
            QFrame#topHeader QComboBox, QFrame#topHeader QLineEdit, QFrame#topHeader QSpinBox {
                background-color: #2A2F37; color: #F9FAFB;
                border: 1px solid #404854; border-radius: 4px; padding: 3px 6px;
            }
            QFrame#topHeader QPushButton {
                background-color: #2A2F37; color: #F9FAFB;
                border: 1px solid #404854; border-radius: 4px; padding: 5px 10px;
            }
            QFrame#topHeader QPushButton:hover { background-color: #374151; border-color: #60A5FA; }
            QPushButton#modeBtn {
                background-color: #0066CC; color: white; font-weight: bold;
                border: none; border-radius: 12px; padding: 4px 12px;
            }
            QPushButton#potBtn {
                background-color: #2A2F37; color: #FDE68A; font-weight: bold;
                border: 1px solid #D97706; border-radius: 6px; padding: 5px 12px;
            }
            QPushButton#potBtn:checked {
                background-color: #D97706; color: #FFFFFF; border: 1px solid #FBBF24;
            }
            QPushButton#estopBtn {
                background-color: #E60012; color: white; font-weight: bold; font-size: 14px;
                border: 2px solid #991B1B; border-radius: 6px; padding: 6px 18px;
            }
            QPushButton#estopBtn:hover { background-color: #FF1A2B; }

            QFrame#navRail { background-color: #22262C; border-right: 1px solid #323842; }
            QPushButton[navBtn="true"] {
                background-color: transparent; color: #CBD5E1;
                border: none; border-left: 3px solid transparent;
                padding: 12px 4px; font-size: 12px; font-weight: bold;
            }
            QPushButton[navBtn="true"]:hover { background-color: #2E343D; color: #FFFFFF; }
            QPushButton[navBtn="true"]:checked {
                background-color: #16191D; color: #FFFFFF;
                border-left: 3px solid #FF000F;
            }

            QGroupBox {
                background-color: #FFFFFF;
                border: 1px solid #D8DEE6;
                border-radius: 6px;
                margin-top: 10px;
                padding: 12px 8px 8px 8px;
                font-weight: bold;
                color: #111827;
            }
            QGroupBox::title {
                subcontrol-origin: margin; left: 12px; padding: 0 6px;
                background-color: #ECEFF3; border-radius: 3px; color: #1F2937;
            }

            QPushButton {
                background-color: #F3F5F8; border: 1px solid #CBD5E1;
                border-radius: 5px; padding: 5px 10px; color: #1F2937; font-weight: 500;
            }
            QPushButton:hover { background-color: #E6F0FA; border-color: #0066CC; color: #0052A3; }
            QPushButton:pressed { background-color: #0066CC; color: #FFFFFF; }
            QPushButton:disabled { background-color: #F3F4F6; color: #9CA3AF; border-color: #E5E7EB; }

            QPushButton[jogBtn="true"] {
                background-color: #FFFFFF; border: 1.5px solid #CBD5E1;
                border-radius: 6px; font-weight: bold; font-size: 13px; color: #111827;
            }
            QPushButton[jogBtn="true"]:hover { background-color: #EFF6FF; border-color: #0066CC; color: #0066CC; }
            QPushButton[jogBtn="true"]:pressed { background-color: #0066CC; color: #FFFFFF; }
            QPushButton[jogBtn="true"]:disabled { background-color: #F3F4F6; color: #9CA3AF; border-style: dashed; }

            QPushButton#playBtn { background-color: #0066CC; color: white; border: none; font-weight: bold; padding: 6px 14px; }
            QPushButton#playBtn:hover { background-color: #0052A3; }
            QPushButton#pauseBtn { background-color: #F59E0B; color: #111827; border: none; font-weight: bold; padding: 6px 12px; }
            QPushButton#pauseBtn:hover { background-color: #D97706; color: white; }
            QPushButton#stopBtn { background-color: #374151; color: white; border: none; font-weight: bold; padding: 6px 12px; }
            QPushButton#stopBtn:hover { background-color: #1F2937; }
            QPushButton#ppBtn { background-color: #FEF3C7; color: #92400E; border: 1px solid #F59E0B; font-weight: bold; }
            QPushButton#ppBtn:hover { background-color: #FDE68A; }

            QComboBox, QDoubleSpinBox, QSpinBox, QLineEdit {
                background-color: #FFFFFF; border: 1px solid #CBD5E1;
                border-radius: 4px; padding: 4px 6px; color: #111827;
            }
            QPlainTextEdit, QTextEdit {
                background-color: #FFFFFF; border: 1px solid #CBD5E1;
                border-radius: 4px; color: #111827;
            }
            QRadioButton, QCheckBox { spacing: 5px; font-weight: 500; color: #1F2937; background: transparent; }
            QLabel { background: transparent; }
        """)

    def _build_ui(self):
        root_container = QWidget()
        self.setCentralWidget(root_container)
        outer_v = QVBoxLayout(root_container)
        outer_v.setContentsMargins(0, 0, 0, 0)
        outer_v.setSpacing(0)

        # ---- A. 顶部 ABB OmniCore 黑色全局状态栏 ----
        header = QFrame()
        header.setObjectName("topHeader")
        header.setFixedHeight(54)
        hl = QHBoxLayout(header)
        hl.setContentsMargins(14, 4, 14, 4)
        hl.setSpacing(8)

        brand = QLabel("<span style='color:#FF000F;font-weight:900;font-size:17px;'>ABB</span> "
                       "<span style='color:#FFFFFF;font-weight:700;font-size:15px;'>OmniCore</span>")
        hl.addWidget(brand)

        self.btn_mode = QPushButton("手动 MANUAL")
        self.btn_mode.setObjectName("modeBtn")
        self.btn_mode.clicked.connect(self._toggle_op_mode)
        hl.addWidget(self.btn_mode)

        hl.addWidget(QLabel("R3/板卡:"))
        self.combo_r3_mode = QComboBox()
        self.combo_r3_mode.addItems(["USB 二进制", "以太网 UDP", "Modbus TCP", "Modbus RTU"])
        self.combo_r3_mode.currentIndexChanged.connect(self._on_r3_mode_changed)
        hl.addWidget(self.combo_r3_mode)

        # 串口连接控件 (USB 二进制 / Modbus RTU 共用)
        self.combo_port = QComboBox(); self.combo_port.setMinimumWidth(78)
        self.btn_ref_port = QPushButton("刷新"); self.btn_ref_port.clicked.connect(self._refresh_ports)
        self.combo_baud = QComboBox(); self.combo_baud.addItems(["115200", "9600", "19200", "38400", "57600"])
        self.combo_r3_par = QComboBox(); self.combo_r3_par.addItems(["N", "E", "O"]); self.combo_r3_par.setFixedWidth(44)
        self.combo_r3_par.setToolTip("Modbus RTU 校验位 (N无/E偶/O奇)")
        for w in [self.combo_port, self.btn_ref_port, self.combo_baud, self.combo_r3_par]:
            hl.addWidget(w)

        # 网络连接控件 (以太网 UDP / Modbus TCP 共用)
        self.ed_r3_ip = QLineEdit("192.168.1.177"); self.ed_r3_ip.setFixedWidth(108)
        self.ed_r3_ip.setToolTip("R3/ESP32-S3 的 IP 地址 (固件默认 192.168.1.177)")
        self.spin_r3_port = QSpinBox(); self.spin_r3_port.setRange(1, 65535); self.spin_r3_port.setValue(8888); self.spin_r3_port.setFixedWidth(64)
        self.spin_r3_port.setToolTip("UDP 默认 8888；Modbus TCP 默认 502")
        for w in [self.ed_r3_ip, self.spin_r3_port]:
            hl.addWidget(w)

        # 控制板 Modbus 从站 ID (Modbus TCP / RTU 专用)
        self.lbl_r3_id = QLabel("ID:")
        self.spin_r3_id = QSpinBox(); self.spin_r3_id.setRange(1, 247); self.spin_r3_id.setValue(1); self.spin_r3_id.setFixedWidth(50)
        self.spin_r3_id.setToolTip("R3/ESP32-S3 作为 Modbus 从站的站号 (默认 1)")
        hl.addWidget(self.lbl_r3_id); hl.addWidget(self.spin_r3_id)

        self.btn_connect = QPushButton("连接板卡")
        self.btn_connect.clicked.connect(self._toggle_connect)
        hl.addWidget(self.btn_connect)

        # 外置 5 路电位器接管开关（A0~A4 实时同步实物与 3D 数字孪生）
        self.btn_pot_mode = QPushButton("🎛 电位器手轮: 关")
        self.btn_pot_mode.setObjectName("potBtn")
        self.btn_pot_mode.setCheckable(True)
        self.btn_pot_mode.clicked.connect(self._toggle_pot_mode)
        hl.addWidget(self.btn_pot_mode)

        self.lbl_status = QLabel("● 离线仿真 (Motors SIM)")
        self.lbl_status.setStyleSheet(
            "background-color:#1E3A5F; color:#93C5FD; padding:4px 10px; border-radius:11px; font-weight:bold;"
        )
        hl.addWidget(self.lbl_status)
        hl.addStretch()

        hl.addWidget(QLabel("速度:"))
        self.slider_speed = QSlider(Qt.Horizontal)
        self.slider_speed.setRange(5, 100); self.slider_speed.setValue(60); self.slider_speed.setFixedWidth(95)
        self.lbl_speed = QLabel("60%")
        self.lbl_speed.setStyleSheet("color:#FBBF24; font-weight:bold; min-width:34px;")
        self.slider_speed.valueChanged.connect(lambda v: self.lbl_speed.setText(f"{v}%"))
        hl.addWidget(self.slider_speed)
        hl.addWidget(self.lbl_speed)

        b_home = QPushButton("逐轴回零 Home"); b_home.clicked.connect(self._go_home)
        hl.addWidget(b_home)

        self.btn_estop = QPushButton("急 停 E-STOP")
        self.btn_estop.setObjectName("estopBtn")
        self.btn_estop.clicked.connect(self._trigger_estop)
        hl.addWidget(self.btn_estop)
        outer_v.addWidget(header)

        # ---- B. 主体区：左侧 OmniCore 导航条 + 右侧浅色工作区 ----
        body_h = QHBoxLayout()
        body_h.setContentsMargins(0, 0, 0, 0)
        body_h.setSpacing(0)

        nav = QFrame(); nav.setObjectName("navRail"); nav.setFixedWidth(74)
        nl = QVBoxLayout(nav); nl.setContentsMargins(0, 10, 0, 10); nl.setSpacing(4)
        self.nav_group = QButtonGroup(self); self.nav_group.setExclusive(True)
        for key, label in [("all", "⊞\n全景"), ("jog", "✥\n点动"), ("code", "▶\n程序"), ("plc", "⇄\nPLC")]:
            nb = QPushButton(label); nb.setProperty("navBtn", True); nb.setCheckable(True)
            if key == "all":
                nb.setChecked(True)
            nb.clicked.connect(lambda _=False, k=key: self._switch_view(k))
            self.nav_group.addButton(nb); nl.addWidget(nb)
        nl.addStretch()
        body_h.addWidget(nav)

        ws = QWidget(); ws.setObjectName("workspace")
        root = QVBoxLayout(ws); root.setContentsMargins(10, 6, 10, 8); root.setSpacing(6)

        # 1. PLC Modbus 配置卡片
        self.plc_grp = QGroupBox("PLC Modbus 通信配置 (上位机集中解析，程序中直接调用 MODBUS_READ / WRITE)")
        plc_lay = QHBoxLayout(self.plc_grp); plc_lay.setContentsMargins(8, 6, 8, 6)
        plc_lay.addWidget(QLabel("模式:"))
        self.combo_plc_mode = QComboBox()
        self.combo_plc_mode.addItems(["PC直连 Modbus RTU (485串口)", "PC直连 Modbus TCP (网口直连)", "R3/ESP32主站代读写 TCP (W5500)"])
        self.combo_plc_mode.currentIndexChanged.connect(self._on_plc_mode_changed)
        plc_lay.addWidget(self.combo_plc_mode)

        self.lbl_rtu_port = QLabel("485串口:"); self.combo_rtu_port = QComboBox(); self.combo_rtu_port.setMinimumWidth(90)
        self.lbl_rtu_baud = QLabel("波特率:"); self.combo_rtu_baud = QComboBox(); self.combo_rtu_baud.addItems(["9600", "19200", "38400", "57600", "115200"])
        self.lbl_rtu_par  = QLabel("校验:");   self.combo_rtu_par  = QComboBox(); self.combo_rtu_par.addItems(["N (无)", "E (偶)", "O (奇)"])
        for w in [self.lbl_rtu_port, self.combo_rtu_port, self.lbl_rtu_baud, self.combo_rtu_baud, self.lbl_rtu_par, self.combo_rtu_par]:
            plc_lay.addWidget(w)

        self.lbl_tcp_ip = QLabel("PLC IP:"); self.ed_plc_ip = QLineEdit("192.168.1.10"); self.ed_plc_ip.setMaximumWidth(120)
        self.lbl_tcp_port = QLabel("端口:"); self.spin_plc_port = QSpinBox(); self.spin_plc_port.setRange(1, 65535); self.spin_plc_port.setValue(502)
        for w in [self.lbl_tcp_ip, self.ed_plc_ip, self.lbl_tcp_port, self.spin_plc_port]:
            plc_lay.addWidget(w)

        plc_lay.addWidget(QLabel("从站ID:"))
        self.spin_slave_id = QSpinBox(); self.spin_slave_id.setRange(1, 247); self.spin_slave_id.setValue(1)
        plc_lay.addWidget(self.spin_slave_id)

        b_apply_plc = QPushButton("应用配置"); b_apply_plc.clicked.connect(self._apply_plc_config)
        b_test_plc  = QPushButton("测试读取 HR0"); b_test_plc.clicked.connect(self._test_plc_read)
        plc_lay.addWidget(b_apply_plc); plc_lay.addWidget(b_test_plc); plc_lay.addStretch()
        root.addWidget(self.plc_grp)

        # 2. 上下主分割
        self.main_vsplit = QSplitter(Qt.Vertical)
        self.top_hsplit  = QSplitter(Qt.Horizontal)

        left_box = QGroupBox("3D 数字孪生视口 (A0~A4 外置电位器实时同步实物与 3D 姿态)")
        left_lay = QVBoxLayout(left_box)
        self.canvas3d = StudioRobotViewport()
        left_lay.addWidget(self.canvas3d)
        self.top_hsplit.addWidget(left_box)

        right_box = QGroupBox("点动示教 & 外置 5 路电位器 (A0~A4) 映射面板")
        rl = QVBoxLayout(right_box)

        frame_lay = QHBoxLayout()
        frame_lay.addWidget(QLabel("坐标系:"))
        self.frame_grp = QButtonGroup(self)
        for name in ["Joint", "Base", "Tool", "User"]:
            rb = QRadioButton(name)
            if name == "Base":
                rb.setChecked(True)
            self.frame_grp.addButton(rb)
            rb.toggled.connect(lambda c, n=name: self._on_frame_changed(n) if c else None)
            frame_lay.addWidget(rb)
        b_tcp = QPushButton("🎯 TCP与限位标定"); b_tcp.clicked.connect(self._open_tcp_calibration)
        b_tcp.setToolTip("打开工具坐标系 (TCP) 标定窗口：支持四点法自动标定、三轴方向模板与 J1~J4 防撞软限位")
        frame_lay.addWidget(b_tcp)
        b_hw = QPushButton("⚙ 硬件校准"); b_hw.clicked.connect(self._open_hw_calibration)
        b_hw.setToolTip("在线修改 PCA9685 通道(CH15~11)、舵机方向、机械零位与 A0~A3 电位器映射并写入 EEPROM")
        frame_lay.addWidget(b_hw)
        b_user = QPushButton("标定用户系"); b_user.clicked.connect(self._set_user_frame)
        frame_lay.addWidget(b_user)
        rl.addLayout(frame_lay)

        param_lay = QHBoxLayout()
        param_lay.addWidget(QLabel("点动步长(mm/°):"))
        self.spin_step = QDoubleSpinBox()
        self.spin_step.setRange(0.2, 30.0); self.spin_step.setValue(3.0); self.spin_step.setSingleStep(0.5)
        param_lay.addWidget(self.spin_step)
        param_lay.addStretch()
        rl.addLayout(param_lay)

        # 5 组软件点动按键
        jg = QGridLayout(); jg.setSpacing(6)
        self.jog_buttons = []
        init_labels = [("X +", "X -"), ("Y +", "Y -"), ("Z +", "Z -"), ("俯仰 +", "俯仰 -"), ("夹爪开 +", "夹爪合 -")]
        positions = [(0, 0), (1, 0), (2, 0), (0, 2), (1, 2)]
        for i, ((lp, lm), (row, col)) in enumerate(zip(init_labels, positions)):
            bp, bm = QPushButton(lp), QPushButton(lm)
            bp.setProperty("jogBtn", True); bm.setProperty("jogBtn", True)
            bp.setMinimumHeight(34); bm.setMinimumHeight(34)
            bp.pressed.connect(lambda idx=i: self._start_jog(idx, +1))
            bp.released.connect(self._stop_jog)
            bm.pressed.connect(lambda idx=i: self._start_jog(idx, -1))
            bm.released.connect(self._stop_jog)
            jg.addWidget(bp, row, col)
            jg.addWidget(bm, row, col + 1)
            self.jog_buttons.append((bp, bm))

        lbl_dof_note = QLabel("通电即可手拖 A0~A3 + D13夹爪\n拧动电位器自动同步3D模型")
        lbl_dof_note.setAlignment(Qt.AlignCenter)
        lbl_dof_note.setStyleSheet("color:#92400E; font-size:11px; background:#FFFBEB; border:1px dashed #F59E0B; border-radius:5px; padding:3px;")
        jg.addWidget(lbl_dof_note, 2, 2, 1, 2)
        rl.addLayout(jg)

        # 外置 5 路电位器通道反向与实时 ADC 监控栏
        pot_bar = QHBoxLayout()
        pot_bar.addWidget(QLabel("电位器反向:"))
        self.pot_inv_checks = []
        for idx, name in enumerate(["A0(J1)", "A1(J2)", "A2(J3)", "A3(J4)", "夹爪反向"]):
            cb = QCheckBox(name)
            self.pot_inv_checks.append(cb)
            pot_bar.addWidget(cb)
        pot_bar.addStretch()
        rl.addLayout(pot_bar)

        gl = QHBoxLayout()
        gl.addWidget(QLabel("夹爪开合 (CH11):"))
        b_open = QPushButton("张开 100%"); b_close = QPushButton("闭合 0%")
        self.slider_grip = QSlider(Qt.Horizontal); self.slider_grip.setRange(0, 100); self.slider_grip.setValue(50)
        b_open.clicked.connect(lambda: self.slider_grip.setValue(100))
        b_close.clicked.connect(lambda: self.slider_grip.setValue(0))
        self.slider_grip.valueChanged.connect(self._on_gripper_changed)
        gl.addWidget(b_open); gl.addWidget(self.slider_grip); gl.addWidget(b_close)
        rl.addLayout(gl)

        self.lbl_pose = QLabel()
        self.lbl_joints = QLabel()
        self.lbl_pot_adc = QLabel("电位器同步 | A0:---  A1:---  A2:---  A3:---  夹爪:--- (连板后手拧即同步)")
        self.lbl_pose.setStyleSheet("font-family: Consolas; color: #0052A3; background:#F0F6FC; padding:4px 8px; border:1px solid #BFDBFE; border-radius:4px;")
        self.lbl_joints.setStyleSheet("font-family: Consolas; color: #065F46; background:#ECFDF5; padding:4px 8px; border:1px solid #A7F3D0; border-radius:4px;")
        self.lbl_pot_adc.setStyleSheet("font-family: Consolas; color: #92400E; background:#FFFBEB; padding:4px 8px; border:1px solid #FDE68A; border-radius:4px;")
        rl.addWidget(self.lbl_pose)
        rl.addWidget(self.lbl_joints)
        rl.addWidget(self.lbl_pot_adc)

        self.top_hsplit.addWidget(right_box)
        self.top_hsplit.setSizes([660, 580])
        self.main_vsplit.addWidget(self.top_hsplit)

        # 3. 下半区：ABB OmniCore 程序编辑器
        self.prog_box = QGroupBox("程序编辑器 (Code) — 左侧黄色箭头为当前运行程序指针 (PP)")
        pl = QVBoxLayout(self.prog_box); pl.setSpacing(6)

        ins_bar = QHBoxLayout()
        ins_bar.addWidget(QLabel("指令速度:"))
        self.spin_cmd_speed = QSpinBox()
        self.spin_cmd_speed.setRange(1, 100); self.spin_cmd_speed.setValue(60); self.spin_cmd_speed.setSuffix(" %")
        ins_bar.addWidget(self.spin_cmd_speed)

        for label, fn in [
            ("+ 插入 MOVJ", lambda: self._insert_motion("MOVJ")),
            ("+ 插入 MOVL", lambda: self._insert_motion("MOVL")),
            ("+ 插入 MOVL_POSE", self._insert_movl_pose),
            ("+ 插入 GRIPPER", lambda: self._insert_line(f"GRIPPER({self.gripper_pct})")),
        ]:
            b = QPushButton(label); b.clicked.connect(fn); ins_bar.addWidget(b)

        ins_bar.addSpacing(8)
        ins_bar.addWidget(QLabel("Modbus / Arduino指令:"))
        self.combo_arduino_cmd = QComboBox()
        self.combo_arduino_cmd.addItems(list(self.ARDUINO_TEMPLATES.keys()))
        self.combo_arduino_cmd.setMinimumWidth(240)
        ins_bar.addWidget(self.combo_arduino_cmd)

        b_ins_ard = QPushButton("+ 插入"); b_ins_ard.clicked.connect(self._insert_arduino_cmd)
        ins_bar.addWidget(b_ins_ard); ins_bar.addStretch()
        pl.addLayout(ins_bar)

        ed_split = QSplitter(Qt.Horizontal)
        self.ed_program = OmniCoreCodeEditor(DEFAULT_DEMO_PROGRAM)
        self.ed_program.textChanged.connect(self._update_all_displays)
        ed_split.addWidget(self.ed_program)

        self.txt_log = QTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setFont(QFont("Consolas", 9))
        self.txt_log.setPlaceholderText("程序指针日志、电位器示教状态、逐轴回零进度与 PLC 读写反馈...")
        ed_split.addWidget(self.txt_log)
        ed_split.setSizes([800, 440])
        pl.addWidget(ed_split)

        run_bar = QHBoxLayout()
        self.lbl_pp_badge = QLabel("PP: 第 1 行")
        self.lbl_pp_badge.setStyleSheet(
            "background-color:#FEF3C7; color:#92400E; border:1px solid #F59E0B; "
            "border-radius:4px; padding:4px 10px; font-weight:bold; font-family:Consolas;"
        )
        run_bar.addWidget(self.lbl_pp_badge)

        b_pp_main = QPushButton("⌖ PP 移至 Main"); b_pp_main.setObjectName("ppBtn"); b_pp_main.clicked.connect(self._pp_to_main)
        b_pp_cur  = QPushButton("⌖ PP 移至光标"); b_pp_cur.setObjectName("ppBtn"); b_pp_cur.clicked.connect(self._pp_to_cursor)
        b_run     = QPushButton("▶ 运行 (Play)"); b_run.setObjectName("playBtn"); b_run.clicked.connect(lambda: self._run_program(loop=False))
        self.btn_pause = QPushButton("⏸ 暂停"); self.btn_pause.setObjectName("pauseBtn"); self.btn_pause.clicked.connect(self._toggle_pause)
        b_step    = QPushButton("⏭ 单步 (Step)"); b_step.clicked.connect(self._step_pp_line)
        b_loop    = QPushButton("🔁 循环运行"); b_loop.clicked.connect(lambda: self._run_program(loop=True))
        b_stop    = QPushButton("⏹ 停止"); b_stop.setObjectName("stopBtn"); b_stop.clicked.connect(self._stop_program)
        b_save    = QPushButton("保存"); b_save.clicked.connect(self._save_program)
        b_load    = QPushButton("加载"); b_load.clicked.connect(self._load_program)

        for b in [b_pp_main, b_pp_cur, b_run, self.btn_pause, b_step, b_loop, b_stop]:
            run_bar.addWidget(b)
        run_bar.addStretch(); run_bar.addWidget(b_save); run_bar.addWidget(b_load)
        pl.addLayout(run_bar)

        self.main_vsplit.addWidget(self.prog_box)
        self.main_vsplit.setSizes([415, 335])
        root.addWidget(self.main_vsplit, stretch=1)

        body_h.addWidget(ws, stretch=1)
        outer_v.addLayout(body_h, stretch=1)

    # ================= 外置 5 路电位器接管与 3D 孪生实时刷新 =================
    def _toggle_pot_mode(self):
        want_enable = self.btn_pot_mode.isChecked()
        if want_enable:
            if not self.board.connected:
                self.btn_pot_mode.setChecked(False)
                QMessageBox.warning(self, "未连接控制器", "请先在顶部通过 USB 串口或以太网 UDP 连接 R3 控制器，再开启外置电位器手轮模式。")
                return
            self._stop_program()
            self._stop_homing()
            self._stop_jog()
            self.estop_active = False
            ok = self.board.set_potentiometer_mode(True)
            if not ok:
                self.btn_pot_mode.setChecked(False)
                QMessageBox.warning(self, "通信超时", "R3 未响应电位器模式指令，请确认已烧录 v13 版固件。")
                return
            self.pot_mode = True
            self.btn_pot_mode.setText("🎛 电位器手轮: 锁定 (A0~A3)")
            self.pot_poll_timer.start()
            self._set_status_pill("🎛 电位器手轮接管中 (A0~A4 同步3D)", "#92400E", "#FDE68A")
            self._append_log("🎛 已开启外置 5 路电位器同步控制 (A0~A4 -> 舵机 + 3D数字孪生)")
        else:
            self._disable_pot_mode_ui()

    def _disable_pot_mode_ui(self):
        if not self.board.connected or self.board._is_modbus_transport():
            self.pot_poll_timer.stop()
        if self.board.connected and self.pot_mode:
            self.board.set_potentiometer_mode(False)
        self.pot_mode = False
        self.btn_pot_mode.setChecked(False)
        self.btn_pot_mode.setText("🎛 电位器手轮: 关")
        self.lbl_pot_adc.setText("电位器同步 | 上位机接管中 (手拧 A0~A3 超 5° 自动唤醒拖拽)")
        if self.board.connected and not self.estop_active:
            self._set_status_pill("● 电机 ON (上位机接管)", "#064E3B", "#6EE7B7")

    def _on_pot_telemetry(self, adcs):
        """收到控制板回传的归一化 A0~A3 + 夹爪模拟量 (0~1023)，实时同步 3D 孪生姿态"""
        if self.estop_active or self._is_homing() or (self.runner and self.runner.isRunning()) or self.jog_axis is not None:
            return
        tag = "手轮锁定" if self.pot_mode else "自动手拖"
        grip_pct_disp = int(round(adcs[4] * 100.0 / max(1023.0, float(self.board.adc_max))))
        self.lbl_pot_adc.setText(
            f"电位器[{tag}] | A0:{adcs[0]:4d}  A1:{adcs[1]:4d}  A2:{adcs[2]:4d}  A3:{adcs[3]:4d}  夹爪:{grip_pct_disp:3d}%"
        )
        if not self.pot_mode:
            self._set_status_pill("🎛 电位器手拖同步中 (A0~A3 + D13)", "#92400E", "#FDE68A")
        q_new = self.q_curr.copy()
        adc_max = max(1023.0, float(self.board.adc_max))
        adc_max_i = int(round(adc_max))
        for i in range(NUM_JOINTS):
            raw_adc = (adc_max_i - adcs[i]) if self.pot_inv_checks[i].isChecked() else adcs[i]
            servo_deg = (raw_adc / adc_max) * SERVO_MAX_ANGLE
            kin_deg = (servo_deg - JOINT_OFFSETS[i]) * JOINT_DIRS[i]
            q_new[i] = np.clip(kin_deg, JOINT_LIMITS[i, 0], JOINT_LIMITS[i, 1])

        raw_g = (adc_max_i - adcs[4]) if self.pot_inv_checks[4].isChecked() else adcs[4]
        new_grip = int(round((raw_g / adc_max) * 100.0))

        self.q_curr = q_new
        self.gripper_pct = new_grip
        self.slider_grip.blockSignals(True)
        self.slider_grip.setValue(new_grip)
        self.slider_grip.blockSignals(False)
        self._update_all_displays()

    # ================= OmniCore 视图切换与模式 =================
    def _switch_view(self, mode):
        if mode == "all":
            self.plc_grp.setVisible(True); self.top_hsplit.setVisible(True); self.prog_box.setVisible(True)
            self.main_vsplit.setSizes([415, 335])
        elif mode == "jog":
            self.plc_grp.setVisible(False); self.top_hsplit.setVisible(True); self.prog_box.setVisible(False)
        elif mode == "code":
            self.plc_grp.setVisible(False); self.top_hsplit.setVisible(False); self.prog_box.setVisible(True)
        elif mode == "plc":
            self.plc_grp.setVisible(True); self.top_hsplit.setVisible(False); self.prog_box.setVisible(True)

    def _toggle_op_mode(self):
        if self.op_mode == "MANUAL":
            self.op_mode = "AUTO"
            self.btn_mode.setText("自动 AUTO")
            self.btn_mode.setStyleSheet("background-color:#059669; color:white; font-weight:bold; border:none; border-radius:12px; padding:4px 12px;")
        else:
            self.op_mode = "MANUAL"
            self.btn_mode.setText("手动 MANUAL")
            self.btn_mode.setStyleSheet("background-color:#0066CC; color:white; font-weight:bold; border:none; border-radius:12px; padding:4px 12px;")

    # ================= PLC 配置与串口管理 =================
    def _refresh_ports(self):
        cur_r3 = self.combo_port.currentText()
        cur_rtu = self.combo_rtu_port.currentText()
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.combo_port.clear(); self.combo_rtu_port.clear()
        self.combo_port.addItems(ports); self.combo_rtu_port.addItems(ports)
        if cur_r3 in ports:
            self.combo_port.setCurrentText(cur_r3)
        if cur_rtu in ports:
            self.combo_rtu_port.setCurrentText(cur_rtu)
        elif len(ports) > 1:
            self.combo_rtu_port.setCurrentIndex(1)

    def _on_plc_mode_changed(self):
        is_rtu = (self.combo_plc_mode.currentIndex() == 0)
        for w in [self.lbl_rtu_port, self.combo_rtu_port, self.lbl_rtu_baud, self.combo_rtu_baud, self.lbl_rtu_par, self.combo_rtu_par]:
            w.setVisible(is_rtu)
        for w in [self.lbl_tcp_ip, self.ed_plc_ip, self.lbl_tcp_port, self.spin_plc_port]:
            w.setVisible(not is_rtu)
        self._apply_plc_config(silent=True)

    def _apply_plc_config(self, silent=False):
        idx = self.combo_plc_mode.currentIndex()
        mode_str = "PC_RTU" if idx == 0 else ("PC_TCP" if idx == 1 else "BOARD_TCP")
        cfg = {
            "mode": mode_str,
            "rtu_port": self.combo_rtu_port.currentText(),
            "rtu_baud": int(self.combo_rtu_baud.currentText()),
            "rtu_parity": self.combo_rtu_par.currentText()[0],
            "tcp_ip": self.ed_plc_ip.text().strip(),
            "tcp_port": self.spin_plc_port.value(),
            "slave_id": self.spin_slave_id.value(),
        }
        if mode_str == "PC_RTU" and cfg["rtu_port"] and cfg["rtu_port"] == self.combo_port.currentText() and self.board.connected:
            if self.board.transport == "SERIAL":
                QMessageBox.warning(self, "串口冲突", "PLC 485串口不能与 R3 USB二进制串口共用同一个 COM 口！")
                return
            elif self.board.transport == "MODBUS_RTU" and cfg["slave_id"] == self.board.mb_unit:
                QMessageBox.warning(self, "从站ID冲突", "PLC 与 R3 挂在同一根 485 总线时，两者的从站 ID 必须不同！")
                return
        self.plc.update_config(cfg)
        if not silent:
            if mode_str == "PC_RTU":
                desc = f"PC直连 RTU ({cfg['rtu_port']}, {cfg['rtu_baud']}{cfg['rtu_parity']}1, ID={cfg['slave_id']})"
            elif mode_str == "PC_TCP":
                desc = f"PC直连 TCP ({cfg['tcp_ip']}:{cfg['tcp_port']}, ID={cfg['slave_id']})"
            else:
                desc = f"R3/ESP32主站代读写 TCP ({cfg['tcp_ip']}:{cfg['tcp_port']}, ID={cfg['slave_id']})"
            self._append_log(f"⚙ 已更新 PLC 通信配置: {desc}")

    def _test_plc_read(self):
        self._apply_plc_config(silent=True)
        try:
            vals, is_sim = self.plc.read_holding(0, 1)
            if is_sim:
                self._append_log("⚠ 当前未连接 RTU 串口或 R3 控制板，处于离线仿真模式，返回模拟值 [0]")
            elif vals:
                self._append_log(f"✅ PLC 通信成功! 读取 HR0 = {vals[0]}")
            else:
                self._append_log("❌ PLC 通信超时或无响应，请检查接线、波特率/IP 或从站 ID")
        except Exception as e:
            self._append_log(f"❌ PLC 测试异常: {e}")

    def _set_status_pill(self, text, bg, fg):
        self.lbl_status.setText(text)
        self.lbl_status.setStyleSheet(
            f"background-color:{bg}; color:{fg}; padding:4px 10px; border-radius:11px; font-weight:bold;"
        )

    def _on_r3_mode_changed(self):
        idx = self.combo_r3_mode.currentIndex()
        is_serial = idx in (0, 3)       # 0: USB二进制, 3: Modbus RTU
        is_net    = idx in (1, 2)       # 1: 以太网UDP, 2: Modbus TCP
        is_mb     = idx in (2, 3)       # 2/3: Modbus 模式
        for w in [self.combo_port, self.btn_ref_port, self.combo_baud]:
            w.setVisible(is_serial)
        self.combo_r3_par.setVisible(idx == 3)
        for w in [self.ed_r3_ip, self.spin_r3_port]:
            w.setVisible(is_net)
        self.lbl_r3_id.setVisible(is_mb)
        self.spin_r3_id.setVisible(is_mb)
        # 切换网络协议时自动填充对应默认端口
        if idx == 1 and self.spin_r3_port.value() == 502:
            self.spin_r3_port.setValue(8888)
        elif idx == 2 and self.spin_r3_port.value() == 8888:
            self.spin_r3_port.setValue(502)

    def _toggle_connect(self):
        if self.board.connected:
            self._stop_program()
            self._stop_homing()
            self._disable_pot_mode_ui()
            self.board.disconnect()
            self.combo_r3_mode.setEnabled(True)
            self.btn_connect.setText("连接板卡")
            self._set_status_pill("● 离线仿真 (Motors SIM)", "#1E3A5F", "#93C5FD")
            self._append_log("🔌 已断开与控制板的连接")
            return

        idx = self.combo_r3_mode.currentIndex()
        try:
            if idx == 0:
                port = self.combo_port.currentText()
                if not port:
                    QMessageBox.warning(self, "提示", "未检测到可用串口，可切换至[以太网 UDP]或[Modbus TCP]模式。")
                    return
                self.board.connect_serial(port, int(self.combo_baud.currentText()))
                conn_tag = f"USB {port}"
            elif idx == 1:
                ip = self.ed_r3_ip.text().strip()
                udp_port = self.spin_r3_port.value()
                self.board.connect_udp(ip, udp_port)
                conn_tag = f"UDP {ip}:{udp_port}"
            elif idx == 2:
                ip = self.ed_r3_ip.text().strip()
                tcp_port = self.spin_r3_port.value()
                sid = self.spin_r3_id.value()
                self.board.connect_modbus_tcp(ip, tcp_port, sid)
                conn_tag = f"MB-TCP {ip}:{tcp_port} ID={sid}"
            else:
                port = self.combo_port.currentText()
                if not port:
                    QMessageBox.warning(self, "提示", "未检测到可用串口。")
                    return
                baud = int(self.combo_baud.currentText())
                par = self.combo_r3_par.currentText()
                sid = self.spin_r3_id.value()
                self.board.connect_modbus_rtu(port, baud, par, sid)
                conn_tag = f"MB-RTU {port} ID={sid}"

            board_name = "ESP32-S3" if self.board.is_esp32 else "Uno R3"
            self.combo_r3_mode.setEnabled(False)
            self.btn_connect.setText("断开板卡")
            self.estop_active = False
            self.btn_estop.setText("急 停 E-STOP")
            self._set_status_pill(f"● {board_name} ON ({conn_tag})", "#064E3B", "#6EE7B7")
            self._append_log(f"✅ 已连接 {board_name} 控制板 ({conn_tag}, ADC量程={int(self.board.adc_max)})")
            # 连上板卡时先读取实物当前姿态同步 3D 模型，绝不猛甩回零！
            ok_rt, q_rt, g_rt, flags_rt = self.board.read_realtime_state()
            if ok_rt and q_rt is not None:
                self.q_curr = np.clip(np.array(q_rt, dtype=float), JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
                self.gripper_pct = int(g_rt)
                self.slider_grip.blockSignals(True)
                self.slider_grip.setValue(self.gripper_pct)
                self.slider_grip.blockSignals(False)
                self._update_all_displays()
                mode_str = "电位器手拖模式" if (flags_rt & 0x02) else "上位机接管模式"
                self._append_log(f"🔄 已读取实物实时姿态同步 3D: J={[round(x,1) for x in self.q_curr]}, 夹爪={self.gripper_pct}% ({mode_str})")
            if not self.board._is_modbus_transport():
                self.pot_poll_timer.start()
        except Exception as e:
            self.combo_r3_mode.setEnabled(True)
            QMessageBox.critical(self, "连接失败", str(e))

    def _open_hw_calibration(self):
        dlg = HardwareCalibDialog(self)
        dlg.exec()

    def _trigger_estop(self):
        if self.estop_active:
            self.estop_active = False
            self.btn_estop.setText("急 停 E-STOP")
            if self.board.connected:
                self.board.clear_estop()
                ok_rt, q_rt, g_rt, _ = self.board.read_realtime_state()
                if ok_rt and q_rt is not None:
                    self.q_curr = np.clip(np.array(q_rt, dtype=float), JOINT_LIMITS[:, 0], JOINT_LIMITS[:, 1])
                    self.gripper_pct = int(g_rt)
                    self.slider_grip.blockSignals(True); self.slider_grip.setValue(self.gripper_pct); self.slider_grip.blockSignals(False)
                self._set_status_pill("● 电机 ON (已原地解除急停)", "#064E3B", "#6EE7B7")
            else:
                self._set_status_pill("● 离线仿真 (Motors SIM)", "#1E3A5F", "#93C5FD")
            self._append_log("🔓 已原地解除急停，恢复动作使能")
            self._update_all_displays()
            return

        self._stop_program()
        self._stop_homing()
        self._stop_jog()
        self._disable_pot_mode_ui()
        self.estop_active = True
        self.btn_estop.setText("🔓 解除急停")
        self.board.emergency_stop()
        self._set_status_pill("✖ 急停 E-STOP! 再点[解除急停]原地解锁", "#7F1D1D", "#FCA5A5")
        self._append_log("🛑 已触发急停锁定 (E-STOP)")

    # ================= 50Hz 逐轴顺序平滑回零 =================
    def _is_homing(self) -> bool:
        return self.home_timer.isActive()

    def _stop_homing(self):
        if self.home_timer.isActive():
            self.home_timer.stop()
        self.home_queue.clear()
        self.home_last_axis = None

    def _build_sequential_home_queue(self, speed_pct: float, target_gripper: int = 50):
        eff_spd = max(10.0, min(100.0, float(speed_pct)))
        deg_per_step = max(0.08, HOME_BASE_DEG_PER_SEC * (eff_spd / 100.0) * 0.02)
        q_sim = self.q_curr.copy()
        g_sim = int(self.gripper_pct)
        queue = []

        for idx in HOME_AXIS_ORDER:
            start_val = float(q_sim[idx])
            target_val = float(HOME_JOINTS[idx])
            diff = target_val - start_val
            if abs(diff) < 0.05:
                continue
            steps = min(350, max(8, int(math.ceil(abs(diff) / deg_per_step))))
            label = f"J{idx+1}"
            for s in range(1, steps + 1):
                q_step = q_sim.copy()
                q_step[idx] = start_val + diff * (s / float(steps))
                queue.append((label, q_step, g_sim))
            q_sim[idx] = target_val

        g_diff = int(target_gripper) - g_sim
        if abs(g_diff) >= 1:
            g_steps = min(150, max(6, int(math.ceil(abs(g_diff) / max(0.5, 60.0 * (eff_spd / 100.0) * 0.02)))))
            for s in range(1, g_steps + 1):
                g_val = int(round(g_sim + g_diff * (s / float(g_steps))))
                queue.append(("夹爪", q_sim.copy(), g_val))

        return queue

    def _go_home(self):
        self._stop_program()
        self._stop_jog()
        self._stop_homing()
        if self.pot_mode:
            self._disable_pot_mode_ui()
        self.estop_active = False
        if hasattr(self, "btn_estop"):
            self.btn_estop.setText("急 停 E-STOP")

        self.home_queue = self._build_sequential_home_queue(self.slider_speed.value(), target_gripper=50)
        if not self.home_queue:
            if self.board.connected:
                self._set_status_pill("● 电机 ON (已在零位)", "#064E3B", "#6EE7B7")
            else:
                self._set_status_pill("● 离线仿真 (已在零位)", "#1E3A5F", "#93C5FD")
            self._append_log("ℹ 所有轴已在零位，无需回零")
            self._sync_to_hardware()
            self._update_all_displays()
            return

        order_str = "→".join(f"J{i+1}" for i in HOME_AXIS_ORDER)
        self._append_log(f"↺ 开始逐轴顺序回零 ({order_str}→夹爪, 速度倍率 {self.slider_speed.value()}%)")
        self.home_last_axis = None
        self.home_timer.start()

    def _on_home_tick(self):
        if self.estop_active or not self.home_queue:
            self._stop_homing()
            if not self.estop_active:
                if self.board.connected:
                    self._set_status_pill("● 电机 ON (已逐轴回零)", "#064E3B", "#6EE7B7")
                else:
                    self._set_status_pill("● 离线仿真 (已逐轴回零)", "#1E3A5F", "#93C5FD")
                self._append_log("✅ 逐轴回零完成")
                self._update_all_displays()
            return

        label, q_next, g_next = self.home_queue.pop(0)
        axis_changed = (label != self.home_last_axis)
        if axis_changed:
            self.home_last_axis = label
            self._set_status_pill(f"↺ 逐轴回零中: {label}", "#78350F", "#FDE68A")
            self._append_log(f"  ↳ 正在回零: {label}")

        self.q_curr = q_next
        self.gripper_pct = g_next
        self.slider_grip.blockSignals(True)
        self.slider_grip.setValue(g_next)
        self.slider_grip.blockSignals(False)
        self._sync_to_hardware()

        if axis_changed or (len(self.home_queue) % 2 == 0) or not self.home_queue:
            self._update_all_displays()

        if not self.home_queue:
            self._stop_homing()
            if self.board.connected:
                self._set_status_pill("● 电机 ON (已逐轴回零)", "#064E3B", "#6EE7B7")
            else:
                self._set_status_pill("● 离线仿真 (已逐轴回零)", "#1E3A5F", "#93C5FD")
            self._append_log("✅ 逐轴回零完成")
            self._update_all_displays()

    # ================= 点动与坐标系切换 =================
    def _on_frame_changed(self, mode):
        self.active_frame = mode
        if mode == "Joint":
            labels = [("J1 底座+", "J1 底座-"), ("J2 大臂+", "J2 大臂-"), ("J3 小臂+", "J3 小臂-"),
                      ("J4 腕俯仰+", "J4 腕俯仰-"), ("夹爪开 +", "夹爪合 -")]
        else:
            labels = [("X +", "X -"), ("Y +", "Y -"), ("Z +", "Z -"),
                      ("俯仰 Pitch+", "俯仰 Pitch-"), ("夹爪开 +", "夹爪合 -")]
        for (bp, bm), (lp, lm) in zip(self.jog_buttons, labels):
            bp.setText(lp); bm.setText(lm)
        self._update_all_displays()

    def _tcp_config_path(self) -> str:
        return os.path.join(get_app_config_dir(), "tcp_config.json")

    def _load_tcp_config(self):
        path = self._tcp_config_path()
        if not os.path.exists(path):
            return
        try:
            with open(path, "r", encoding="utf-8") as f:
                cfg = json.load(f)
            self.kin.set_tcp(
                cfg.get("tcp_xyz", [0.0, 0.0, 65.0]),
                cfg.get("tcp_rpy_deg", [0.0, 0.0, 180.0]),
                j4_zero_deg=cfg.get("j4_zero_deg", 90.0),
                name=cfg.get("tcp_name", "tool_gripper"),
            )
            saved_lims = cfg.get("joint_limits")
            if isinstance(saved_lims, list) and len(saved_lims) == NUM_JOINTS:
                schema_ver = int(cfg.get("limits_schema_ver", 1))
                for i in range(NUM_JOINTS):
                    lo, hi = float(saved_lims[i][0]), float(saved_lims[i][1])
                    if i == 0 and schema_ver < 3 and lo >= -125.5 and hi <= 125.5:
                        lo, hi = -180.0, 180.0  # 自动放开旧版 J1 软限位至 ±180°
                    if i == 2 and schema_ver < 2 and hi >= 109.5:
                        hi = 30.0  # 自动迁移旧版未防撞的 J3 上限 110° -> 30°
                    if lo < hi:
                        JOINT_LIMITS[i, 0] = lo
                        JOINT_LIMITS[i, 1] = hi
            else:
                # 兼容旧版 tcp_config.json：按保存的 j4_zero_deg 自动施加 J4 防撞小臂限位
                lo4, hi4 = compute_safe_j4_limits(self.kin.zero_pose_deg[3], max_rel_bend_deg=95.0)
                JOINT_LIMITS[3, 0], JOINT_LIMITS[3, 1] = lo4, hi4
        except Exception:
            pass

    def _save_tcp_config(self):
        path = self._tcp_config_path()
        try:
            with open(path, "w", encoding="utf-8") as f:
                json.dump(self.kin.get_tcp_dict(), f, ensure_ascii=False, indent=2)
            self._append_log(f"💾 已保存工具坐标系 [{self.kin.tcp_name}] -> {path}")
            return True, path
        except Exception as e:
            return False, str(e)

    def _open_tcp_calibration(self):
        if self.tcp_dialog is None:
            self.tcp_dialog = TcpCalibrationDialog(self)
        else:
            self.tcp_dialog.load_from_kin()
        self.tcp_dialog.show()
        self.tcp_dialog.raise_()
        self.tcp_dialog.activateWindow()

    def _set_user_frame(self):
        self.T_user = self.kin.forward_kinematics(self.q_curr)
        self._append_log("⚙ 已将当前末端位姿标定为 User 坐标系")
        self._update_all_displays()

    def _start_jog(self, axis_idx, direction):
        if self.pot_mode:
            QMessageBox.information(self, "电位器接管中", "当前正由外置电位器 (A0~A4) 控制，请先关闭顶部[电位器手轮]开关再使用软件点动。")
            return
        if self.estop_active or self._is_homing() or (self.runner and self.runner.isRunning()):
            return
        self.jog_axis, self.jog_dir = axis_idx, direction
        if self.board.connected and not self.pot_mode:
            self._set_status_pill("● 电机 ON (上位机点动接管)", "#064E3B", "#6EE7B7")
        self._on_jog_tick()
        self.jog_timer.start()

    def _stop_jog(self):
        self.jog_timer.stop()
        self.jog_axis = None

    def _on_jog_tick(self):
        if self.jog_axis is None or self.estop_active:
            return
        if self.jog_axis == 4:
            new_grip = int(np.clip(self.gripper_pct + (4 * self.jog_dir), 0, 100))
            self.gripper_pct = new_grip
            self.slider_grip.blockSignals(True)
            self.slider_grip.setValue(new_grip)
            self.slider_grip.blockSignals(False)
            self._sync_to_hardware()
            self._update_all_displays()
            return

        step = self.spin_step.value() * (self.slider_speed.value() / 50.0) * self.jog_dir
        if self.active_frame == "Joint":
            q_new = self.q_curr.copy()
            lo, hi = JOINT_LIMITS[self.jog_axis, 0], JOINT_LIMITS[self.jog_axis, 1]
            raw_val = q_new[self.jog_axis] + step
            if raw_val < lo or raw_val > hi:
                q_new[self.jog_axis] = np.clip(raw_val, lo, hi)
                self.q_curr = q_new
                self._sync_to_hardware()
                self._update_all_displays()
                self._stop_jog()
                axis_tag = ["J1底座", "J2大臂", "J3小臂", "J4腕俯仰"][self.jog_axis]
                bound_val = hi if raw_val > hi else lo
                self._set_status_pill(f"⚠ 防撞限位拦截: {axis_tag} 已达 {bound_val:.1f}°", "#78350F", "#FDE68A")
                return
            q_new[self.jog_axis] = raw_val
            self.q_curr = q_new
        else:
            d_xyz = [0.0, 0.0, 0.0]
            d_pitch = 0.0
            if self.jog_axis < 3:
                d_xyz[self.jog_axis] = step
            else:
                d_pitch = step
            p_tgt, pitch_tgt = self.kin.apply_frame_jog(self.q_curr, self.active_frame, d_xyz, d_pitch, self.T_user)
            ok, q_sol, msg = self.kin.inverse_kinematics(p_tgt, pitch_tgt, self.q_curr)
            if not ok:
                self._stop_jog()
                self._set_status_pill(f"⚠ 限位拦截: {msg}", "#78350F", "#FDE68A")
                return
            self.q_curr = q_sol
        self._sync_to_hardware()
        self._update_all_displays()

    def _on_gripper_changed(self, val):
        self.gripper_pct = val
        if not self.pot_mode and not self.estop_active and not self._is_homing() and not (self.runner and self.runner.isRunning()):
            self._sync_to_hardware()
            self._update_all_displays()

    def _sync_to_hardware(self):
        if self.board.connected and not self.estop_active and not self.pot_mode:
            self.board.send_joints(self.q_curr, self.gripper_pct)

    # ================= 程序指针 (PP) 与指令插入/运行 =================
    def _find_next_executable_line(self, start_line: int) -> int:
        lines = self.ed_program.toPlainText().splitlines()
        for ln in range(max(1, start_line), len(lines) + 1):
            s = lines[ln - 1].strip()
            if s and not s.startswith("#"):
                return ln
        return max(1, min(start_line, len(lines)))

    def _pp_to_main(self):
        if self.runner and self.runner.isRunning():
            return
        ln = self._find_next_executable_line(1)
        self._on_pp_line_changed(ln, running=False)

    def _pp_to_cursor(self):
        if self.runner and self.runner.isRunning():
            return
        ln = self.ed_program.textCursor().blockNumber() + 1
        self._on_pp_line_changed(ln, running=False)

    def _on_pp_line_changed(self, line_no: int, running: bool = True):
        self.ed_program.set_program_pointer(line_no, running=running, scroll=True)
        self.lbl_pp_badge.setText(f"PP: 第 {line_no} 行")

    def _insert_line(self, text):
        cursor = self.ed_program.textCursor()
        cursor.movePosition(cursor.MoveOperation.EndOfLine)
        if cursor.block().text().strip():
            cursor.insertText("\n" + text)
        else:
            cursor.insertText(text)
        self.ed_program.setTextCursor(cursor)

    def _insert_motion(self, cmd_type):
        spd = self.spin_cmd_speed.value()
        vals = ", ".join(f"{x:.1f}" for x in self.q_curr)
        self._insert_line(f"{cmd_type}({vals}, {spd})")

    def _insert_movl_pose(self):
        spd = self.spin_cmd_speed.value()
        p = self.kin.pose_vector(self.q_curr)
        vals = ", ".join(f"{x:.1f}" for x in p[:4])
        self._insert_line(f"MOVL_POSE({vals}, {spd})")

    def _insert_arduino_cmd(self):
        key = self.combo_arduino_cmd.currentText()
        self._insert_line(self.ARDUINO_TEMPLATES[key])

    def _extract_program_waypoints_xyz(self):
        xyz_list = []
        text = self.ed_program.toPlainText()
        pat_j = re.compile(r"MOV[JL]\s*\(\s*\[?\s*([-+0-9.,\s]+?)(?:\s*\]\s*,|\s*,\s*(?:speed\s*=)?\s*['\"]?v?\d+%?['\"]?|\s*,\s*vmax)?\s*\)")
        pat_p = re.compile(r"MOVL_POSE\s*\(\s*([-+0-9.,\s]+?)(?:,\s*(?:speed\s*=)?\s*['\"]?v?\d+%?['\"]?|,\s*vmax)?\s*\)")
        for line in text.splitlines():
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            mp = pat_p.search(s)
            if mp:
                try:
                    nums = [float(x.strip()) for x in mp.group(1).split(",") if x.strip()]
                    if len(nums) >= 3:
                        xyz_list.append(np.array(nums[:3], dtype=float))
                except Exception:
                    pass
                continue
            mj = pat_j.search(s)
            if mj:
                try:
                    nums = [float(x.strip()) for x in mj.group(1).split(",") if x.strip()]
                    if len(nums) >= NUM_JOINTS:
                        xyz_list.append(self.kin.forward_kinematics(nums[:NUM_JOINTS])[:3, 3])
                except Exception:
                    pass
        return xyz_list

    def _run_program(self, loop=False, custom_code=None, line_offset=0):
        if self.pot_mode:
            self._disable_pot_mode_ui()
        if self._is_homing():
            QMessageBox.information(self, "正在回零", "请等待逐轴回零完成，或点击[停止/急停]中止回零。")
            return
        if self.estop_active:
            QMessageBox.warning(self, "急停锁定", "请先点击[逐轴回零 Home]解除急停状态。")
            return
        if self.runner and self.runner.isRunning():
            if self.runner.is_paused():
                self._toggle_pause()
            return
        self._apply_plc_config(silent=True)
        code = custom_code if custom_code is not None else self.ed_program.toPlainText()
        self.ed_program.set_running_state(True)
        self.btn_pause.setText("⏸ 暂停")

        self.runner = ProgramRunnerThread(
            code, self.kin, self.board, self.plc, self.q_curr, self.gripper_pct,
            get_speed_fn=lambda: self.slider_speed.value(), loop=loop, line_offset=line_offset
        )
        self.runner.pose_updated.connect(self._on_runner_pose)
        self.runner.line_changed.connect(lambda ln: self._on_pp_line_changed(ln, running=True))
        self.runner.log_message.connect(self._append_log)
        self.runner.finished_signal.connect(self._on_runner_finished)
        self._set_status_pill("▶ 程序运行中 (RUNNING)", "#064E3B", "#6EE7B7")
        self.runner.start()

    def _toggle_pause(self):
        if not (self.runner and self.runner.isRunning()):
            return
        if self.runner.is_paused():
            self.runner.set_paused(False)
            self.btn_pause.setText("⏸ 暂停")
            self._set_status_pill("▶ 程序运行中 (RUNNING)", "#064E3B", "#6EE7B7")
            self._append_log("▶ 程序已继续")
        else:
            self.runner.set_paused(True)
            self.btn_pause.setText("▶ 继续")
            self._set_status_pill("⏸ 已暂停 (PAUSED)", "#78350F", "#FDE68A")
            self._append_log("⏸ 程序已暂停")

    def _step_pp_line(self):
        if self._is_homing() or (self.runner and self.runner.isRunning()):
            return
        lines = self.ed_program.toPlainText().splitlines()
        if not lines:
            return
        cur_ln = self._find_next_executable_line(self.ed_program.pp_line)
        line_text = lines[cur_ln - 1].strip()
        if not line_text or line_text.startswith("#"):
            return
        self._on_pp_line_changed(cur_ln, running=True)
        self._step_next_target = self._find_next_executable_line(cur_ln + 1) if cur_ln < len(lines) else self._find_next_executable_line(1)
        self._run_program(loop=False, custom_code=line_text, line_offset=cur_ln - 1)

    def _stop_program(self):
        self._stop_homing()
        if self.runner and self.runner.isRunning():
            self.runner.stop()
            self.runner.wait(500)
        self.ed_program.set_running_state(False)
        self.btn_pause.setText("⏸ 暂停")

    def _on_runner_pose(self, q, grip):
        self.q_curr = q
        self.gripper_pct = grip
        self.slider_grip.blockSignals(True)
        self.slider_grip.setValue(grip)
        self.slider_grip.blockSignals(False)
        self._update_all_displays()

    def _on_runner_finished(self, msg):
        self._append_log(f"--- {msg} ---")
        self.ed_program.set_running_state(False)
        self.btn_pause.setText("⏸ 暂停")
        if hasattr(self, "_step_next_target") and self._step_next_target is not None:
            nxt = self._step_next_target
            self._step_next_target = None
            self._on_pp_line_changed(nxt, running=False)
        if not self.estop_active:
            if self.board.connected:
                self._set_status_pill(f"● 电机 ON ({msg})", "#064E3B", "#6EE7B7")
            else:
                self._set_status_pill(f"● 离线仿真 ({msg})", "#1E3A5F", "#93C5FD")
        self._update_all_displays()

    def _append_log(self, msg):
        self.txt_log.append(f"[{time.strftime('%H:%M:%S')}] {msg}")

    def _save_program(self):
        path, _ = QFileDialog.getSaveFileName(self, "保存机器人程序", "robot_task.rprog", "Robot Program (*.rprog *.py)")
        if path:
            with open(path, "w", encoding="utf-8") as f:
                f.write(self.ed_program.toPlainText())

    def _load_program(self):
        path, _ = QFileDialog.getOpenFileName(self, "加载机器人程序", "", "Robot Program (*.rprog *.py *.txt)")
        if path:
            with open(path, "r", encoding="utf-8") as f:
                self.ed_program.setPlainText(f.read())
            self._pp_to_main()

    def _update_all_displays(self):
        frames, flange_frame = self.kin.forward_kinematics_full(self.q_curr)
        pose = self.kin.pose_vector(self.q_curr)
        self.lbl_pose.setText(
            f"TCP[{self.kin.tcp_name}] | X:{pose[0]:6.1f}  Y:{pose[1]:6.1f}  Z:{pose[2]:6.1f} mm | "
            f"俯仰:{pose[3]:5.1f}°  方位:{pose[4]:5.1f}°"
        )
        j_str = " ".join([f"J{i+1}:{self.q_curr[i]:5.1f}°" for i in range(NUM_JOINTS)])
        self.lbl_joints.setText(f"关节(4轴) | {j_str} | 夹爪开合:{self.gripper_pct}%")
        self.canvas3d.update_scene(
            frames, self.active_frame, self.T_user, self._extract_program_waypoints_xyz(),
            self.gripper_pct, q_deg=self.q_curr, estop=self.estop_active, flange_frame=flange_frame
        )

    def closeEvent(self, event):
        self.pot_poll_timer.stop()
        self._stop_homing()
        self._stop_program()
        self.canvas3d.shutdown()
        self.plc.close()
        self.board.disconnect()
        event.accept()


if __name__ == "__main__":
    fmt = QSurfaceFormat()
    fmt.setVersion(3, 3)
    fmt.setProfile(QSurfaceFormat.CoreProfile)
    fmt.setSamples(4)
    fmt.setDepthBufferSize(24)
    QSurfaceFormat.setDefaultFormat(fmt)

    app = QApplication(sys.argv)
    win = TeachPendantWindow()
    win.show()
    sys.exit(app.exec())
