# host/config.py — 全局配置

# ── 机器人（ESP32-S3）──
ROBOT_IP   = "192.168.1.100"
ROBOT_PORT = 8080

# ── PLC（Modbus TCP）──
PLC_IP   = "192.168.1.200"
PLC_PORT = 502

# ── 轴 → PCA9685 通道映射 ──
AXIS_CHANNELS = {
    "J1":   15,
    "J2":   14,
    "J3":   13,
    "J4":   12,
    "GRIP": 11,
}

# ── 软件限位（度）──
AXIS_LIMITS = {
    "J1":   (-90, 90),
    "J2":   (-90, 90),
    "J3":   (-90, 90),
    "J4":   (-90, 90),
    "GRIP": (0,   90),
}

# ── 舵机脉宽（μs）──
SERVO_PWM = {
    "min_pulse": 500,
    "max_pulse": 2500,
    "freq":      50,
}

# ── 轮询间隔（毫秒）──
POLL_INTERVAL_MS   = 500
IO_REFRESH_MS      = 500
STATE_LABEL_MS      = 250

# ── 默认速度 ──
DEFAULT_SPEED = 30
