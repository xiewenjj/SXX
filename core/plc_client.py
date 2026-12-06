# host/core/plc_client.py
import threading
from pymodbus.client import ModbusTcpClient
from pymodbus.exceptions import ModbusException


class PLCClient:
    def __init__(self, ip: str, port: int = 502):
        self._ip   = ip
        self._port = port
        self._client = ModbusTcpClient(ip, port=port)
        self._lock   = threading.Lock()
        self.connected = False

    # ── 连接管理 ──────────────────────────────────────
    def connect(self) -> bool:
        with self._lock:
            try:
                self.connected = self._client.connect()
            except Exception:
                self.connected = Falsereturn self.connected

    def disconnect(self):
        with self._lock:
            try:
                self._client.close()
            except Exception:
                pass
            self.connected = False

    # ── 读离散输入（DI，只读）────────────────────────
    def read_di(self, address: int) -> bool | None:
        with self._lock:
            if not self.connected:
                return None
            try:
                r = self._client.read_discrete_inputs(address, count=1)
                if r is None or r.isError():
                    return None
                return bool(r.bits[0])
            except ModbusException:
                return None

    # ── 读线圈（DO，可读写）──────────────────────────
    def read_coil(self, address: int) -> bool | None:
        with self._lock:
            if not self.connected:
                return None
            try:
                r = self._client.read_coils(address, count=1)
                if r is None or r.isError():
                    return None
                return bool(r.bits[0])
            except ModbusException:
                return None

    def write_coil(self, address: int, value: bool) -> bool:
        with self._lock:
            if not self.connected:
                return False
            try:
                r = self._client.write_coil(address, value)
                return r is not None and not r.isError()
            except ModbusException:
                return False

    # ── 读保持寄存器 ──────────────────────────────────
    def read_register(self, address: int) -> int | None:
        with self._lock:
            if not self.connected:
                return None
            try:
                r = self._client.read_holding_registers(address, count=1)
                if r is None or r.isError():
                    return None
                return int(r.registers[0])
            except ModbusException:
                return None

    def write_register(self, address: int, value: int) -> bool:
        with self._lock:
            if not self.connected:
                return False
            try:
                r = self._client.write_register(address, int(value))
                return r is not None and not r.isError()
            except ModbusException:
                return False

    # ── 批量读线圈（IO 监控用）───────────────────────
    def read_coils_batch(self, start: int, count: int) -> list[bool] | None:
        with self._lock:
            if not self.connected:
                return None
            try:
                r = self._client.read_coils(start, count=count)
                if r is None or r.isError():
                    return None
                return [bool(r.bits[i]) for i in range(count)]
            except ModbusException:
                return None

    def read_di_batch(self, start: int, count: int) -> list[bool] | None:
        with self._lock:
            if not self.connected:
                return None
            try:
                r = self._client.read_discrete_inputs(start, count=count)
                if r is None or r.isError():
                    return None
                return [bool(r.bits[i]) for i in range(count)]
            except ModbusException:
                return None
