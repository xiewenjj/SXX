# 07 上位机分层 API（GUI 与协议核的唯一契约）

```
host/gui_app.py      ← Tkinter GUI（只做界面与交互，不含任何 socket/协议代码）
   │  只用下面两个类，且只用列出的方法
host/core.py         ← ArmLink(ACP) + ModbusMaster + PlcBridge + discover()
tools/arm_sim.py     ← 假机械臂（同 ACP + 同 Modbus 从站），无硬件也能跑 GUI
tools/plc_sim.py     ← 假 PLC（Modbus TCP 从站），验证 PlcBridge
```
**规矩**：`gui_app.py` 里不允许出现 `socket`/`struct`/协议字符串。所有网络都在 `core.py`，
GUI 通过回调 + 轮询取数据。这样 CLI、仿真、测试、GUI 共用同一个核。

运行环境：Python **3.8+**，只用标准库（`socket / threading / queue / struct / dataclasses / tkinter`）。
禁止第三方依赖（PyInstaller 打出来的 .exe 才能保持 8 MB 级、免安装）。

---

## class ArmLink

```python
ArmLink(host="192.168.1.66", port=5000, timeout=2.0, on_event=None, on_state=None)
```
* 后台读线程 + 请求/应答配对（应答 = 直到收到 `OK`/`ERR` 行为止；期间的非 `OK/ERR` 行是数据行）。
* `on_event(str_line)`：收到臂主动推的 `EVT`/`TST` 行时调用（在后台线程里，GUI 侧必须自己 marshal 到主线程）。
* `on_state(bool connected, why:str)`：连接状态变化。

| 方法 | 对应 ACP | 返回 |
|---|---|---|
| `connect()/close()/connected:bool` | — | |
| `cmd(line, timeout=None)` | 任意 | `CmdResult(ok, lines, code, text)` |
| `kv(line, key=None)` | 任意 | 把第一条数据行解析成 dict（`key=val` 空格分隔） |
| `hello()` | `HELLO` | dict |
| `status()` | `STA` | `Status` dataclass（字段见下） |
| `net()` | `NET` | dict |
| `servo(on)` | `SERVO 0/1` | bool |
| `estop()` / `estopClear()` | `ESTOP` / `ESTOP CLR` | bool |
| `home()` | `HOME` | bool |
| `setSpeed(pct)` / `setAccel(a)` / `setMode(m)` | `SPEED/ACCEL/MODE` | bool |
| `jog(axis, direction, speed=None, accel=None)` | `JOG a d v` | bool（direction −1/0/1） |
| `moveJ(angles, v=None)` | `JNT ...` | bool；`angles` 5 个 float（度）或 `None` 省略该轴 |
| `moveL(x,y,z,a,v=None)` | `POS ...` | bool |
| `grip(pct)` / `gripClear()` | `GRIP n` / `GRIP CLR` | bool |
| `alarm()` / `alarmClear()` | `ALARM[ CLR]` | dict / bool |
| `logs(n=20)` | `LOG n` | list[dict(seq,ms,level,text)] |
| `ptSave(name=None, angles=None)` | `PT SAVE` | 实际点名 |
| `ptGet(name)` | `PT GET` | dict(name, j=[5], us=[5], v, note) |
| `ptList()` | `PT LIST` | list[str] |
| `ptDelete(name)` / `ptNote(name,text)` | `PT DEL/NOTE` | bool |
| `prgList()` | `PRG LIST` | list[str] |
| `prgGet(name)` | `PRG GET` | str（源码，`\n` 连接） |
| `prgPut(name, text)` | `PRG BEGIN…END.`+`PRG COMMIT` | `(ok, errLine, errText)`；自动分块上传 |
| `prgRun(name=None)/prgPause/prgResume/prgStop/prgStep(n=1)/prgLoad/prgNew/prgDelete` | `PRG *` | bool |
| `prgState()` | `PRG STATE` | dict(st,line,total,instr,waiting) |
| `mbCfg(**kw)` | `MBCFG ...` | dict（不带参数时读，带 `mode/plc/port/period/timeout/unit` 时写） |
| `mbMap(spec=None)` | `MBCFG MAP ...` / `MAP SHOW` | list[str] |
| `mbRead(area, addr, qty)` | `MBRD` | list[int]（抛 `MbError`） |
| `mbWrite(area, addr, vals)` | `MBWR` | bool |
| `plcNeed()` | `PLC NEED` | list[Need] —— `Need(dir="PUSH"/"PULL", zone, start, qty, fc, plcArea, plcAddr0)` |
| `plcPush(zone, start, vals)` | `PLC PUSH` | bool（zone ∈ IN/OUT/W/R/U/EXT，位用 0/1）|
| `plcPull(zone, start, qty)` | `PLC PULL` | list[int] |
| `plcWantWrite()` | `PLCWQ` | list[(plcArea, plcAddr0, [vals])]（非映射地址的原始待办）|
| `plcWriteDone()` | `PLCWQ CLR` | bool |
| `plcStat()` | `PLC STAT` | dict(mode,age,werr,rerr,pend,mapVer) |
| `plcReset()` | `PLC RESET` | bool |
| `sigSet(name, val)` / `sigGet()` | `SIG ...` | bool / dict(di,do,hr) |
| `cfgGet(key=None)` | `CFG` | dict |
| `cfgSet(key, value)` | `CFG k v` | bool |
| `save(what="ALL")` / `reboot()` / `factory()` | `SAVE/REBOOT/FACTORY` | bool |
| `calib(axis, end, us=None)` / `axisDir(a,d)` / `axisRange(a,ang10)` / `axisSpeed(a,v)` | `CALIB/AXIS` | bool |
| `links(L1,L2,L3,shoulderH,baseR)` | `DH ...` | bool |
| `monitor(hz=10, on=True)` | `MON START/STOP` | bool |
| `eventsOn(on=True)` | `EVT ON/OFF` | bool |

`Status` dataclass 字段（与 docs/02 的 `STA` 一一对应）
```python
run, servo, mode, alarm, line, total, prg, pct,
j: list[float],          # 度
cart: list[float],       # x,y,z mm, a 度
us: list[int], t_ms, wdog_ms, plc_age_ms, di: list[int], do: list[int]  # di/do 长度 32
```
异常：`ArmError(code:int, text:str)`（ACP `ERR`）、`MbError(code, text)`（Modbus 层）、`LinkClosed`。

---

## class ModbusMaster（上位机自己当主站连 PLC / 连臂都用它）

```python
ModbusMaster(host, port=502, unit=1, timeout=1.0, mbap_auto=True)
read_coils(a,n) read_discrete_inputs(a,n) read_input_registers(a,n) read_holding_registers(a,n)
write_coil(a,v) write_register(a,v) write_coils(a,vals) write_registers(a,vals)
raw(fc, payload:bytes) -> bytes          # 任意功能码
close()
```
* 标准 MBAP：`tid(2) pid=0 len(2) unit(1) fc ...`；`bit pack` LSB→bit0。
* 异常回码 → 抛 `ModbusException(fc, code)`；超时 → `ModbusTimeout`。
* **地址一律 0 基**；GUI 里显示的 `40011/00021/30005` 用 `mb_addr("HR", 40011) -> 10` 换算（工具函数在 core.py）。

---

## class PlcBridge（`MBCFG MODE HOST` 的搬运工，用户核心需求之一）

```python
PlcBridge(arm: ArmLink, plc: ModbusMaster|None, period=0.05, on_log=None)
start() stop() running:bool
snapshot() -> dict        # {"plcAgeMs":..,"reads":..,"writes":..,"errors":..,"mode":"HOST"}
setFilter(fn)             # fn(kind, area, addr, vals) -> vals|None  None=本帧不搬运
```
每个周期做的事（顺序固定，GUI 的"PLC 桥"页要显示每一步的计数与耗时）：
```
0) NEED 表只在启动 / mapVer 变化 / plcReset() 后重取（plcNeed()）
1) 对每条 dir=PUSH 的描述: 去 PLC 读 (FC01/02/03/04) → arm.plcPush(zone, start, vals)
2) 对每条 dir=PULL 的描述: arm.plcPull(zone, start, qty) → 去 PLC 写 (FC05/06/15/16, 值不变则跳过)
3) arm.plcWantWrite() 非空 → 原样对 PLC 执行 → arm.plcWriteDone()
```
失败必须重试 `mbRetry` 次并把 `errors` 计数上抛给 GUI 显示红条，不允许静默吞掉；
连续 `N_ERR_BLINK=5` 次失败要 `stop()` 并发 `on_log("PLC 桥已停止: ...")`。

## discover(timeout=1.2) -> list[dict]

UDP 广播 `48898`，payload `ARP Discover\r\n`；臂回 `ARP <name> ip=<ip> sn=<sn> port=<5000> ver=<v> mode=<mbmode>`。
返回全部可连设备，GUI 的"搜索"按钮用它。
