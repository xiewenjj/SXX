#!/usr/bin/env python3
"""类 ABB 机械臂上位机 v2.0  (ESP32-S3 + PCA9685 + W5500, Modbus TCP)
只依赖 Python 标准库。运行: python arm_host.py
寄存器定义见 firmware/arm_esp32s3/arm_esp32s3.ino 顶部注释。
"""
import json, math, os, socket, struct, sys, threading, time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

VERSION = '2.0'
R_CMD, R_SPEED, R_MODE, R_PPD, R_TGT, R_PUL = 0, 1, 2, 3, 5, 10
R_STATUS = 20
R_CFG, R_PROG, PT0, PT_REGS, MAX_PTS = 40, 100, 110, 7, 32
RUN, STOP, HOME, ESTOP, RESET, MOVE, LOOP, FOLLOW, MOTOFF = 1, 2, 4, 8, 16, 32, 64, 128, 256
JN = ['J1 底座(CH15)', 'J2 大臂(CH14)', 'J3 小臂(CH13)', 'J4 夹具轴(CH12)', 'J5 俯仰(CH11)']
ST_BITS = ['程序运行', '运动中', '在原点', '急停', 'PLC链路', '跟随', '网线', 'PCA9685', '舵机松开']
ERRS = {0: '无', 2: '程序为空'}
CFG_PATH = os.path.join(os.path.expanduser('~'), '.arm_host.json')
NO_SAVE = {'follow', 'loop', 'motoff'}


def toi(x, d=0):
    try: return int(float(x))
    except (TypeError, ValueError): return d


class MB:
    """极简 Modbus TCP 客户端 (线程安全)"""
    def __init__(self):
        self.sock, self.tid, self.unit, self.lock = None, 0, 1, threading.RLock()

    def connect(self, host, port=502, unit=1, timeout=1.0):
        self.close()
        s = socket.create_connection((host, int(port)), timeout=timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock, self.unit = s, int(unit)

    def close(self):
        s, self.sock = self.sock, None
        try:
            if s: s.close()
        except OSError:
            pass

    @property
    def ok(self):
        return self.sock is not None

    def _rx(self, n):
        buf = b''
        while len(buf) < n:
            c = self.sock.recv(n - len(buf))
            if not c: raise ConnectionError('连接被关闭')
            buf += c
        return buf

    def _txn(self, pdu):
        with self.lock:
            if not self.sock: raise ConnectionError('未连接')
            try:
                self.tid = (self.tid + 1) & 0xFFFF
                self.sock.sendall(struct.pack('>HHHB', self.tid, 0, len(pdu) + 1, self.unit) + pdu)
                h = self._rx(7)
                r = self._rx(struct.unpack('>H', h[4:6])[0] - 1)
            except Exception:
                self.close(); raise
            if r[0] & 0x80: raise IOError('Modbus 异常码 %d' % r[1])
            return r

    def read_regs(self, a, n):
        r = self._txn(struct.pack('>BHH', 3, a, n))
        return list(struct.unpack('>%dH' % n, r[2:2 + 2 * n]))

    def read_big(self, a, n):
        out = []
        while len(out) < n: out += self.read_regs(a + len(out), min(100, n - len(out)))
        return out

    def write_reg(self, a, v):
        self._txn(struct.pack('>BHH', 6, a, v & 0xFFFF))

    def write_regs(self, a, vals):
        vals = [v & 0xFFFF for v in vals]
        for i in range(0, len(vals), 100):
            c = vals[i:i + 100]
            self._txn(struct.pack('>BHHB', 16, a + i, len(c), 2 * len(c)) + struct.pack('>%dH' % len(c), *c))

    def read_coils(self, a, n):
        r = self._txn(struct.pack('>BHH', 1, a, n))
        return [(r[2 + i // 8] >> (i % 8)) & 1 for i in range(n)]


class App:
    L1, L2, L3 = 75, 65, 35        # 示意图连杆长度

    def __init__(self, root):
        self.root = root
        root.title('机械臂上位机 v%s  ESP32-S3 / PCA9685 / W5500' % VERSION)
        self.arm, self.plc = MB(), MB()
        self.want = {'arm': False, 'plc': False}
        self.params = {}
        self.level = 0                 # CMD 中的电平位
        self.st = None
        self.need_sync = False
        self.running = True
        self.bridge_on = False
        self.bstat = ''
        self.auto = True
        self.loading = False
        self.push_job = None
        self.jog = None
        self.v = {}
        self.bcfg = dict(b_rd=0, b_wr=20, b_coil=0, b_ms=50, rd=1, coil=0, wr=1)
        try:
            st = ttk.Style(); st.theme_use('vista' if 'vista' in st.theme_names() else 'clam')
        except tk.TclError:
            pass
        nb = ttk.Notebook(root); nb.pack(fill='both', expand=True)
        self.tabs = {}
        for name in ['连接', '手动/示教器', '脉冲模式', '示教程序', 'PLC 中转', '机械臂作主站', '寄存器/日志']:
            f = ttk.Frame(nb, padding=8); nb.add(f, text=name); self.tabs[name] = f
        self.build_conn(); self.build_manual(); self.build_pulse(); self.build_prog()
        self.build_bridge(); self.build_master(); self.build_log()
        self.status_var = tk.StringVar(value='未连接')
        ttk.Label(root, textvariable=self.status_var, relief='sunken', anchor='w').pack(fill='x')
        self.load_settings()
        for fn in (self.poll_loop, self.bridge_loop, self.reconnect_loop):
            threading.Thread(target=fn, daemon=True).start()
        self.refresh()
        root.protocol('WM_DELETE_WINDOW', self.close)

    # ================= 通用工具 =================
    def var(self, key, val, kind=tk.StringVar):
        self.v[key] = kind(value=val); return self.v[key]

    def entry(self, parent, key, val, r, c, w=9):
        e = ttk.Entry(parent, textvariable=self.var(key, val), width=w)
        e.grid(row=r, column=c, padx=3, pady=3, sticky='w'); return e

    def snap(self, *keys):
        """在主线程读取变量, 再交给后台线程使用"""
        return {k: self.v[k].get() for k in keys}

    def log(self, s):
        def f():
            self.logbox.insert('end', time.strftime('%H:%M:%S ') + s + '\n'); self.logbox.see('end')
        try: self.root.after(0, f)
        except RuntimeError: pass

    def bg(self, fn, *a):
        def run():
            try: fn(*a)
            except Exception as e: self.log('错误: %s' % e)
        threading.Thread(target=run, daemon=True).start()

    # ---- 命令 ----
    def _pulse(self, bit):
        self.arm.write_reg(R_CMD, self.level | bit); time.sleep(0.15)
        self.arm.write_reg(R_CMD, self.level)

    def send_cmd(self, bit):
        self.bg(self._pulse, bit)

    def set_level(self, bit, on):
        self.level = (self.level | bit) if on else (self.level & ~bit)
        self.bg(self.arm.write_reg, R_CMD, self.level)

    # ================= 连接页 =================
    def build_conn(self):
        t = self.tabs['连接']
        for r, (name, k, ip) in enumerate([('机械臂', 'arm', '192.168.1.50'), ('PLC', 'plc', '192.168.1.10')]):
            ttk.Label(t, text=name + ' IP').grid(row=r, column=0, sticky='e')
            self.entry(t, k + '_ip', ip, r, 1, 15)
            ttk.Label(t, text='端口').grid(row=r, column=2); self.entry(t, k + '_port', '502', r, 3, 6)
            ttk.Label(t, text='单元').grid(row=r, column=4); self.entry(t, k + '_unit', '1', r, 5, 4)
            ttk.Button(t, text='连接', command=lambda kk=k: self.connect_click(kk)).grid(row=r, column=6, padx=4)
            ttk.Button(t, text='断开', command=lambda kk=k: self.disconnect_click(kk)).grid(row=r, column=7)
        ttk.Checkbutton(t, text='断线自动重连', variable=self.var('auto', 1, tk.IntVar)).grid(row=2, column=1, sticky='w', pady=6)
        ttk.Label(t, text='机械臂作主站时只需连接机械臂做监控; PLC 中转需两个都连接。\n'
                          '机械臂 IP 默认 192.168.1.50, 可通过串口命令  ip a.b.c.d  修改。',
                  foreground='gray').grid(row=3, column=0, columnspan=8, pady=10, sticky='w')

    def connect_click(self, k):
        s = self.snap(k + '_ip', k + '_port', k + '_unit')
        self.params[k] = (s[k + '_ip'].strip(), toi(s[k + '_port'], 502), toi(s[k + '_unit'], 1))
        self.want[k] = True
        self.bg(self.try_connect, k)

    def disconnect_click(self, k):
        self.want[k] = False
        (self.arm if k == 'arm' else self.plc).close()

    def try_connect(self, k):
        mb = self.arm if k == 'arm' else self.plc
        ip, port, unit = self.params[k]
        mb.connect(ip, port, unit)
        self.log('%s 已连接 %s:%d' % ('机械臂' if k == 'arm' else 'PLC', ip, port))
        if k == 'arm': self.need_sync = True

    def reconnect_loop(self):
        while self.running:
            time.sleep(2)
            if not self.auto: continue
            for k, mb in (('arm', self.arm), ('plc', self.plc)):
                if self.want[k] and not mb.ok and k in self.params:
                    try: self.try_connect(k)
                    except Exception: pass

    # ================= 手动 / 示教器 =================
    def build_manual(self):
        t = self.tabs['手动/示教器']
        left = ttk.Frame(t); left.grid(row=0, column=0, sticky='n')
        right = ttk.Frame(t); right.grid(row=0, column=1, padx=12, sticky='n')
        self.act = []
        for j in range(5):
            ttk.Label(left, text=JN[j], width=16).grid(row=j, column=0, sticky='e')
            b = ttk.Button(left, text='－', width=3); b.grid(row=j, column=1)
            b.bind('<ButtonPress-1>', lambda e, jj=j: self.jog_press(jj, -1)); b.bind('<ButtonRelease-1>', lambda e: self.jog_release())
            tk.Scale(left, from_=0, to=180, resolution=0.5, orient='horizontal', length=260,
                     variable=self.var('tgt%d' % j, 90.0, tk.DoubleVar), command=lambda _x: self.on_slider()).grid(row=j, column=2)
            b = ttk.Button(left, text='＋', width=3); b.grid(row=j, column=3)
            b.bind('<ButtonPress-1>', lambda e, jj=j: self.jog_press(jj, 1)); b.bind('<ButtonRelease-1>', lambda e: self.jog_release())
            a = ttk.Label(left, text='--', width=8, font=('Consolas', 11, 'bold')); a.grid(row=j, column=4); self.act.append(a)
        ttk.Label(left, text='运动速度 %').grid(row=5, column=0, sticky='e')
        tk.Scale(left, from_=1, to=100, orient='horizontal', length=260, variable=self.var('speed', 30, tk.IntVar),
                 command=lambda _x: self.on_speed()).grid(row=5, column=2)
        jf = ttk.LabelFrame(left, text='点动方式'); jf.grid(row=6, column=0, columnspan=5, sticky='ew', pady=6)
        self.var('jog_mode', 'hold', tk.StringVar)
        ttk.Radiobutton(jf, text='按住连续(°/秒)', value='hold', variable=self.v['jog_mode']).grid(row=0, column=0)
        tk.Scale(jf, from_=2, to=60, orient='horizontal', length=120, variable=self.var('jog_rate', 20, tk.IntVar)).grid(row=0, column=1)
        ttk.Radiobutton(jf, text='单击增量(°)', value='step', variable=self.v['jog_mode']).grid(row=0, column=2)
        ttk.Combobox(jf, textvariable=self.var('jog_step', '1'), values=['0.5', '1', '2', '5', '10'], width=5).grid(row=0, column=3)
        cf = ttk.Frame(left); cf.grid(row=7, column=0, columnspan=5, sticky='w')
        ttk.Checkbutton(cf, text='跟随(拖动/点动即运动)', variable=self.var('follow', 0, tk.IntVar), command=self.toggle_follow).pack(side='left', padx=4)
        ttk.Checkbutton(cf, text='循环运行程序', variable=self.var('loop', 0, tk.IntVar),
                        command=lambda: self.set_level(LOOP, self.v['loop'].get())).pack(side='left', padx=4)
        ttk.Checkbutton(cf, text='松开舵机', variable=self.var('motoff', 0, tk.IntVar),
                        command=lambda: self.set_level(MOTOFF, self.v['motoff'].get())).pack(side='left', padx=4)
        bf = ttk.Frame(left); bf.grid(row=8, column=0, columnspan=5, pady=8, sticky='w')
        for txt, fn in [('移动到目标', self.move), ('同步滑块到当前', self.sync_click), ('回零', lambda: self.send_cmd(HOME)),
                        ('停止', lambda: self.send_cmd(STOP)), ('急停', self.estop), ('复位急停', self.reset)]:
            ttk.Button(bf, text=txt, command=fn).pack(side='left', padx=2)
        # 右侧: 状态灯 + 示意图
        lf = ttk.LabelFrame(right, text='状态'); lf.pack(fill='x')
        self.leds = []
        for i, n in enumerate(ST_BITS):
            l = tk.Label(lf, text=n, width=8, bg='#d0d0d0', relief='groove'); l.grid(row=i // 3, column=i % 3, padx=2, pady=2); self.leds.append(l)
        self.cv = tk.Canvas(right, width=320, height=250, bg='white', highlightthickness=1, highlightbackground='#999')
        self.cv.pack(pady=6)
        ttk.Label(right, text='示意图: 实线=实际位置, 虚线=目标位置 (方向以实机为准)', foreground='gray').pack()

    def targets10(self):
        return [int(round(self.v['tgt%d' % j].get() * 10)) for j in range(5)]

    def on_speed(self):
        if self.arm.ok: self.bg(self.arm.write_reg, R_SPEED, self.v['speed'].get())

    def on_slider(self):
        if self.loading: return
        f = self.v.get('follow')
        if f is not None and f.get() and self.push_job is None:
            self.push_job = self.root.after(50, self._do_push)

    def _do_push(self):                # 合并连续拖动, 保证最后一个值一定发出
        self.push_job = None
        if self.arm.ok: self.bg(self.arm.write_regs, R_TGT, self.targets10())

    def sync_vars_from_actual(self):
        """把滑块设为机械臂当前角度, 返回对应寄存器值 (防止开启跟随时突然跳动)"""
        if not self.st: return None
        self.loading = True
        for j in range(5): self.v['tgt%d' % j].set(self.st[4 + j] / 10)
        self.loading = False
        return list(self.st[4:9])

    def sync_click(self):
        ts = self.sync_vars_from_actual()
        if ts: self.bg(self.arm.write_regs, R_TGT, ts)

    def toggle_follow(self):
        on = bool(self.v['follow'].get())
        ts = self.sync_vars_from_actual() if on else None
        self.level = (self.level | FOLLOW) if on else (self.level & ~FOLLOW)
        lv = self.level
        def f():
            if ts: self.arm.write_regs(R_TGT, ts)
            self.arm.write_reg(R_CMD, lv)
        self.bg(f)

    def jog_press(self, j, d):
        if not self.arm.ok: return
        if not self.v['follow'].get():
            self.v['follow'].set(1); self.toggle_follow()
        if self.v['jog_mode'].get() == 'step':
            try: self.jog_apply(j, d * float(self.v['jog_step'].get()))
            except ValueError: pass
        else:
            self.jog = (j, d); self.jog_tick()

    def jog_release(self):
        self.jog = None

    def jog_tick(self):
        if not self.jog: return
        j, d = self.jog
        self.jog_apply(j, d * self.v['jog_rate'].get() * 0.05)
        self.root.after(50, self.jog_tick)

    def jog_apply(self, j, delta):
        var = self.v['tgt%d' % j]
        var.set(round(min(180, max(0, var.get() + delta)), 1))
        self.on_slider()

    def move(self):
        ts = self.targets10()
        def f():
            self.arm.write_reg(R_MODE, 0); self.arm.write_regs(R_TGT, ts); self._pulse(MOVE)
        self.bg(f)

    def estop(self):
        self.level |= ESTOP
        self.bg(self.arm.write_reg, R_CMD, self.level)

    def reset(self):
        self.level &= ~ESTOP
        def f():
            self.arm.write_reg(R_CMD, self.level); time.sleep(0.1); self._pulse(RESET)
        self.bg(f)

    def draw_arm(self):
        c = self.cv; c.delete('all')
        c.create_line(10, 225, 310, 225, fill='#888'); c.create_rectangle(80, 205, 140, 225, fill='#ccc', outline='#888')
        ox, oy = 110, 205
        def chain(a, col, dash):
            j1, j2, j3, j4, j5 = a
            a1 = math.radians(j2); a2 = a1 - math.radians(j3 - 90); a3 = a2 - math.radians(j5 - 90)
            pts = [(ox, oy)]
            for ang, L in ((a1, self.L1), (a2, self.L2), (a3, self.L3)):
                x, y = pts[-1]; pts.append((x + L * math.cos(ang), y - L * math.sin(ang)))
            for p, q in zip(pts, pts[1:]): c.create_line(*p, *q, width=6 if not dash else 2, fill=col, dash=dash, capstyle='round')
            for p in pts: c.create_oval(p[0] - 4, p[1] - 4, p[0] + 4, p[1] + 4, fill='white', outline=col)
        tg = [self.v['tgt%d' % j].get() for j in range(5)]
        chain(tg, '#e08a1e', (4, 3))
        act = [x / 10 for x in self.st[4:9]] if self.st else None
        if act: chain(act, '#2563eb', None)
        # 俯视: J1 底座旋转 (90°=正前方)
        cx, cy, r = 262, 55, 36
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline='#999'); c.create_text(cx, cy + r + 10, text='俯视 J1', fill='#666')
        for a, col, w in ((tg[0], '#e08a1e', 1), (act[0] if act else None, '#2563eb', 3)):
            if a is None: continue
            rad = math.radians(a); c.create_line(cx, cy, cx + r * math.cos(rad), cy - r * math.sin(rad), fill=col, width=w)
        c.create_text(210, 238, anchor='w', fill='#444', text='J4 夹具轴 ' + ('%.1f°' % act[3] if act else '--'))

    # ================= 脉冲模式 =================
    def build_pulse(self):
        t = self.tabs['脉冲模式']
        ttk.Label(t, text='脉冲模式: 角度 = 原点角度 + 脉冲数 / 脉冲当量 (配合“跟随”持续跟踪, 或点“移动一次”)').grid(row=0, column=0, columnspan=4, sticky='w')
        ttk.Label(t, text='脉冲当量(脉冲/度)').grid(row=1, column=0, sticky='e'); self.entry(t, 'ppd', '100', 1, 1)
        for j in range(5):
            ttk.Label(t, text=JN[j]).grid(row=2 + j, column=0, sticky='e'); self.entry(t, 'pul%d' % j, '0', 2 + j, 1, 12)
        ttk.Checkbutton(t, text='高字在前(默认低字在前)', variable=self.var('hi_first', 0, tk.IntVar)).grid(row=7, column=1, sticky='w')
        bf = ttk.Frame(t); bf.grid(row=8, column=0, columnspan=3, pady=6)
        ttk.Button(bf, text='切换脉冲模式并写入', command=self.pulse_write).pack(side='left', padx=3)
        ttk.Button(bf, text='切回角度模式', command=lambda: self.bg(self.arm.write_reg, R_MODE, 0)).pack(side='left', padx=3)
        ttk.Button(bf, text='移动一次', command=lambda: self.send_cmd(MOVE)).pack(side='left', padx=3)

    def pulse_write(self):
        s = self.snap('ppd', 'hi_first', *['pul%d' % j for j in range(5)])
        regs = []
        for j in range(5):
            p = toi(s['pul%d' % j]) & 0xFFFFFFFF
            lo, hi = p & 0xFFFF, p >> 16
            regs += [hi, lo] if s['hi_first'] else [lo, hi]
        def f():
            self.arm.write_reg(R_PPD, toi(s['ppd'], 100)); self.arm.write_regs(R_PUL, regs); self.arm.write_reg(R_MODE, 1)
        self.bg(f)

    # ================= 示教程序 =================
    def build_prog(self):
        t = self.tabs['示教程序']
        cols = ['点', 'J1', 'J2', 'J3', 'J4', 'J5', '速度%', '延时(0.1s)']
        self.tree = ttk.Treeview(t, columns=cols, show='headings', height=10, selectmode='extended')
        for c in cols: self.tree.heading(c, text=c); self.tree.column(c, width=66, anchor='center')
        self.tree.tag_configure('cur', background='#ffe08a')
        self.tree.grid(row=0, column=0, columnspan=4, sticky='nsew')
        self.tree.bind('<<TreeviewSelect>>', self.on_tree_select)
        ttk.Label(t, text='速度%').grid(row=1, column=0, sticky='e'); self.entry(t, 'pt_speed', '30', 1, 1, 5)
        ttk.Label(t, text='延时(0.1s)').grid(row=1, column=2, sticky='e'); self.entry(t, 'pt_delay', '5', 1, 3, 5)
        ttk.Checkbutton(t, text='运行前自动上传并校验', variable=self.var('auto_up', 1, tk.IntVar)).grid(row=2, column=0, columnspan=2, sticky='w')
        btns = [('记录当前位置', self.rec_actual), ('添加滑块位置', self.add_slider), ('修改选中点', self.upd_sel), ('删除选中', self.del_sel),
                ('上移', lambda: self.mv_sel(-1)), ('下移', lambda: self.mv_sel(1)), ('运动到选中点', self.goto_sel), ('运行程序', self.run_prog),
                ('上传到机械臂', lambda: self.bg(self.upload, self.points())), ('从机械臂读回', lambda: self.bg(self.download)),
                ('保存文件', self.save_file), ('载入文件', self.load_file)]
        for i, (txt, fn) in enumerate(btns):
            ttk.Button(t, text=txt, command=fn).grid(row=3 + i // 4, column=i % 4, padx=3, pady=3, sticky='ew')
        ttk.Label(t, text='选中某行会把该点载入滑块, 调整后点“修改选中点”即可编辑。', foreground='gray').grid(row=6, column=0, columnspan=4, sticky='w')

    def renum(self):
        for i, iid in enumerate(self.tree.get_children()):
            v = list(self.tree.item(iid, 'values')); v[0] = i + 1; self.tree.item(iid, values=v)

    def cur_point(self, ang):
        return [0] + ['%.1f' % a for a in ang] + [toi(self.v['pt_speed'].get(), 30), toi(self.v['pt_delay'].get(), 5)]

    def on_tree_select(self, _e):
        s = self.tree.selection()
        if len(s) != 1: return
        v = self.tree.item(s[0], 'values')
        self.loading = True
        for j in range(5): self.v['tgt%d' % j].set(float(v[1 + j]))
        self.loading = False
        self.v['pt_speed'].set(v[6]); self.v['pt_delay'].set(v[7])

    def rec_actual(self):
        if not self.st: return messagebox.showinfo('提示', '尚未连接机械臂')
        self.add_pt([self.st[4 + j] / 10 for j in range(5)])

    def add_slider(self):
        self.add_pt([self.v['tgt%d' % j].get() for j in range(5)])

    def add_pt(self, ang):
        if len(self.tree.get_children()) >= MAX_PTS: return messagebox.showwarning('提示', '最多 %d 个点' % MAX_PTS)
        self.tree.insert('', 'end', values=self.cur_point(ang)); self.renum()

    def upd_sel(self):
        for iid in self.tree.selection():
            self.tree.item(iid, values=self.cur_point([self.v['tgt%d' % j].get() for j in range(5)]))
        self.renum()

    def del_sel(self):
        for iid in self.tree.selection(): self.tree.delete(iid)
        self.renum()

    def mv_sel(self, d):
        for iid in (self.tree.selection() if d < 0 else reversed(self.tree.selection())):
            self.tree.move(iid, '', max(0, self.tree.index(iid) + d))
        self.renum()

    def goto_sel(self):
        if self.tree.selection(): self.move()

    def points(self):
        return [[float(x) for x in self.tree.item(i, 'values')[1:]] for i in self.tree.get_children()]

    @staticmethod
    def prog_regs(pts):
        regs = [len(pts)] + [0] * 9
        for p in pts: regs += [int(round(p[j] * 10)) for j in range(5)] + [int(p[5]), int(p[6])]
        return regs

    def upload(self, pts):
        regs = self.prog_regs(pts)
        self.arm.write_regs(R_PROG, regs)
        ok = self.arm.read_big(R_PROG, len(regs)) == regs
        self.log('已上传 %d 个点, 校验%s' % (len(pts), '通过' if ok else '失败!'))
        return ok

    def run_prog(self):
        pts, auto = self.points(), self.v['auto_up'].get()
        def f():
            if auto and not self.upload(pts): return
            self._pulse(RUN)
        self.bg(f)

    def download(self):
        n = self.arm.read_regs(R_PROG, 1)[0]
        data = self.arm.read_big(PT0, n * PT_REGS) if n else []
        def fill():
            self.tree.delete(*self.tree.get_children())
            for i in range(n):
                d = data[i * PT_REGS:(i + 1) * PT_REGS]
                self.tree.insert('', 'end', values=[0] + ['%.1f' % (x / 10) for x in d[:5]] + d[5:])
            self.renum()
        self.root.after(0, fill)

    def save_file(self):
        fn = filedialog.asksaveasfilename(defaultextension='.json', filetypes=[('JSON', '*.json')])
        if fn:
            with open(fn, 'w') as f: json.dump(self.points(), f)

    def load_file(self):
        fn = filedialog.askopenfilename(filetypes=[('JSON', '*.json')])
        if not fn: return
        try:
            with open(fn) as f: pts = json.load(f)
            self.tree.delete(*self.tree.get_children())
            for p in pts[:MAX_PTS]: self.tree.insert('', 'end', values=[0] + p)
            self.renum()
        except Exception as e:
            messagebox.showerror('错误', '文件格式不对: %s' % e)

    # ================= PLC 中转 =================
    def build_bridge(self):
        t = self.tabs['PLC 中转']
        ttk.Label(t, text='上位机作中间人: PLC 寄存器块 -> 机械臂命令区(0~19); 机械臂状态(20~29) -> PLC').grid(row=0, column=0, columnspan=4, sticky='w')
        rows = [('PLC 读起始地址(20个字, 如 D0)', 'b_rd', '0'), ('PLC 写起始地址(10个字, 如 D20)', 'b_wr', '20'),
                ('PLC 线圈起始(6个: 启动/停止/回零/急停/复位/移动)', 'b_coil', '0'), ('轮询周期 ms', 'b_ms', '50')]
        for i, (txt, k, d) in enumerate(rows):
            ttk.Label(t, text=txt).grid(row=1 + i, column=0, sticky='e'); self.entry(t, k, d, 1 + i, 1)
        for i, (txt, k, d) in enumerate([('读寄存器块', 'b_f_rd', 1), ('读线圈', 'b_f_coil', 0), ('回写状态', 'b_f_wr', 1)]):
            ttk.Checkbutton(t, text=txt, variable=self.var(k, d, tk.IntVar)).grid(row=5, column=i, sticky='w')
        self.bridge_btn = ttk.Button(t, text='开始中转', command=self.toggle_bridge); self.bridge_btn.grid(row=6, column=0, pady=8)
        ttk.Label(t, text='中转运行时会持续覆盖机械臂命令区, 手动页的操作可能被 PLC 值冲掉。', foreground='gray').grid(row=7, column=0, columnspan=4, sticky='w')

    def toggle_bridge(self):
        self.bridge_on = not self.bridge_on
        self.bridge_btn.config(text='停止中转' if self.bridge_on else '开始中转')
        if not self.bridge_on: self.bstat = ''

    def bridge_loop(self):
        while self.running:
            c = self.bcfg
            time.sleep(max(0.02, c['b_ms'] / 1000))
            if not self.bridge_on: continue
            if not (self.arm.ok and self.plc.ok):
                self.bstat = '中转: 等待连接'; continue
            try:
                blk = self.plc.read_regs(c['b_rd'], 20) if c['rd'] else None
                if c['coil']:
                    bits = sum(b << i for i, b in enumerate(self.plc.read_coils(c['b_coil'], 6)))
                    if blk: blk[0] = (blk[0] & ~0x3F) | bits
                    else: self.arm.write_reg(R_CMD, bits)
                if blk: self.arm.write_regs(0, blk)
                if c['wr'] and self.st: self.plc.write_regs(c['b_wr'], list(self.st[:10]))
                self.bstat = '中转: 正常'
            except Exception as e:
                self.bstat = '中转: 错误'; self.log('中转错误: %s' % e); time.sleep(1)

    # ================= 机械臂作主站 =================
    def build_master(self):
        t = self.tabs['机械臂作主站']
        ttk.Label(t, text='让机械臂自己通过 W5500 轮询 PLC (需先连接机械臂再写入配置)').grid(row=0, column=0, columnspan=4, sticky='w')
        rows = [('PLC IP', 'm_ip', '192.168.1.10'), ('PLC 端口', 'm_port', '502'), ('单元号', 'm_unit', '1'),
                ('轮询周期 ms', 'm_ms', '50'), ('读 PLC 起始地址(D)', 'm_rd', '0'), ('写 PLC 起始地址(D)', 'm_wr', '20'),
                ('线圈起始地址(M)', 'm_coil', '0')]
        for i, (txt, k, d) in enumerate(rows):
            ttk.Label(t, text=txt).grid(row=1 + i, column=0, sticky='e'); self.entry(t, k, d, 1 + i, 1, 15)
        for i, (txt, k, d) in enumerate([('启用主站', 'm_f0', 1), ('读寄存器块', 'm_f1', 1), ('读线圈(M)', 'm_f2', 0), ('回写状态', 'm_f3', 1)]):
            ttk.Checkbutton(t, text=txt, variable=self.var(k, d, tk.IntVar)).grid(row=8, column=i, sticky='w')
        bf = ttk.Frame(t); bf.grid(row=9, column=0, columnspan=4, pady=8)
        ttk.Button(bf, text='写入配置', command=lambda: self.master_write(False)).pack(side='left', padx=3)
        ttk.Button(bf, text='写入并保存到Flash', command=lambda: self.master_write(True)).pack(side='left', padx=3)
        ttk.Button(bf, text='读取当前配置', command=lambda: self.bg(self.master_read)).pack(side='left', padx=3)

    def master_write(self, save):
        s = self.snap('m_ip', 'm_port', 'm_unit', 'm_ms', 'm_rd', 'm_wr', 'm_coil', *['m_f%d' % i for i in range(4)])
        try: ip = [int(x) for x in s['m_ip'].strip().split('.')]; assert len(ip) == 4 and all(0 <= x < 256 for x in ip)
        except Exception: return messagebox.showerror('错误', 'PLC IP 格式不对')
        fl = sum(toi(s['m_f%d' % i]) << i for i in range(4))
        regs = [fl] + ip + [toi(s['m_port'], 502), toi(s['m_unit'], 1), toi(s['m_ms'], 50), toi(s['m_rd']), toi(s['m_wr'], 20), toi(s['m_coil'])]
        def f():
            self.arm.write_regs(R_CFG, regs)
            if save: self.arm.write_reg(R_CFG + 12, 1)
            self.log('主站配置已写入' + (' 并保存' if save else ''))
        self.bg(f)

    def master_read(self):
        r = self.arm.read_regs(R_CFG, 14)
        def fill():
            self.v['m_ip'].set('.'.join(str(x) for x in r[1:5])); self.v['m_port'].set(r[5]); self.v['m_unit'].set(r[6])
            self.v['m_ms'].set(r[7]); self.v['m_rd'].set(r[8]); self.v['m_wr'].set(r[9]); self.v['m_coil'].set(r[10])
            for i in range(4): self.v['m_f%d' % i].set((r[0] >> i) & 1)
        self.root.after(0, fill)

    # ================= 寄存器 / 日志 =================
    def build_log(self):
        t = self.tabs['寄存器/日志']
        ttk.Label(t, text='目标').grid(row=0, column=0)
        ttk.Combobox(t, textvariable=self.var('raw_t', 'arm'), values=['arm', 'plc'], width=5).grid(row=0, column=1)
        ttk.Label(t, text='地址').grid(row=0, column=2); self.entry(t, 'raw_a', '0', 0, 3, 6)
        ttk.Label(t, text='数量/值').grid(row=0, column=4); self.entry(t, 'raw_n', '10', 0, 5, 8)
        ttk.Button(t, text='读', command=lambda: self.raw('r')).grid(row=0, column=6)
        ttk.Button(t, text='写', command=lambda: self.raw('w')).grid(row=0, column=7)
        self.logbox = tk.Text(t, height=18, width=84); self.logbox.grid(row=1, column=0, columnspan=8, pady=6)

    def raw(self, op):
        s = self.snap('raw_t', 'raw_a', 'raw_n')
        mb, a, n = (self.arm if s['raw_t'] == 'arm' else self.plc), toi(s['raw_a']), toi(s['raw_n'], 1)
        def f():
            if op == 'r': self.log('%s[%d..] = %s' % (s['raw_t'], a, mb.read_big(a, max(1, n))))
            else: mb.write_reg(a, n); self.log('已写 %s[%d] = %d' % (s['raw_t'], a, n))
        self.bg(f)

    # ================= 状态轮询 / 刷新 =================
    def poll_loop(self):
        while self.running:
            try:
                if self.arm.ok:
                    self.st = self.arm.read_regs(R_STATUS, 10)
                    if self.need_sync:
                        self.need_sync = False
                        r = self.arm.read_regs(0, 10)
                        self.root.after(0, self.apply_sync, r)
                else:
                    self.st = None
            except Exception:
                self.st = None
            time.sleep(0.1)

    def apply_sync(self, r):
        """连接后: 把界面同步成机械臂当前状态, 避免误动作"""
        self.sync_click()
        if 1 <= r[R_SPEED] <= 100: self.v['speed'].set(r[R_SPEED])
        self.level = r[R_CMD] & (ESTOP | LOOP | FOLLOW | MOTOFF)
        self.v['follow'].set(1 if self.level & FOLLOW else 0)
        self.v['loop'].set(1 if self.level & LOOP else 0)
        self.v['motoff'].set(1 if self.level & MOTOFF else 0)

    def refresh(self):
        self.auto = bool(self.v['auto'].get())
        v = self.v
        self.bcfg = dict(b_rd=toi(v['b_rd'].get()), b_wr=toi(v['b_wr'].get(), 20), b_coil=toi(v['b_coil'].get()),
                         b_ms=max(20, toi(v['b_ms'].get(), 50)), rd=toi(v['b_f_rd'].get()), coil=toi(v['b_f_coil'].get()), wr=toi(v['b_f_wr'].get()))
        st = self.st
        for i, l in enumerate(self.leds):
            l.config(bg='#3cb371' if st and (st[0] >> i) & 1 else '#d0d0d0')
        for j in range(5): self.act[j].config(text='%.1f°' % (st[4 + j] / 10) if st else '--')
        self.draw_arm()
        for iid in self.tree.get_children(): self.tree.item(iid, tags=())
        kids = self.tree.get_children()
        if st and st[0] & 1 and st[2] < len(kids): self.tree.item(kids[st[2]], tags=('cur',))
        if st:
            self.status_var.set('机械臂已连接 | 错误: %s | 步 %d/%d | PLC: %s %s' % (
                ERRS.get(st[1], st[1]), st[2], st[3], '已连接' if self.plc.ok else '未连接', self.bstat))
        else:
            self.status_var.set('机械臂未连接 %s' % ('(自动重连中)' if self.auto and self.want['arm'] else ''))
        self.root.after(150, self.refresh)

    # ================= 设置保存 =================
    def load_settings(self):
        try:
            with open(CFG_PATH) as f: d = json.load(f)
        except Exception:
            return
        for k, val in d.get('v', {}).items():
            if k in self.v and k not in NO_SAVE and not k.startswith('tgt'):
                try: self.v[k].set(val)
                except tk.TclError: pass
        for p in d.get('points', [])[:MAX_PTS]:
            try: self.tree.insert('', 'end', values=[0] + p)
            except tk.TclError: pass
        self.renum()

    def save_settings(self):
        try:
            d = {'v': {k: x.get() for k, x in self.v.items() if k not in NO_SAVE and not k.startswith('tgt')}, 'points': self.points()}
            with open(CFG_PATH, 'w') as f: json.dump(d, f, ensure_ascii=False)
        except Exception:
            pass

    def close(self):
        self.running = False; self.save_settings(); self.arm.close(); self.plc.close(); self.root.destroy()


if __name__ == '__main__':
    if sys.platform == 'win32':
        try:
            import ctypes; ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass
    r = tk.Tk(); App(r); r.mainloop()
