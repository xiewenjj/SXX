/* ABB5-S3 内嵌示教盒：原生 JS(ES2016 保守子集)、无外链无依赖
   单 WebSocket + 串行队列(400ms 超时/重发一次) + 7 页 UI
   契约：docs/02(协议) docs/03(点表) docs/04(示教语法) */
(function () {
'use strict';

var TMO = 400;            /* 单命令在途超时（固件 WS 串行处理，必须短） */
var GUARD = 3000;         /* 乐观反馈的确认窗口 */
var PACE = 8;             /* 连续发送最小间隔，保护固件 RX 缓冲 */
var BACKOFF_MAX = 5000;   /* 重连指数退避上限 */
var MAXQ = 80;
var AX = ['J1 底座', 'J2 大臂', 'J3 小臂', 'J4 俯仰', 'J5 夹具'];
var ERRZ = {
  10: '未就绪：网络/初始化未完成，稍后再试',
  20: '急停有效：先「急停复位」',
  21: '逆解失败：无解或奇异位形（改目标或改用 MOVEJ）',
  22: '越限：关节角/工作空间超出软限位',
  30: '示教程序语法错误（见 line=）',
  31: '程序未装载：先 PRG LOAD 或 PRG RUN 带名字',
  32: '点位不存在',
  40: 'Modbus 超时：PLC 无应答（查网线/IP/从站号）',
  41: 'Modbus 异常码（见 ex=）：地址或值不合法',
  42: '模式不匹配：该命令只在 HOST 主站模式有效',
  50: '配置被锁：运行中禁止写配置，先停止程序',
  60: '舵机未使能：先按「使能 ON」',
  90: '内部错误：可重启控制器'
};
var ALARMZ = {
  0: '无', 1: '急停', 2: '越限', 3: '未到位超时', 4: '逆解失败', 5: '通讯看门狗',
  10: 'MBAP 帧长错', 11: '功能码不支持', 12: 'Modbus 地址非法', 13: 'Modbus 值非法',
  14: 'PLC 无应答', 15: '网关失败', 20: '程序语法', 21: '程序空', 22: '等 PLC 超时',
  30: 'PCA9685 掉线', 31: 'W5500 复位失败', 32: '存储失败'
};
/* A 表习惯地址基址（docs/03），仅用于显示 */
var ZONE = { IN: ['00101', '线圈'], OUT: ['00201', '线圈'], W: ['40040', '保持'],
  R: ['40056', '保持'], U: ['40072', '保持'], EXT: ['30041', '输入'] };

/* ---- 小工具 ---- */
function $(id) { return document.getElementById(id); }
function now() { return (window.performance && performance.now) ? performance.now() : +new Date(); }
function el(t, c, x) { var e = document.createElement(t); if (c) e.className = c; if (x !== undefined) e.textContent = x; return e; }
function esc(s) { return String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;'); }
function num(v, d) { var n = parseFloat(v); return isNaN(n) ? d : n; }
function fx(v, d) { return (v === null || v === undefined || isNaN(v)) ? '-' : v.toFixed(d); }
function kv(s, out) {                /* 'a=1 b="2 3"' -> {a:'1',b:'2 3'} */
  out = out || {};
  var re = /([A-Za-z_][A-Za-z0-9_]*)=(?:"([^"]*)"|(\S+))/g, m;
  while ((m = re.exec(s))) out[m[1]] = (m[2] !== undefined) ? m[2] : m[3];
  return out;
}
function csv(s) { return (s === undefined || s === null || s === '') ? [] : String(s).split(','); }
function bitsOf(s) {                 /* '0101…' 32 位串，最左 = IN0 */
  var a = [], i;
  for (i = 0; s && i < s.length && i < 32; i++) a.push(s.charAt(i) === '1' ? 1 : 0);
  return a;
}
function hexBits(v) {                /* 0x0003，bit0 = IN0 */
  var n = parseInt(v, 16), a = [], i;
  if (isNaN(n)) n = parseInt(v, 10);
  if (isNaN(n)) n = 0;
  for (i = 0; i < 32; i++) a.push(((n >>> i) & 1));
  return a;
}
function bits2hex(a) {
  var v = 0, i;
  if (!a) return '0x0';
  for (i = 0; i < 32; i++) if (a[i]) v += Math.pow(2, i);
  return '0x' + v.toString(16).toUpperCase();
}
function errObj(code, msg) { return { code: code, text: msg, zh: ERRZ[code] || msg }; }
function zhErr(e) {
  if (!e) return '未知错误';
  if (e.code) return 'ERR ' + e.code + ' — ' + (ERRZ[e.code] || e.text || '');
  return e.text || e.message || String(e);
}
function toast(kind, title, msg, ms) {
  var box = $('toasts'), t = el('div', 'toast ' + (kind || ''));
  t.appendChild(el('b', null, title));
  t.appendChild(el('span', null, msg));
  box.appendChild(t);
  while (box.childNodes.length > 5) box.removeChild(box.firstChild);
  setTimeout(function () { if (t.parentNode) t.parentNode.removeChild(t); }, ms || 2600);
}

/* ---- WebSocket 命令队列 ---- */
var ws = null, wsReady = false, sock = 0, backoff = 1000, rtimer = null;
var Q = [], cur = null, tmr = null, lastTx = 0, rxTst = 0, nSent = 0, nGot = 0;
var rttAvg = 0, rttN = 0, monOn = false;

function wsUrl() { return 'ws://' + (location.host || '192.168.1.66') + '/ws'; }
function connect() {
  if (rtimer) { clearTimeout(rtimer); rtimer = null; }
  if (ws) { try { ws.onclose = null; ws.onmessage = null; ws.close(); } catch (e) {} ws = null; }
  setLamp('warn', '连接中…');
  if (!('WebSocket' in window)) { setLamp('err', '浏览器不支持 WebSocket'); return; }
  var my = new WebSocket(wsUrl()), mine = ++sock;
  my.onopen = function () {
    if (mine !== sock) return;
    ws = my; wsReady = true; backoff = 1000;
    setLamp('on', '在线 ' + wsUrl());
    boot();
  };
  my.onmessage = function (ev) { if (mine === sock) onData(ev.data); };
  my.onerror = function () { if (mine === sock) setLamp('err', 'WS 错误'); };
  my.onclose = function () {
    if (mine !== sock) return;
    wsReady = false; ws = null; monOn = false; rxTst = 0;
    abortQueue('链路断开');
    setLamp('err', '断开 · ' + (backoff / 1000) + 's 后重连');
    rtimer = setTimeout(connect, backoff);
    backoff = Math.min(backoff * 2, BACKOFF_MAX);
  };
}
function setLamp(cls, txt) {
  $('lamp').className = 'lamp ' + (cls || '');
  $('fState').textContent = '链路 ' + txt;
}
function onData(buf) {
  var parts = String(buf).split('\n'), i;
  for (i = 0; i < parts.length; i++) {
    var ln = parts[i].replace(/\r$/, '');
    if (ln.length) onLine(ln);
  }
}
function wsSend(line) {
  if (!ws || !wsReady) return false;
  try { ws.send(line + '\r\n'); lastTx = now(); nSent++; return true; }
  catch (e) { toast('er', '发送失败', String(e), 3000); return false; }
}
function mkItem(line, wait) {
  var it = { line: line, wait: wait, tries: 0, lines: [], term: '', t0: 0, done: false };
  it.p = new Promise(function (res, rej) { it.res = res; it.rej = rej; });
  return it;
}
function enqueue(line, wait, hi) {
  if (!wsReady) return Promise.reject(errObj(0, '链路未连接（页面会自动重连）'));
  var it = mkItem(line, wait);
  if (hi) Q.unshift(it); else Q.push(it);
  while (Q.length > MAXQ) { var d = Q.shift(); if (d !== it) d.rej(errObj(0, '队列溢出，命令被丢弃')); }
  updFoot();                                      /* 队列深度立刻可见 */
  pump();
  return it.p;
}
function cmd(line, hi) { return enqueue(line, true, hi); }
function ncmd(line) { return enqueue(line, false, false); }
function pump() {
  if (cur || !wsReady || !Q.length) return;
  var gap = PACE - (now() - lastTx);
  if (gap > 0) { setTimeout(pump, gap); return; }
  var it = cur = Q.shift();
  it.t0 = now();
  feed('tx', it.line);
  if (!wsSend(it.line)) { cur = null; it.rej(errObj(0, '发送失败（链路已断）')); return; }
  if (cur !== it) return;                    /* 应答已在 send 回调里同步走完 */
  if (!it.wait) {
    cur = null; it.done = true; it.res(it.lines);
    updFoot(); pump(); return;
  }
  clearTimeout(tmr); tmr = setTimeout(onTmo, TMO);
  updFoot();
}
function onTmo() {
  if (!cur) return;
  if (cur.tries < 1) {
    cur.tries++; cur.lines = [];
    feed('sys', '400ms 无应答，重发 1 次: ' + cur.line);
    if (!wsSend(cur.line)) { failCur(errObj(0, '发送失败')); return; }
    tmr = setTimeout(onTmo, TMO); return;
  }
  if (cur.lines.length) {                       /* 拿到数据行但没等到 OK：按完成处理 */
    var it = cur; cur = null; clearTimeout(tmr); it.res(it.lines); updFoot(); pump(); return;
  }
  failCur(errObj(0, '应答超时（400ms × 2 次）'));
}
function failCur(e) {
  var it = cur; cur = null; clearTimeout(tmr);
  if (it) it.rej(e);
  updFoot(); pump();
}
function abortQueue(why) {
  clearTimeout(tmr);
  if (cur) { var a = cur; cur = null; a.rej(errObj(0, why)); }
  while (Q.length) Q.shift().rej(errObj(0, why));
  updFoot();
}
function finish(ok, s) {
  clearTimeout(tmr);
  var it = cur;
  if (!it) { updFoot(); pump(); return; }      /* 无在途命令时的收尾行，忽略 */
  cur = null; it.term = s; nGot++;
  var dt = now() - it.t0;                       /* RTT 滚动平均（EWMA） */
  rttN++;
  rttAvg = rttN <= 3 ? dt : rttAvg * 0.8 + dt * 0.2;
  if (ok) it.res(it.lines.length ? it.lines : [s]);
  else it.rej(parseErr(s));
  updFoot(); pump();
}
function parseErr(s) {
  var m = /^ERR\s+(\d+)\s*(.*)$/.exec(s);
  if (!m) return errObj(0, s);
  var o = errObj(parseInt(m[1], 10), m[2]);
  kv(m[2], o);
  return o;
}
/* 动作封装：乐观反馈 + ERR 中文化 + 可选 3 秒 TST 确认 */
function act(line, o) {
  o = o || {};
  if (o.btn) o.btn.classList.add('busy');
  if (o.optimistic) { try { o.optimistic(); } catch (e) {} }
  cmd(line, !!o.hi).then(function (ls) {
    if (o.btn) o.btn.classList.remove('busy');
    if (!o.quiet) toast('ok', '完成', o.human || line, 1400);
    if (o.then) { try { o.then(ls); } catch (e2) { feed('sys', '渲染异常: ' + e2); } }
    if (o.expect) guard(o.expect, o.human || line);
  }, function (e) {
    if (o.btn) o.btn.classList.remove('busy');
    toast('er', '命令失败', (o.human || line) + '\n' + zhErr(e), 5200);
    if (o.rollback) o.rollback();
  });
}
function guard(pred, human) {
  var t0 = now();
  var iv = setInterval(function () {
    if (pred()) { clearInterval(iv); return; }
    if (document.hidden) { t0 = now(); return; }
    if (now() - t0 > GUARD) {
      clearInterval(iv);
      toast('wn', '3 秒内状态未确认', human + '\n命令已发出，但 TST 里没看到预期变化（可能被固件拒绝/未推送）', 5000);
    }
  }, 500);
}

/* ---- 应答行分发 ---- */
function onLine(s) {
  var sp = s.indexOf(' '), tag = sp < 0 ? s : s.slice(0, sp), rest = sp < 0 ? '' : s.slice(sp + 1);
  if (/^L\d+\s/.test(s)) tag = 'L';
  if (/^[a-z_]/.test(s) || /^[a-z_][a-z0-9_]*=/.test(s)) { feedCont(s); applyStatus(s); return; }
  if (cur && tag !== 'TST' && tag !== 'EVT') cur.lines.push(s);
  feedClass(tag, s);
  /* ==ACP-TAGS-BEGIN== */
  switch (tag) {
    case 'TST': case 'STA': applyStatus(rest); break;
    case 'EVT': onEvt(rest); break;
    case 'INFO': onInfo(rest); break;
    case 'NET': onNet(rest); break;
    case 'RUN': if (!cur) onPrgState(rest); break;
    case 'ALARM': if (!cur) onAlarmLine(rest); break;
    case 'SIGS': onSig(rest); break;
    case 'PTN': onPtn(rest); break;
    case 'PT': onPtLine(rest); break;
    case 'PRGS': onPrgs(rest); break;
    case 'L': break;                      /* PRG GET 的源码行，随应答一起取回 */
    case 'MBCFG': onMbCfg(rest); break;
    case 'MBRD': onMbRd(rest); break;
    case 'PLCSTAT': onPlcStat(rest); break;
    case 'PLCWQ': showPlc('PLC 待办  ' + rest); break;
    case 'NEED': showPlc('NEED  ' + rest); break;
    case 'PULL': onPull(rest); break;
    case 'CFGK': onCfgk(rest); break;
    case 'CFGV': toast('ok', 'CFG', rest, 2600); break;
    case 'GRIP': showPlc('GRIP ' + rest); onGripLine(rest); break;
    case 'LOGT': showPlc('LOG  ' + rest); break;
    case 'LOG': break;
    case 'OK': finish(true, s); break;
    case 'ERR': finish(false, s); break;
    default: break;                        /* 必须容忍非应答行 */
  }
  /* ==ACP-TAGS-END== */
}

/* ---- 状态解析 ---- */
var st = { run: '-', servo: null, mode: '-', alarm: '0', line: 0, total: 0, prg: '-', pct: 0,
  j: [null, null, null, null, null], tgt: [null, null, null, null, null],
  cart: [null, null, null, null], us: [null, null, null, null, null],
  t: null, wdog: null, plcAge: null, di: [], doo: [] };
var pending = null, dirty = true, info = {}, netip = '', tiles = [], lastLineTs = 0;

function applyStatus(s) {
  var o = kv(s), k;
  if (o.run !== undefined) pending = {};        /* run= 开头 = 新记录 */
  if (!pending) pending = {};
  for (k in o) if (o.hasOwnProperty(k)) pending[k] = o[k];
  commit();
  dirty = true;
}
function commit() {
  var o = pending, i, a;
  if (!o) return;
  if (o.run !== undefined) st.run = o.run;
  if (o.servo !== undefined) st.servo = num(o.servo, 0);
  if (o.mode !== undefined) st.mode = o.mode;
  if (o.alarm !== undefined) { st.alarm = String(o.alarm); if (st.alarm === '0') hideAlarm(); }
  if (o.line !== undefined) {
    a = String(o.line).split('/');
    if (num(a[0], 0) !== st.line) {
      lastLineTs = now();                                  /* 行号动了 = 没卡 */
      prgWait.instr = ''; prgWait.wait = '';               /* 上一条 WAIT 已结束 */
    }
    st.line = num(a[0], 0); st.total = num(a[1], 0);
  }
  if (o.prg !== undefined) st.prg = o.prg;
  if (o.pct !== undefined) st.pct = num(o.pct, 0);
  if (o.j) { a = csv(o.j); for (i = 0; i < 5; i++) st.j[i] = num(a[i], null); }
  if (o.cart) { a = csv(o.cart); for (i = 0; i < 4; i++) st.cart[i] = num(a[i], null); }
  if (o.us) { a = csv(o.us); for (i = 0; i < 5; i++) st.us[i] = num(a[i], null); }
  if (o.t !== undefined) st.t = num(o.t, 0);
  if (o.wdog !== undefined) st.wdog = num(o.wdog, null);
  if (o.plcAge !== undefined) st.plcAge = num(o.plcAge, null);
  if (o.di) st.di = bitsOf(o.di);
  if (o.do) st.doo = bitsOf(o.do);
}
function locked() { return st.run === 'ESTOP' || st.run === 'ALARM'; }
function onInfo(rest) {
  var o = kv(rest, info);
  $('devName').textContent = (o.arm || 'ABB5S3') + ' 在线';
  $('devMeta').textContent = 'arm=' + (o.arm || '-') + ' ver=' + (o.ver || '-') +
    ' sn=' + (o.sn || '-') + ' build=' + (o.build || '-');
}
function onNet(rest) {
  var o = kv(rest);
  netip = o.ip || '';
  $('ipBox').textContent = 'ip=' + (o.ip || '-') + ' link=' + (o.link || '-') +
    ' dhcp=' + (o.dhcp || '-') + ' mbm=' + (o.mbm || '-');
}
function onEvt(rest) {
  var o = kv(rest);
  var bad = o.code && o.code !== '0';
  feed('pu', 'EVT ' + rest);
  toast(bad ? 'er' : 'wn', bad ? '臂报警事件' : '臂事件', (o.text || rest) + (bad ? '\n' + (ALARMZ[o.code] || '') : ''), 5000);
  if (bad) showAlarm(o.code, o.text || '');
  else hideAlarm();
}
function onAlarmLine(rest) {
  if (/^none/.test(rest)) { hideAlarm(); return; }
  var o = kv(rest);
  showAlarm(o.code, o.text || '');
}
function showAlarm(code, text) {
  var b = $('alarmBar');
  b.className = '';
  b.innerHTML = '<b>报警 code=' + esc(code) + '</b> ' + esc(ALARMZ[code] || '见 docs/03 错误码表') +
    '  <span class="mono">' + esc(text) + '</span>';
  var btn = el('button', 'b-sm b-wn', '消警 ALARM CLR');
  btn.onclick = function () { act('ALARM CLR', { human: '消警', then: hideAlarm }); };
  b.appendChild(btn);
  dirty = true;
}
function hideAlarm() { $('alarmBar').className = 'hide'; }

/* ---- 总览渲染 ---- */
function buildOv() {
  var g = $('ovJoints');
  g.innerHTML = ''; tiles = [];
  for (var i = 0; i < 5; i++) {
    var d = el('div', 'big');
    d.appendChild(el('u', null, AX[i]));
    var v = el('i', null, '-');
    var m = el('span', 'tag', '目标 - / - us');
    d.appendChild(v); d.appendChild(m);
    g.appendChild(d);
    tiles.push({ cur: v, meta: m });
  }
}
function renderOv() {
  var i, b;
  var rc = st.run === 'RUN' ? 'ok' : (st.run === 'ESTOP' || st.run === 'ALARM') ? 'er'
    : (st.run === 'IDLE' ? '' : 'wn');
  $('ovRun').className = 'pill ' + rc;
  $('ovRun').textContent = 'run=' + st.run;
  $('ovServo').className = 'pill ' + (st.servo === 1 ? 'ok' : '');
  $('ovServo').textContent = '使能 ' + (st.servo === 1 ? 'ON' : st.servo === 0 ? 'OFF' : '-');
  $('ovMode').className = 'pill ' + (st.mode === 'AUTO' ? 'ac' : '');
  $('ovMode').textContent = '模式 ' + st.mode;
  $('ovPrg').textContent = '程序 ' + st.prg;
  $('ovPct').style.width = Math.max(0, Math.min(100, st.pct)) + '%';
  $('ovPctBox').textContent = 'line=' + st.line + '/' + st.total + ' pct=' + st.pct + '%';
  $('ovLine').textContent = st.line + ' / ' + st.total;
  $('ovPlcAge').textContent = st.plcAge === null ? '-' : (st.plcAge < 0 ? '未启用(-1)' : st.plcAge + ' ms');
  $('ovPlcAge').style.color = (st.plcAge !== null && st.plcAge > 400) ? '#ff9ea0' : '';
  $('ovWdog').textContent = st.wdog === null ? '-' : (st.wdog < 0 ? '已关闭(-1)' : st.wdog + ' ms');
  $('ovUp').textContent = st.t === null ? '-' : (Math.floor(st.t / 1000) + ' s');
  $('ovAlarm').textContent = st.alarm + (st.alarm !== '0' ? ' ' + (ALARMZ[st.alarm] || '') : '');
  $('ovAlarm').style.color = st.alarm !== '0' ? '#ff9ea0' : '';
  for (i = 0; i < 5; i++) {
    tiles[i].cur.textContent = fx(st.j[i], 1) + '°';
    tiles[i].meta.textContent = '目标 ' + fx(st.tgt[i], 1) + ' / ' + (st.us[i] === null ? '-' : st.us[i]) + ' us';
  }
  $('ovX').textContent = fx(st.cart[0], 1);
  $('ovY').textContent = fx(st.cart[1], 1);
  $('ovZ').textContent = fx(st.cart[2], 1);
  $('ovA').textContent = fx(st.cart[3], 1);
  $('ovGrip').textContent = st.j[4] === null ? '-' : Math.round(Math.max(0, Math.min(100, st.j[4])));
  $('ovDido').textContent = bits2hex(st.di) + ' / ' + bits2hex(st.doo);
  var lock = locked();
  var ids = ['btnServoOn', 'btnHome', 'btnPos', 'btnPtSave', 'btnPrgRun', 'btnPrgStep'];
  for (i = 0; i < ids.length; i++) { b = $(ids[i]); if (b) b.disabled = lock; }
  var jb = document.querySelectorAll('.jog');
  for (i = 0; i < jb.length; i++) jb[i].disabled = lock;
  $('btnPause').textContent = (st.run === 'HOLD' || st.run === 'STEP') ? '继续 RESUME' : '暂停 PAUSE';
  var ms = document.querySelectorAll('[data-mode]');
  for (i = 0; i < ms.length; i++) ms[i].classList.toggle('sel', ms[i].getAttribute('data-mode') === st.mode);
  var zs = document.querySelectorAll('[data-zone]');
  for (i = 0; i < zs.length; i++) zs[i].classList.toggle('sel', zs[i].getAttribute('data-zone') === wordZone);
  renderBits();
  waitHint();
}
function updFoot() {
  $('fQueue').textContent = '队列 ' + Q.length + (cur ? ' +1 在途' : '') + '  发' + nSent + ' 收' + nGot;
  $('fRtt').textContent = 'RTT ' + (rttAvg ? rttAvg.toFixed(0) + ' ms' : '-') + '  TST ' + rxTst;
  $('fMon').textContent = monOn ? 'MON 10Hz 开' : 'MON 停';
}

/* ---- 页签 ---- */
var page = 'ov', timers = {}, lastPaint = 0;
function show(p) {
  page = p;
  var ps = document.querySelectorAll('.page'), i;
  for (i = 0; i < ps.length; i++) ps[i].classList.toggle('sel', ps[i].id === 'p-' + p);
  var bs = $('tabs').childNodes;
  for (i = 0; i < bs.length; i++) if (bs[i].classList) bs[i].classList.toggle('sel', bs[i].getAttribute('data-p') === p);
  if (p === 'pt') ptRefresh(false);
  if (p === 'prg') prgRefreshList();
  if (p === 'plc') { sigRefresh(); mbCfgRefresh(); }
  if (p === 'cfg') { if (!cfgRows.length) cfgRefresh(); calRender(); }
  restartTimer(p);
  dirty = true;
}
function restartTimer(p) {
  for (var k in timers) if (timers.hasOwnProperty(k)) { clearInterval(timers[k]); delete timers[k]; }
  if (p === 'prg') timers.prg = setInterval(function () {
    if (!document.hidden && (st.run === 'RUN' || st.run === 'HOLD' || st.run === 'STEP'))
      cmd('PRG STATE').then(function (ls) { parsePrgState(ls); }, function () {});
  }, 2000);
  if (p === 'plc') timers.plc = setInterval(function () { if (!document.hidden) sigRefresh(); }, 2500);
}

/* ---- 手动 / 点动 ---- */
var jogHold = {}, sliders = [];
function buildJog() {
  var box = $('jogAxes');
  box.innerHTML = '';
  for (var a = 1; a <= 5; a++) {
    var w = el('div', 'card');
    w.style.padding = '6px 8px';
    var head = el('div', 'row');
    head.appendChild(el('b', null, AX[a - 1]));
    var act_ = el('span', 'tag mono', '当前 -');
    head.appendChild(act_);
    head.appendChild(el('span', 'sp'));
    var lab = el('b', 'mono', '0.0');
    head.appendChild(lab);
    var go = el('button', 'b-sm b-ac', '下发 JNT');
    w.appendChild(head);
    var row = el('div', 'jogrow');
    var bm = el('button', 'jog', '− 点动');
    var bp = el('button', 'jog', '+ 点动');
    bm.setAttribute('data-ax', a); bm.setAttribute('data-dir', '-1');
    bp.setAttribute('data-ax', a); bp.setAttribute('data-dir', '1');
    row.appendChild(bm); row.appendChild(bp);
    w.appendChild(row);
    var sl = el('input', 'slid');
    sl.type = 'range'; sl.min = '-180'; sl.max = '180'; sl.step = '0.5'; sl.value = '0';
    w.appendChild(sl);
    box.appendChild(w);
    bindJog(bm, a, -1); bindJog(bp, a, 1);
    bindSlider(a, sl, lab, go, act_);
    sliders.push({ ax: a, sl: sl, lab: lab, cur: act_ });
  }
}
function bindSlider(a, sl, lab, go, act_) {
  sl.addEventListener('input', function () { lab.textContent = sl.value; });
  sl.addEventListener('change', function () { sendAxis(a, num(sl.value, 0)); });
  go.onclick = function () { sendAxis(a, num(sl.value, 0)); };
}
function sendAxis(a, v) {
  var t = [], i;
  for (i = 0; i < 5; i++) t[i] = (i === a - 1) ? v : (st.tgt[i] !== null ? st.tgt[i] : (st.j[i] === null ? 0 : st.j[i]));
  st.tgt = t.slice(); dirty = true;
  act('JNT ' + t[0].toFixed(1) + ' ' + t[1].toFixed(1) + ' ' + t[2].toFixed(1) + ' ' +
    t[3].toFixed(1) + ' ' + t[4].toFixed(1) + ' ' + Math.round(num($('jogV').value, 30)),
    { human: 'JNT 关节运动 J' + a, quiet: true });
}
function bindJog(b, a, dir) {
  function start(ev) {
    if (ev && ev.preventDefault) ev.preventDefault();
    if (b.disabled || locked()) return;
    if (jogHold[a]) return;
    jogHold[a] = b;
    b.classList.add('act');
    st.tgt[a - 1] = null;
    act('JOG ' + a + ' ' + dir + ' ' + Math.round(num($('jogV').value, 30)) + ' ' + Math.round(num($('jogA').value, 5)),
      { quiet: true, hi: true, human: 'JOG J' + a + (dir > 0 ? '+' : '-') });
  }
  function stop() {
    if (jogHold[a] !== b) return;
    jogHold[a] = null;
    b.classList.remove('act');
    act('JOG ' + a + ' 0', { quiet: true, hi: true, human: '停止 J' + a });
  }
  b.addEventListener('pointerdown', start);
  b.addEventListener('pointerup', stop);
  b.addEventListener('pointerleave', stop);
  b.addEventListener('pointercancel', stop);
  b.addEventListener('lostpointercapture', stop);
}
document.addEventListener('pointerup', function () { releaseJog(); });
document.addEventListener('pointercancel', function () { releaseJog(); });
function releaseJog() {
  for (var a in jogHold) {
    if (!jogHold.hasOwnProperty(a) || !jogHold[a]) continue;
    jogHold[a].classList.remove('act');
    jogHold[a] = null;
    act('JOG ' + a + ' 0', { quiet: true, hi: true, human: '停止 J' + a });
  }
}

/* ---- 点位 ---- */
var pts = [], ptDetail = {};
function onPtn(rest) {
  var o = kv(rest), a = o.names ? String(o.names).split(',') : [], i;
  pts = [];
  for (i = 0; i < a.length; i++) if (a[i]) pts.push(a[i]);
  var tb = $('ptBody');
  tb.innerHTML = '';
  for (i = 0; i < pts.length; i++) ptAddRow(pts[i], i);
  toast('ok', 'PT LIST', o.n + ' 个点位：' + pts.slice(0, 8).join(',') + (pts.length > 8 ? '…' : ''), 2200);
}
function ptAddRow(name, idx) {
  var tr = el('tr'), d = ptDetail[name], cells = [];
  tr.setAttribute('data-pt', name);
  function td(x, c) { var e = el('td', c, x); tr.appendChild(e); return e; }
  td(String(idx + 1));
  td(name);
  for (var i = 0; i < 5; i++) cells.push(td(d && d.j[i] !== null && d.j[i] !== undefined ? d.j[i].toFixed(1) : '-', 'n'));
  td(d && d.v ? String(d.v) : '-', 'n');
  td(d && d.note ? d.note : '-');
  var op = td('');
  function mk(t, c, fn) { var b = el('button', 'b-sm ' + c, t); b.onclick = fn; op.appendChild(b); }
  mk('读取', '', function () { cmd('PT GET ' + name).then(function (ls) { feed('rx', ls.join(' | ')); }, function (e) { toast('er', 'PT GET', name + '\n' + zhErr(e)); }); });
  mk('运动到', 'b-ac', function () { ptMove(name); });
  mk('覆盖', 'b-wn', function () {
    st.tgt = st.j.slice();
    act('PT SAVE ' + name, { human: '覆盖点位 ' + name, then: function () { delete ptDetail[name]; ptRefresh(true); } });
  });
  mk('删', 'b-er', function () {
    if (!window.confirm('删除点位 ' + name + ' ?')) return;
    act('PT DEL ' + name, { human: '删除 ' + name, then: function () { delete ptDetail[name]; ptRefresh(true); } });
  });
  tr._cells = cells;
  $('ptBody').appendChild(tr);
}
function onPtLine(rest) {
  var o = kv(rest), name = null, jv = null, k;
  if (o.name) { name = o.name; jv = o.j; }
  if (!name) {
    for (k in o) {
      if (!o.hasOwnProperty(k)) continue;
      if (k === 'us' || k === 'note' || k === 'v') continue;
      if (/^-?\d+(\.\d+)?([,-]-?\d+(\.\d+)?)*$/.test(String(o[k]))) { name = k; jv = o[k]; break; }
    }
  }
  if (!name) return;
  var a = csv(jv), j = [], i;
  for (i = 0; i < 5; i++) j.push(num(a[i], null));
  ptDetail[name] = { j: j, v: num(o.v, null), note: o.note || '', us: csv(o.us) };
  renderPtDetail();
}
function renderPtDetail() {
  var rows = $('ptBody').childNodes, i, k;
  for (i = 0; i < rows.length; i++) {
    var nm = rows[i].getAttribute && rows[i].getAttribute('data-pt');
    var d = nm ? ptDetail[nm] : null;
    if (!d || !rows[i]._cells) continue;
    for (k = 0; k < 5; k++) rows[i]._cells[k].textContent = d.j[k] === null ? '-' : d.j[k].toFixed(1);
  }
}
function ptMove(name) {
  function go(d) {
    var t = d.j.slice(), i;
    for (i = 0; i < 5; i++) if (t[i] === null || isNaN(t[i])) t[i] = st.j[i] === null ? 0 : st.j[i];
    st.tgt = t.slice(); dirty = true;
    act('JNT ' + t[0].toFixed(1) + ' ' + t[1].toFixed(1) + ' ' + t[2].toFixed(1) + ' ' + t[3].toFixed(1) +
      ' ' + t[4].toFixed(1) + ' ' + Math.round(d.v > 0 ? d.v : num($('jogV').value, 30)),
      { human: '运动到点位 ' + name });
  }
  if (ptDetail[name] && ptDetail[name].j) go(ptDetail[name]);
  else cmd('PT GET ' + name).then(function () { if (ptDetail[name]) go(ptDetail[name]); });
}
function ptRefresh(force) {
  if (!force && ptRefresh.at && now() - ptRefresh.at < 4000) return;
  ptRefresh.at = now();
  cmd('PT LIST').then(function () {}, function (e) { feed('sys', 'PT LIST: ' + zhErr(e)); });
}
function ptReadAll() {
  if (!pts.length) { toast('wn', '没有点位', '先「刷新列表」'); return; }
  var i = 0;
  toast('ok', '批量读取', pts.length + ' 个点位，串行发送中…', 1800);
  (function step() {
    if (i >= pts.length) { renderPtDetail(); toast('ok', '读取完成', pts.length + ' 个点位'); return; }
    var nm = pts[i++];
    cmd('PT GET ' + nm).then(step, function () { setTimeout(step, 120); });
  })();
}
function onGripLine(rest) {
  var o = kv(rest);
  if (o.pct !== undefined) { $('gripVal').textContent = o.pct + ' %'; $('gripSlid').value = o.pct; }
}

/* ---- 示教程序 ---- */
/* docs/04 指令名，高亮用（逗号分隔以免与自检提取规则冲突） */
var KW = ('MOVEJ,MOVL,MOVC,PULSEJ,EXTFOLLOW,SPEED,ACCEL,GRIP,HOME,SERVO,WAITIN,DLY,WAITB,WAITBANY,' +
  'WAITW,HSO,HSI,OUT,SET,CLR,PULSEB,SIGNAL,MBREAD,MBWRITE,MBPULSE,MBSWAP,MBRAW,MBWAIT,LBL,END,STOPP,' +
  'RET,JMP,JMPIF,IF,ELSE,ENDIF,LOOP,ENDLOOP,WHILE,ENDWHILE,CALL,LET,CLRVAR,INC,DEC,LOG,EVT,PAUSE,' +
  'STEP,TO,V,A,T,E,QTY,SRC,N,Z').split(',');
var KWRE = new RegExp('^(' + KW.join('|') + ')$');
var ed, edHl, lnBox, edScroll, curLine = 0;
var prgWait = { instr: '', wait: '', ts: 0 };
var TPL = [];

function hl(text, at) {
  var lines = String(text).split('\n'), out = [], i;
  for (i = 0; i < lines.length; i++) {
    var s = lines[i], head = s, tail = '', h;
    if (s.charAt(0) === '!') { head = ''; tail = s; }
    else {
      var cm = /[;#]/.exec(s);
      if (cm) { head = s.slice(0, cm.index); tail = s.slice(cm.index); }
    }
    h = esc(head).replace(/&quot;/g, '"').replace(/("[^"]*")|([A-Za-z_][A-Za-z0-9_]*)|(\d+(?:\.\d+)?)/g, function (w) {
      if (w.charAt(0) === '"') return '<span class="k-str">' + w + '</span>';
      if (/^\d/.test(w)) return '<span class="k-num">' + w + '</span>';
      if (/^(IN|OUT|W|R|U|EXT)\d+$/.test(w)) return '<span class="k-sig">' + w + '</span>';
      if (KWRE.test(w.toUpperCase())) return '<span class="k-kw">' + w + '</span>';
      return w;
    });
    if (tail) h += '<span class="k-cmt">' + esc(tail) + '</span>';
    out.push(i === at - 1 ? '<span class="k-cur">' + (h || ' ') + '</span>' : h);
  }
  return out.join('\n');
}
function edRender() {
  var txt = ed.value, n = txt.split('\n'), s = [], i, b = 0;
  edHl.innerHTML = hl(txt, curLine);
  for (i = 1; i <= n.length; i++) s.push(i);
  lnBox.textContent = s.join('\n');
  ed.style.height = 'auto';
  ed.style.height = Math.max(170, ed.scrollHeight + 2) + 'px';
  for (i = 0; i < txt.length; i++) b += txt.charCodeAt(i) > 127 ? 3 : 1;
  $('edStat').textContent = n.length + ' 行 / ' + b + ' B（上限 300 行 / 4000 B）';
  $('edStat').style.color = (n.length > 300 || b > 4000) ? '#ff9ea0' : '';
}
function parsePrgState(ls) {
  var i;
  for (i = 0; i < ls.length; i++) if (/^RUN\b/.test(ls[i])) onPrgState(ls[i].slice(3));
}
function onPrgState(rest) {
  var o = kv(rest);
  $('prgSt').textContent = (o.st || '-') + (o.line ? ' @' + o.line : '');
  $('prgLine').textContent = (o.line || '-') + ' / ' + (o.total || '?');
  $('prgWait').textContent = (o.wait || '-') + (o.sig ? ' ' + o.sig : '');
  $('prgInstr').textContent = o.instr || '-';
  if (o.instr && /WAIT|HS[OI]|MB/i.test(o.instr) || o.wait === 'PLC') $('prgWait').className = 'pill wn';
  else $('prgWait').className = '';
  if (o.line && num(o.line, 0) !== curLine) { curLine = num(o.line, 0); edRender(); }
  prgWait.instr = o.instr || '';
  prgWait.wait = o.wait || '';
  prgWait.ts = now();
  dirty = true;
}
function waitHint() {
  var box = $('plcWait'), instr = prgWait.instr || '', src = '';
  var waitRe = /^(WAITB|WAITW|WAITBANY|HSO|HSI|MBREAD|MBWRITE|MBWAIT|WAITIN|MBPULSE)/;
  if (st.run === 'HOLD') {
    box.className = ''; box.textContent = '已暂停 run=HOLD —— 当前行走完停在段边界，按「继续 RESUME」恢复';
    return;
  }
  if (st.run === 'STEP') {
    box.className = ''; box.textContent = '单步中 run=STEP（line=' + st.line + '/' + st.total + '）';
    return;
  }
  if (st.run === 'RUN') {
    if (st.line) src = (ed.value.split('\n')[st.line - 1] || '').replace(/^\s*\d+\s*/, '');
    var stuck = waitRe.test(instr) || waitRe.test(src);
    if (stuck) {
      box.className = '';
      box.textContent = '臂正卡在 PLC 交互 → ' + (instr || src.split(' ')[0]) +
        (prgWait.wait === 'PLC' ? '（等上位机/PLC 给信号）' : '') +
        '  可到 PLC 页手动置位 IN/OUT，或看 NEED/PULL 是否在搬运';
      return;
    }
    if (st.line && lastLineTs && now() - lastLineTs > 6000) {
      box.className = '';
      box.textContent = '程序已在第 ' + st.line + ' 行停住 ' + Math.round((now() - lastLineTs) / 1000) +
        ' 秒没推进' + (src ? '：' + src.split(' ')[0] : '') +
        '（若卡在等 PLC，去 PLC 页看信号/NEED；去程序页看 PRG STATE）';
      return;
    }
  }
  box.className = 'hide';
}
function prgRefreshList() { cmd('PRG LIST').then(function () {}, function (e) { feed('sys', 'PRG LIST: ' + zhErr(e)); }); }
function onPrgs(rest) {
  var o = kv(rest), a = o.names ? String(o.names).split(',') : [], i, sel = $('prgSel');
  sel.innerHTML = '<option value="">- 选择 -</option>';
  for (i = 0; i < a.length; i++) if (a[i]) sel.appendChild(el('option', null, a[i]));
  $('edStat').textContent = 'PRG LIST: ' + (o.n || a.length) + ' 个程序';
}
function prgGet() {
  var nm = prgName();
  if (!nm) { toast('wn', '先选/填程序名', ''); return; }
  cmd('PRG GET ' + nm).then(function (ls) {
    var out = [], i;
    for (i = 0; i < ls.length; i++) if (/^L\d+\s/.test(ls[i])) out.push(ls[i].replace(/^L\d+\s/, ''));
    ed.value = out.join('\n');
    curLine = 0; edRender();
    toast('ok', '已下载', nm + ' · ' + out.length + ' 行');
  }, function (e) { toast('er', 'PRG GET 失败', zhErr(e), 5000); });
}
function prgName() {
  var v = ($('prgName').value || '').trim() || $('prgSel').value || '';
  return v.replace(/[^A-Za-z0-9_]/g, '').slice(0, 10);
}
function prgUpload() {
  var nm = prgName();
  if (!nm) { toast('er', '需要程序名', '≤10 字符，A-Z a-z 0-9 _'); return; }
  var src = ed.value.replace(/\r/g, '').split('\n');
  while (src.length && src[src.length - 1] === '') src.pop();     /* 不发行尾空行 */
  if (!src.length) { toast('er', '编辑器是空的', ''); return; }
  if (src.length > 300) { toast('wn', '超过 300 行', '固件会拒绝（PRG_SYNTAX），先精简'); }
  $('btnUpload').classList.add('busy');
  cmd('PRG BEGIN ' + nm).then(function () {
    var chain = Promise.resolve();
    src.forEach(function (l) { chain = chain.then(function () { return ncmd(l); }); });
    return chain.then(function () { return cmd('END.'); }, function () { return cmd('PRG ABORT'); });
  }).then(function (ls) {
    var o = kv(String(ls[0] || '').replace(/^OK\s*/, ''));
    toast('ok', '上传完成', 'bytes=' + (o.bytes || '?') + ' lines=' + (o.lines || src.length) + '，正在 COMMIT 校验');
    return cmd('PRG COMMIT');
  }).then(function () {
    $('btnUpload').classList.remove('busy');
    toast('ok', 'COMMIT 通过', nm + ' 已校验并落盘', 3000);
    prgRefreshList();
    if ($('runAfterUp').checked) act('PRG RUN ' + nm, { human: '运行 ' + nm, expect: function () { return st.run === 'RUN'; } });
  }, function (e) {
    $('btnUpload').classList.remove('busy');
    var extra = e.line ? '\n第 ' + e.line + ' 行附近' : (e.lines !== undefined ? '' : '');
    toast('er', '上传/校验失败', zhErr(e) + extra + '\n（缓冲区已放弃则可用 PRG ABORT）', 6500);
    feed('sys', '上传失败: ' + zhErr(e) + (e.line ? ' line=' + e.line : ''));
  });
}
TPL.push('!NAME=pick01\n10 SERVO ON\n20 MOVEJ P_HOME V40\n30 OUT OUT0=1\n' +
  '40 WAITB IN1=1 T10000 E=TMO\n50 MOVL P_PICK V25\n60 GRIP 0 T600\n70 WAITIN T3000\n' +
  '80 MOVL P_PLACE V30\n90 GRIP 100 T500\n100 PULSEB OUT1 T200\n110 JMP 40\n' +
  '120 LBL TIMEOUT\n130 LOG "PLC 未给到位信号"\n140 OUT OUT0=0\n150 END\n');
TPL.push('!NAME=handshake\n10 SERVO ON\n20 MOVEJ P_HOME V30\n30 HSO OUT1=1 IN1 T5000\n' +
  '40 MBREAD HR 40011 2 TO R0\n50 WAITW R0 > 0 T3000 E=TMO\n60 MOVL P_PICK V20\n70 GRIP 0 T600\n' +
  '80 MBWRITE COIL 21 1\n90 MOVL P_PLACE V25\n100 GRIP 100 T500\n110 MBPULSE COIL 22 T200\n' +
  '120 OUT W0 = R0\n130 LET R1 = R1 + 1\n140 HSI IN2=1 OUT3\n150 JMP 40\n' +
  '160 LBL TIMEOUT\n170 LOG "读 PLC 超时/握手失败"\n180 END\n');
TPL.push('!NAME=palet\n10 SERVO ON\n20 CLRVAR R0 R1\n30 MOVEJ P_HOME V40\n40 LOOP 9\n' +
  '50 LET R2 = R0 * 30\n60 LET R3 = R1 * 30\n70 GRIP 0 T500\n80 MOVL P_STACK V25\n' +
  '90 GRIP 100 T500\n100 OUT OUT4=1\n110 WAITB IN4=1 T5000 E=TMO\n120 INC R1\n' +
  '130 JMPIF R1 >= 3 NEXT\n140 JMP CONT\n150 LBL NEXT\n160 CLRVAR R1\n170 INC R0\n180 LBL CONT\n' +
  '190 ENDLOOP\n200 MOVEJ P_HOME V30\n210 END\n220 LBL TIMEOUT\n230 OUT OUT4=0\n240 END\n');
TPL.push('!NAME=follow\n10 SERVO ON\n20 EXTFOLLOW SRC EXT0 QTY 4 T50 V40\n30 WAITW W7 = 255 T0\n' +
  '40 MOVEJ @PT1 V30\n50 MBREAD HR 40040 4 TO R2\n60 HSO OUT2=1 IN3 T3000\n' +
  '70 WAITW EXT0 > 1200 T2000 E=TMO\n80 PULSEJ 1500,1200,1500,1500,500 T400\n90 END\n' +
  '100 LBL TIMEOUT\n110 OUT OUT2=0\n120 END\n');

/* ---- PLC / Modbus ---- */
var inEls = [], outEls = [], wordZone = 'W', wordVal = {}, lastBits = '';
function buildBits() {
  var i, b = $('inBits'), c = $('outBits');
  b.innerHTML = ''; c.innerHTML = ''; inEls = []; outEls = [];
  for (i = 0; i < 32; i++) {
    var x = mkBit('IN', i); b.appendChild(x); inEls.push(x);
    var y = mkBit('OUT', i); c.appendChild(y); outEls.push(y);
  }
}
function mkBit(zone, i) {
  var b = el('button', 'bit'), v = el('i', null, '0'), t = el('b', null, zone + i);
  b.appendChild(v); b.appendChild(t);
  b._v = v;
  b.title = zone + i + ' → 臂从站 A 表 ' + ZONE[zone][0] + ' ' + ZONE[zone][1];
  b.onclick = function () {
    var on = (zone === 'IN' ? st.di[i] : st.doo[i]) ? 0 : 1;
    act('SIG ' + zone + i + '=' + on, {
      quiet: true, human: 'SIG ' + zone + i + '=' + on,
      optimistic: function () { if (zone === 'IN') st.di[i] = on; else st.doo[i] = on; lastBits = ''; renderBits(); },
      rollback: function () { if (zone === 'IN') st.di[i] = 1 - on; else st.doo[i] = 1 - on; lastBits = ''; }
    });
  };
  return b;
}
function renderBits() {
  var sig = st.di.join('') + '|' + st.doo.join('');
  if (sig === lastBits) return;
  lastBits = sig;
  for (var i = 0; i < 32; i++) {
    if (inEls[i]) { inEls[i]._v.textContent = st.di[i] ? '1' : '0'; inEls[i].className = 'bit' + (st.di[i] ? ' hi' : ''); }
    if (outEls[i]) { outEls[i]._v.textContent = st.doo[i] ? '1' : '0'; outEls[i].className = 'bit' + (st.doo[i] ? ' on' : ''); }
  }
}
function onSig(rest) {
  var o = kv(rest);
  if (o.di) st.di = /^0x/i.test(o.di) ? hexBits(o.di.replace(/^0x/i, '')) : bitsOf(o.di);
  if (o.do) st.doo = /^0x/i.test(o.do) ? hexBits(o.do.replace(/^0x/i, '')) : bitsOf(o.do);
  if (o.w) wordVal.W = csv(o.w);
  if (o.r) wordVal.R = csv(o.r);
  if (o.ext) wordVal.EXT = csv(o.ext);
  $('sigAge').textContent = 'SIG 已刷新 ' + new Date().toLocaleTimeString();
  lastBits = '';
  renderBits(); renderWords();
}
function sigRefresh() { cmd('SIG GET').then(function () {}, function () {}); }
function renderWords() {
  var tb = $('wordBody'), v = wordVal[wordZone] || [], i;
  tb.innerHTML = '';
  var base = parseInt(ZONE[wordZone][0], 10);
  for (i = 0; i < 16; i++) {
    var tr = el('tr');
    tr.appendChild(el('td', null, wordZone + i));
    var td = el('td'), inp = el('input');
    inp.type = 'number'; inp.step = 'any';
    inp.value = (v[i] === undefined || v[i] === '') ? '' : v[i];
    inp.style.width = '96px'; inp.style.minHeight = '36px';
    inp.setAttribute('data-wi', i);
    td.appendChild(inp); tr.appendChild(td);
    tr.appendChild(el('td', 'tag', isNaN(base) ? '-' : String(base + i)));
    tr.appendChild(el('td', 'tag', String(i)));
    tb.appendChild(tr);
  }
  $('wordMsg').textContent = wordZone + ' 区 · 臂 A 表 ' + ZONE[wordZone][0] + '..' +
    (isNaN(base) ? '' : base + 15) + '（' + ZONE[wordZone][1] + '寄存器）';
}
function wordRead() {
  if (wordZone === 'U') {
    cmd('PLC PULL U 0 16').then(function () { toast('ok', 'U 区已读', '来自臂映像 PULL'); },
      function (e) { toast('er', '读 U 区失败', zhErr(e) + '\nU 只在臂内映像，需 MBCFG MODE HOST/SLAVE', 5000); });
    return;
  }
  sigRefresh();
}
function onPull(rest) {
  var o = kv(rest);
  if (o.zone) { wordVal[o.zone] = csv(o.vals); showPlc('PULL ' + rest); renderWords(); }
}
function wordWrite() {
  var inp = $('wordBody').querySelectorAll('input'), i, n = 0;
  for (i = 0; i < inp.length; i++) {
    if (inp[i].value === '') continue;
    var idx = num(inp[i].getAttribute('data-wi'), i);
    act('SIG ' + wordZone + idx + '=' + inp[i].value, { quiet: true, human: 'SIG ' + wordZone + idx });
    n++;
  }
  $('wordMsg').textContent = n ? ('已下发 ' + n + ' 个 SIG 写命令（直改臂映像）') : '没有要写的值';
}
function showPlc(s) { $('plcOut').textContent = s; }
function onMbCfg(rest) {
  var o = kv(rest), i;
  var keys = ['mode', 'plc', 'port', 'period', 'timeout', 'unit', 'conn', 'err', 'lastOK', 'age', 'map'];
  var box = $('mbcfgView');
  box.innerHTML = '';
  for (i = 0; i < keys.length; i++) {
    var k = keys[i];
    if (o[k] === undefined) continue;
    var d = el('div', 'kv');
    d.appendChild(el('span', null, k));
    var b = el('b', null, String(o[k]));
    if (k === 'map') { b.style.fontSize = '11px'; b.style.wordBreak = 'break-all'; d.style.display = 'block'; }
    if (k === 'err' && String(o[k]) !== '0') b.style.color = '#ff9ea0';
    if (k === 'conn' && o[k] !== 'UP') b.style.color = '#ff9ea0';
    d.appendChild(b); box.appendChild(d);
  }
  if (o.mode) $('cfgMode').value = o.mode;
  if (o.plc) $('cfgPlc').value = o.plc;
  if (o.port) $('cfgPlcPort').value = o.port;
  if (o.period) $('cfgPeriod').value = o.period;
  if (o.timeout) $('cfgTimeout').value = o.timeout;
  if (o.unit) $('cfgUnit').value = o.unit;
  showPlc('MBCFG ' + rest);
}
function mbCfgRefresh() { cmd('MBCFG').then(function () {}, function (e) { feed('sys', 'MBCFG: ' + zhErr(e)); }); }
function onPlcStat(rest) {
  var o = kv(rest);
  showPlc('PLCSTAT age=' + (o.age || '-') + ' werr=' + (o.werr || '-') + ' rerr=' + (o.rerr || '-') +
    ' pend=' + (o.pend || '-') + ' mode=' + (o.mode || '-') + ' mapVer=' + (o.mapVer || '-'));
  st.plcAge = num(o.age, st.plcAge);
  if (num(o.age, -1) > 400) toast('wn', 'PLC 映像过期', 'plcAge=' + o.age + ' ms，查链路/轮询（HOST 模式要跑桥）', 4200);
}
function onMbRd(rest) {
  var o = kv(rest), a = csv(o.vals), hab = num(o.addr, NaN);
  $('mbOut').textContent = '区=' + (o.area || '-') + '  习惯地址=' + hab +
    '  0 基=' + mbZero(o.area, hab) + '  数量=' + (o.qty || a.length) +
    '  (' + mbBase(o.area).f + ')\n' + a.join(' , ');
}
function mbBase(area) {
  var a = String(area || 'HR').toUpperCase();
  if (a === 'COIL') return { c: 1, f: 'FC01/05/15' };
  if (a === 'DISC') return { c: 10001, f: 'FC02' };
  if (a === 'IR' || a === 'INP' || a === 'INPUT') return { c: 30001, f: 'FC04' };
  return { c: 40001, f: 'FC03/06/16' };
}
function mbZero(area, addr) {
  if (isNaN(addr)) return '-';
  var c = mbBase(area).c;
  return addr >= c ? addr - c : addr;
}
function mbConv() {
  var a = $('mbArea').value, s = ($('mbAddr').value || '').trim();
  var z = /^Z/i.test(s) ? parseInt(s.slice(1), 10) : parseInt(s, 10);
  if (isNaN(z)) { $('mbConv').textContent = '地址要写 40011 / 00021 / 30005 或 Z 前缀 0 基'; return { s: s }; }
  $('mbConv').textContent = '区 ' + a + '（' + mbBase(a).f + '） 习惯 ' +
    (/^Z/i.test(s) ? mbBase(a).c + z : s) + ' → 0 基 ' + z;
  return { s: s, zero: z };
}

/* ---- 配置 ---- */
var cfgRows = [], calRows = [];
function cfgGroup(k) {
  var u = k.toUpperCase();
  if (/IP|MASK|GW|DNS|HOSTNAME|PORT|DHCP|SPI|W5500|MAC|SOCK/.test(u)) return '网络';
  if (/MB|MODBUS|PLC|MAP|UNIT|PERIOD|RETRY|COIL|^HR|^IR/.test(u)) return 'Modbus / PLC';
  if (/CALIB|AXIS|DIR|RANGE|L1|L2|L3|SHOULDER|BASE|SAFE|IK|HOME|GRIP|ACCEL|SPEED|CTRL_MODE|EXTFOLLOW|US_|^U[0-9]/.test(u)) return '运动 / 标定';
  if (/PRG|PT|WAITB|HSO|WHILE|RAW|NAME|LOG/.test(u)) return '示教 / 程序';
  if (/ESTOP|INTERLOCK|SERVO|COM_|WDT|TIMEOUT|LOCK|OE/.test(u)) return '安全 / 通讯';
  return '其它';
}
function onCfgk(rest) {
  var sp = rest.indexOf(' ');
  cfgRows.push(sp < 0 ? { k: rest, v: '' } : { k: rest.slice(0, sp), v: rest.slice(sp + 1) });
}
function cfgRefresh() {
  cfgRows = [];
  $('cfgMsg').textContent = '读取中…';
  cmd('CFG').then(function () { renderCfg(); $('cfgMsg').textContent = 'CFG: ' + cfgRows.length + ' 键'; },
    function (e) { $('cfgMsg').textContent = 'CFG 失败: ' + zhErr(e); });
}
function renderCfg() {
  var box = $('cfgGroups'), groups = {}, order = [], i, j;
  var flt = ($('cfgFilter').value || '').toUpperCase();
  box.innerHTML = '';
  if (!cfgRows.length) { box.appendChild(el('div', 'note', '无数据：点「CFG 全读」。固件应答形如 CFGK 键 值 说明 … + OK')); return; }
  for (i = 0; i < cfgRows.length; i++) {
    var r = cfgRows[i];
    if (flt && r.k.toUpperCase().indexOf(flt) < 0) continue;
    var g = cfgGroup(r.k);
    if (!groups[g]) { groups[g] = []; order.push(g); }
    groups[g].push(r);
  }
  for (i = 0; i < order.length; i++) {
    var list = groups[order[i]], c = el('div', 'card');
    c.style.marginBottom = '6px';
    c.appendChild(el('h3', null, order[i] + ' · ' + list.length));
    for (j = 0; j < list.length; j++) {
      var r2 = list[j];
      var row = el('div', 'kv');
      var nameBox = el('span', null, r2.k);
      nameBox.title = r2.v;
      row.appendChild(nameBox);
      var wrap = el('span', 'row');
      wrap.style.flex = '0 0 auto';
      var inp = el('input'); inp.value = r2.v; inp.style.width = '130px'; inp.style.minHeight = '36px';
      var b = el('button', 'b-sm b-ac', '写');
      bindCfgBtn(b, r2.k, inp);
      wrap.appendChild(inp); wrap.appendChild(b);
      row.appendChild(wrap);
      c.appendChild(row);
    }
    box.appendChild(c);
  }
}
function bindCfgBtn(b, key, inp) {
  b.onclick = function () { act('CFG ' + key + ' ' + inp.value, { human: 'CFG ' + key, btn: b, then: cfgRefresh }); };
}
function calRender() {
  var tb = $('calBody'), i;
  tb.innerHTML = ''; calRows = [];
  for (i = 0; i < 5; i++) {
    var a = i + 1, tr = el('tr');
    tr.appendChild(el('td', null, AX[i]));
    var min = numInp(), max = numInp(), mid = numInp();
    var dir = el('select'); dir.style.minHeight = '36px';
    dir.appendChild(el('option', null, '1')); dir.appendChild(el('option', null, '-1'));
    var rng = numInp(), spd = numInp();
    var usT = el('td', 'n mono', '-');
    var op = el('td');
    tr.appendChild(cell(min)); tr.appendChild(cell(max)); tr.appendChild(cell(mid));
    tr.appendChild(cell(dir)); tr.appendChild(cell(rng)); tr.appendChild(cell(spd));
    tr.appendChild(usT); tr.appendChild(op);
    tb.appendChild(tr);
    op.appendChild(mkBtn('当前→MIN', function () { curUs('MIN', a); }));
    op.appendChild(mkBtn('当前→MAX', function () { curUs('MAX', a); }));
    op.appendChild(mkBtn('下发', mkSend(a, min, max, mid, dir, rng, spd)));
    calRows.push({ ax: a, us: usT });
  }
}
function cell(x) { var td = el('td'); td.appendChild(x); return td; }
function mkBtn(t, fn) { var b = el('button', 'b-sm', t); b.onclick = fn; return b; }
function numInp() { var i = el('input'); i.type = 'number'; i.style.width = '80px'; i.style.minHeight = '36px'; return i; }
function curUs(end, a) {
  if (st.us[a - 1] === null) { toast('er', '没有实测脉宽', '等一条 TST/STA 推 us= 再标定'); return; }
  act('CALIB ' + a + ' ' + end + ' ' + Math.round(st.us[a - 1]),
    { human: 'CALIB J' + a + ' ' + end + ' = ' + Math.round(st.us[a - 1]) + ' us' });
}
function mkSend(a, min, max, mid, dir, rng, spd) {
  return function () {
    var q = [];
    if (min.value !== '') q.push('CALIB ' + a + ' MIN ' + min.value);
    if (max.value !== '') q.push('CALIB ' + a + ' MAX ' + max.value);
    if (mid.value !== '') q.push('CALIB ' + a + ' MID ' + mid.value);
    q.push('AXIS ' + a + ' DIR ' + dir.value);
    if (rng.value !== '') q.push('AXIS ' + a + ' RANGE ' + rng.value);
    if (spd.value !== '') q.push('AXIS ' + a + ' SPEED ' + spd.value);
    (function step() {
      if (!q.length) { toast('ok', '标定已下发', 'J' + a + '，记得 SAVE CFG'); return; }
      cmd(q.shift()).then(step, function (e) { toast('er', '标定失败', zhErr(e), 5000); });
    })();
  };
}

/* ---- 终端 ---- */
var hist = [], hi = -1, rawTst = false, tstSil = 0;
function feedClass(tag, s) {
  if (tag === 'TST' || tag === 'STA') {
    if (!rawTst) { tstSil++; return; }
    feed('pu', s); return;
  }
  if (tag === 'CFGK' || tag === 'L') { if (page !== 'term') return; feed('rx', s); return; }
  feed(tag === 'ERR' ? 'er' : (tag === 'OK' ? 'ok' : 'rx'), s);
}
function feedCont(s) { if (rawTst) feed('pu', s); }
function feed(cls, s) {
  var f = $('feed');
  var d = el('div', 'f-' + cls, (cls === 'tx' ? '> ' : '') + s);
  var stick = f.scrollHeight - f.scrollTop - f.clientHeight < 80;
  f.appendChild(d);
  while (f.childNodes.length > 400) f.removeChild(f.firstChild);
  if (stick || cls === 'tx') f.scrollTop = f.scrollHeight;
}
function termSend() {
  var v = ($('termIn').value || '').trim();
  if (!v) return;
  hist.push(v); hi = hist.length;
  if (hist.length > 80) hist.shift();
  $('termIn').value = '';
  cmd(v, true).then(function (ls) {
    toast('ok', '命令完成', v + ' → ' + (ls.length ? ls.length + ' 行应答' : 'OK'), 2000);
  }, function (e) {
    toast('er', '命令被拒', v + '\n' + zhErr(e), 5000);
  });
}
function startMon() {
  cmd('MON START 10').then(function () { monOn = true; }, function (e) { feed('sys', 'MON START 失败: ' + zhErr(e)); });
}
function boot() {
  var seq = ['HELLO', 'NET', 'EVT ON', 'STA'];
  (function step() {
    if (!seq.length) { startMon(); return; }
    cmd(seq.shift()).then(step, function () { setTimeout(step, 400); });
  })();
}

/* ---- 事件绑定 ---- */
function bindUI() {
  var i, b;
  $('tabs').addEventListener('click', function (ev) {
    var t = ev.target;
    while (t && t !== this && !(t.getAttribute && t.getAttribute('data-p'))) t = t.parentNode;
    if (t && t.getAttribute) { var p = t.getAttribute('data-p'); if (p) show(p); }
  });
  $('btnEstop').onclick = function () {
    act('ESTOP', { hi: true, human: '急停 ESTOP', optimistic: function () { releaseJog(); },
      expect: function () { return st.run === 'ESTOP'; } });
  };
  $('btnEstopClr').onclick = function () { act('ESTOP CLR', { hi: true, human: '急停复位', expect: function () { return st.run !== 'ESTOP'; } }); };
  $('btnServoOn').onclick = function () { act('SERVO 1', { human: '使能 ON', optimistic: function () { st.servo = 1; dirty = true; }, expect: function () { return st.servo === 1; } }); };
  $('btnServoOff').onclick = function () { act('SERVO 0', { human: '使能 OFF', optimistic: function () { st.servo = 0; dirty = true; }, expect: function () { return st.servo === 0; } }); };
  $('btnHome').onclick = function () { act('HOME', { human: '回零 HOME', expect: function () { return st.run === 'HOMING' || st.run === 'IDLE'; } }); };
  $('btnStop').onclick = function () { act('PRG STOP', { hi: true, human: '停止程序', optimistic: releaseJog }); };
  $('btnPause').onclick = function () {
    var r = (st.run === 'HOLD' || st.run === 'STEP');
    act(r ? 'PRG RESUME' : 'PRG PAUSE', { hi: true, human: r ? '继续' : '暂停' });
  };
  $('btnAlarmClr').onclick = function () { act('ALARM CLR', { human: '消警', then: hideAlarm, expect: function () { return st.alarm === '0'; } }); };
  var ms = document.querySelectorAll('[data-mode]');
  for (i = 0; i < ms.length; i++) {
    ms[i].onclick = function () {
      var want = this.getAttribute('data-mode');
      act('MODE ' + want, { human: '模式 → ' + want, expect: function () { return st.mode === want; } });
    };
  }
  var sv = $('ovSpeed');
  sv.addEventListener('input', function () { $('ovSpeedVal').textContent = sv.value + ' %'; });
  sv.addEventListener('change', function () { act('SPEED ' + sv.value, { quiet: true, human: 'SPEED ' + sv.value + ' %' }); });
  /* 手动页 */
  $('btnJogStop').onclick = function () {
    releaseJog();
    for (var a = 1; a <= 5; a++) cmd('JOG ' + a + ' 0', true).then(function () {}, function () {});
    toast('ok', '已发停止', 'JOG 1..5 dir=0');
  };
  var gs = $('gripSlid');
  gs.addEventListener('input', function () { $('gripVal').textContent = gs.value + ' %'; });
  gs.addEventListener('change', function () { st.tgt[4] = num(gs.value, 0); dirty = true; act('GRIP ' + gs.value, { quiet: true, human: 'GRIP ' + gs.value }); });
  $('btnGrip0').onclick = function () { gs.value = 0; $('gripVal').textContent = '0 %'; act('GRIP 0', { human: '夹具闭合' }); };
  $('btnGrip100').onclick = function () { gs.value = 100; $('gripVal').textContent = '100 %'; act('GRIP 100', { human: '夹具张开' }); };
  $('btnPos').onclick = function () {
    var x = num($('posX').value, 0), y = num($('posY').value, 0), z = num($('posZ').value, 0),
      a = num($('posA').value, 0), v = num($('posV').value, 25);
    act('POS ' + x.toFixed(1) + ' ' + y.toFixed(1) + ' ' + z.toFixed(1) + ' ' + a.toFixed(1) + ' ' + Math.round(v),
      { human: '直线运动 POS', expect: function () { return st.run !== '-'; } });
  };
  $('btnPtSave').onclick = function () {
    var nm = ($('ptName').value || '').trim() || ('P' + (pts.length + 1));
    var note = ($('ptNote').value || '').trim();
    if (!/^[A-Za-z0-9_]{1,12}$/.test(nm)) { toast('er', '点位名非法', "只允许 A-Z a-z 0-9 _，≤12 字符：'" + nm + "'"); return; }
    act('PT SAVE ' + nm, {
      human: '记录点位 ' + nm,
      then: function () {
        if (note) cmd('PT NOTE ' + nm + ' ' + note).then(function () {}, function () {});
        ptDetail[nm] = { j: st.j.slice(), v: null, note: note, us: st.us.slice() };
        ptRefresh(true);
        toast('ok', '已记录', nm + ' = ' + st.j.map(function (x) { return fx(x, 1); }).join(','), 3000);
      }
    });
  };
  /* 点位页 */
  $('btnPtReadAll').onclick = ptReadAll;
  $('btnPtClr').onclick = function () {
    if (!window.confirm('确认清空全部点位？（再按 SAVE PT 才会落盘）')) return;
    act('PT CLR', { human: 'PT CLR', then: function () { ptDetail = {}; pts = []; $('ptBody').innerHTML = ''; } });
  };
  /* 程序页 */
  ed.addEventListener('input', edRender);
  ed.addEventListener('keyup', edRender);
  ed.addEventListener('click', function () {
    var up = ed.value.slice(0, ed.selectionStart).split('\n').length;
    if (up !== curLine) { curLine = up; edRender(); }
  });
  $('tplSel').addEventListener('change', function () {
    var k = num($('tplSel').value, -1);
    if (k >= 0 && TPL[k]) { ed.value = TPL[k]; curLine = 0; edRender(); }
  });
  $('btnTpl').onclick = function () {
    var k = num($('tplSel').value, -1);
    if (k < 0 || !TPL[k]) { toast('wn', '先选模板', ''); return; }
    ed.value = TPL[k]; curLine = 0; edRender();
    toast('ok', '模板已载入', '确认左侧程序名后点「上传 COMMIT」');
  };
  $('prgSel').onchange = function () { $('prgName').value = $('prgSel').value; };
  $('btnPrgGet').onclick = prgGet;
  $('btnPrgNew').onclick = function () {
    var nm = prgName();
    if (!nm) { toast('wn', '先填程序名', ''); return; }
    act('PRG NEW ' + nm, { human: 'PRG NEW ' + nm, then: function () { ed.value = '!NAME=' + nm + '\n10 SERVO ON\n20 HOME V30\n30 END\n'; curLine = 0; edRender(); prgRefreshList(); } });
  };
  $('btnPrgDel').onclick = function () {
    var nm = prgName();
    if (!nm || !window.confirm('删除程序 ' + nm + ' ?')) return;
    act('PRG DEL ' + nm, { human: 'PRG DEL ' + nm, then: prgRefreshList });
  };
  $('btnUpload').onclick = prgUpload;
  $('btnPrgRun').onclick = function () {
    var nm = prgName();
    act(nm ? 'PRG RUN ' + nm : 'PRG RUN', { hi: true, human: '运行程序', expect: function () { return st.run === 'RUN'; } });
  };
  $('btnPrgStep').onclick = function () { act('PRG STEP ' + Math.max(1, num($('stepN').value, 1)), { hi: true, human: 'PRG STEP' }); };
  $('btnPrgState').onclick = function () { cmd('PRG STATE').then(parsePrgState, function (e) { toast('er', 'PRG STATE', zhErr(e)); }); };
  /* PLC 页 */
  var zb = document.querySelectorAll('[data-zone]');
  for (i = 0; i < zb.length; i++) {
    zb[i].onclick = function () { wordZone = this.getAttribute('data-zone'); renderWords(); wordRead(); dirty = true; };
  }
  $('btnWordRd').onclick = wordRead;
  $('btnWordWr').onclick = wordWrite;
  $('btnMbrd').onclick = function () {
    var c = mbConv();
    if (!c.s) return;
    act('MBRD ' + $('mbArea').value + ' ' + c.s + ' ' + Math.max(1, Math.min(16, num($('mbQty').value, 1))), { human: 'MBRD 读' });
  };
  $('btnMbwr').onclick = function () {
    var c = mbConv(), vs = ($('mbVal').value || '').trim();
    if (!c.s) return;
    if (!vs) { toast('er', 'MBWR 需要值', '逗号分隔，如 1,0,1 或 1200'); return; }
    act('MBWR ' + $('mbArea').value + ' ' + c.s + ' ' + vs.replace(/,+/, ' '), { human: 'MBWR 写' });
  };
  $('mbAddr').addEventListener('input', mbConv);
  $('mbArea').onchange = mbConv;
  $('btnPlcSet').onclick = function () {
    var ip = ($('cfgPlc').value || '').trim();
    if (!/^\d+\.\d+\.\d+\.\d+$/.test(ip)) { toast('er', 'IP 格式不对', ip); return; }
    act('MBCFG PLC ' + ip + ' ' + num($('cfgPlcPort').value, 502), { human: 'PLC 地址 → ' + ip, then: mbCfgRefresh });
  };
  /* 配置页 */
  $('btnCfg').onclick = cfgRefresh;
  $('cfgFilter').addEventListener('input', renderCfg);
  $('btnDh').onclick = function () {
    act('DH ' + num($('dhL1').value, 150) + ' ' + num($('dhL2').value, 140) + ' ' + num($('dhL3').value, 45) +
      ' ' + num($('dhL4').value, 95) + ' ' + num($('dhZ0').value, 45), { human: '下发连杆尺寸 DH' });
  };
  $('btnReboot').onclick = function () {
    if (($('confirmReboot').value || '').trim().toUpperCase() !== 'REBOOT') { toast('er', '需要二次确认', '在左侧输入框敲 REBOOT 再按'); return; }
    act('REBOOT', { human: '重启控制器', then: function () { monOn = false; st.run = '-'; toast('wn', '已重启', '约 10 秒后页面自动重连', 6000); } });
  };
  $('btnFactory').onclick = function () {
    if (($('confirmFactory').value || '').trim().toUpperCase() !== 'FACTORY') { toast('er', '危险操作需输入确认', '请输入 FACTORY（清 NVS + 删点位程序）'); return; }
    act('FACTORY', { human: '恢复出厂', then: function () { cfgRows = []; renderCfg(); monOn = false; } });
  };
  /* 终端页 */
  $('btnSend').onclick = termSend;
  $('btnClr').onclick = function () { $('feed').innerHTML = ''; tstSil = 0; };
  $('termIn').addEventListener('keydown', function (e) {
    if (e.key === 'Enter') { termSend(); return; }
    if (e.key === 'ArrowUp') { if (hi > 0) hi--; $('termIn').value = hist[hi] || ''; e.preventDefault(); return; }
    if (e.key === 'ArrowDown') { if (hi < hist.length - 1) hi++; else hi = hist.length; $('termIn').value = hist[hi] || ''; e.preventDefault(); }
  });
  var qb = $('quickBtns').querySelectorAll('[data-q]');
  for (i = 0; i < qb.length; i++) qb[i].onclick = function () { $('termIn').value = this.getAttribute('data-q'); termSend(); };
  $('btnTstRaw').onclick = function () {
    rawTst = !rawTst;
    this.textContent = rawTst ? '隐藏 TST 原始行' : '显示 TST 原始行';
    this.className = 'b-sm' + (rawTst ? ' sel' : '');
  };
  /* 声明式按钮表。FIXED:[id,命令,说明,标志 h=插队 o=停点动] RD:只读命令
     SET:[按钮id,命令前缀,输入框id,下限,说明]（改完回读 MBCFG） */
  var FIXED = [
    ['btnPrgPause', 'PRG PAUSE', '暂停', 'h'], ['btnPrgResume', 'PRG RESUME', '继续', 'h'],
    ['btnPrgStop', 'PRG STOP', '停止程序', 'ho'], ['btnAbort', 'PRG ABORT', '放弃上传缓冲', ''],
    ['btnPlcReset', 'PLC RESET', '清 Modbus 错误计数', ''], ['btnSaveAll', 'SAVE ALL', '全部落盘', ''],
    ['btnSaveCfg', 'SAVE CFG', '落盘配置', ''], ['btnSavePt', 'SAVE PT', '落盘点位', ''],
    ['btnSavePrg', 'SAVE PRG', '落盘程序', ''], ['btnPtSaveFlash', 'SAVE PT', '点位落盘', '']
  ];
  var RD = [['btnMbCfg', 'MBCFG'], ['btnPlcStat', 'PLC STAT'], ['btnPlcNeed', 'PLC NEED'],
    ['btnPlcWq', 'PLCWQ'], ['btnGripClr', 'GRIP CLR'], ['btnSig', 'SIG GET'],
    ['btnPrgList', 'PRG LIST'], ['btnPtList', 'PT LIST']];
  var SET = [['btnModeSet', 'MBCFG MODE ', 'cfgMode', 0, 'Modbus 模式'],
    ['btnPeriodSet', 'MBCFG PERIOD ', 'cfgPeriod', 10, '轮询周期 ms'],
    ['btnTimeoutSet', 'MBCFG TIMEOUT ', 'cfgTimeout', 50, 'Modbus 超时 ms'],
    ['btnUnitSet', 'MBCFG UNIT ', 'cfgUnit', 1, 'Modbus 从站号']];
  for (i = 0; i < FIXED.length; i++) (function (r) {
    $(r[0]).onclick = function () {
      act(r[1], { hi: r[3].indexOf('h') >= 0, human: r[2],
        optimistic: r[3].indexOf('o') >= 0 ? releaseJog : null });
    };
  })(FIXED[i]);
  for (i = 0; i < RD.length; i++) (function (r) {
    $(r[0]).onclick = function () {
      cmd(r[1]).then(function (ls) { feed('rx', ls.join(' | ')); },
        function (e) { toast('er', r[1] + ' 失败', zhErr(e), 4200); });
    };
  })(RD[i]);
  for (i = 0; i < SET.length; i++) (function (r) {
    $(r[0]).onclick = function () {
      var v = num($(r[2]).value, r[3]);
      if (r[3]) v = Math.max(r[3], v);
      act(r[1] + v, { human: r[4], then: mbCfgRefresh });
    };
  })(SET[i]);
  /* 页面隐藏 → 停推送，回来再开 */
  document.addEventListener('visibilitychange', function () {
    if (document.hidden) {
      if (monOn) cmd('MON STOP').then(function () { monOn = false; }, function () {});
    } else {
      rxTst = 0;
      cmd('STA').then(function () {}, function () {});
      startMon();
      if (page === 'pt') ptRefresh(true);
      dirty = true;
    }
  });
  window.addEventListener('online', function () { connect(); });
  b = $('btnTstRaw');
  b.className = 'b-sm';
}

/* ---- 启动 ---- */
function init() {
  ed = $('ed'); edHl = $('edHl'); lnBox = $('ln'); edScroll = $('edScroll');
  buildOv(); buildJog(); buildBits(); renderWords(); mbConv();
  ed.value = TPL[0];
  curLine = 0;
  edRender();
  bindUI();
  $('fVer').textContent = 'webui v1.0 · ' + wsUrl();
  setInterval(function () {
    var i;
    /* 有新推送就画；没有也至少每 1 秒画一次（停住计时之类的要靠时间走） */
    if (!document.hidden && (dirty || now() - lastPaint > 1000)) {
      dirty = false; lastPaint = now(); renderOv();
    }
    for (i = 0; i < sliders.length; i++) {
      var s = sliders[i];
      s.cur.textContent = '当前 ' + fx(st.j[i], 1) + '° / ' + (st.us[i] === null ? '-' : st.us[i]) + ' us';
    }
    for (i = 0; i < calRows.length; i++) calRows[i].us.textContent = st.us[i] === null ? '-' : String(st.us[i]);
    if (tstSil > 4 && page === 'term' && !rawTst) { feed('pu', 'TST 折叠 ' + tstSil + ' 行（点右上「显示 TST 原始行」看全部）'); tstSil = 0; }
    updFoot();
  }, 200);
  connect();
}
if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
else init();
})();
