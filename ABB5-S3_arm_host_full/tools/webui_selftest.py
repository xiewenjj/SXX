#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""webui_selftest.py — 内嵌 Web 上位机的静态校验（不需要浏览器）。

跑法:   python3 -I tools/webui_selftest.py
退出码: 0 = 全绿；1 = 有 FAIL

a 零外链：无 http(s)://、无 CDN/字体/图标外链、<link>/<script src> 只指向本地文件
b 协议对齐：页面用到的每条 ACP 命令、每个应答行 tag 都在 docs/02 出现过（解析后做集合差）
c 无 document.write / eval / new Function；innerHTML 拼接的变量必须过 esc()
d 体积：打包内容总字节 ≤ 90 KB
e 一致：webui.h 的数组长度/偏移/内容与源目录逐字节相同
f 引用：index.html 引用的本地文件存在；app.js 里 $('id') 引用的控件都存在
g 语法：node --check（有 node 时）+ python 侧括号/引号/注释配对
h ES 级别：不含 ?. ?? await 等 Android8/iOS12 引擎跑不动的语法
"""
from __future__ import print_function

import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEB = os.path.join(ROOT, 'webui')
DOC = os.path.join(ROOT, 'docs', '02_ACP文本协议.md')
HDR = os.path.join(ROOT, 'firmware', 'esp32s3_arm', 'webui.h')
BUDGET = 90 * 1024
SERVE_EXT = ('.html', '.htm', '.css', '.js', '.json', '.txt', '.svg', '.ico', '.png')
TYPES_BY_EXT = {'.html': 'WEBUI_TYPE_HTML', '.htm': 'WEBUI_TYPE_HTML', '.css': 'WEBUI_TYPE_CSS',
                '.js': 'WEBUI_TYPE_JS', '.json': 'WEBUI_TYPE_JSON', '.txt': 'WEBUI_TYPE_TXT',
                '.svg': 'WEBUI_TYPE_SVG', '.ico': 'WEBUI_TYPE_ICO', '.png': 'WEBUI_TYPE_PNG'}
FONTS = set('system-ui -apple-system Segoe UI Roboto Noto Sans SC Microsoft YaHei PingFang '
            'Heiti Helvetica Arial sans-serif serif monospace ui-monospace Menlo Consolas '
            'Courier New cursive fantasy inherit initial unset revert none'.lower().split())
DOCS = ['02_ACP文本协议.md', '03_MODBUS点表.md', '04_示教指令手册.md']
FAILS = []
NOTES = []
self_struct = ''


def ok(name, cond, detail=''):
    if cond:
        print('  PASS  %s%s' % (name, ('  ' + detail) if detail else ''))
    else:
        print('  FAIL  %s%s' % (name, ('\n        ' + detail) if detail else ''))
        FAILS.append(name)
    return bool(cond)


def note(msg):
    NOTES.append(msg)
    print('  ..    ' + msg)


def read(path):
    with open(path, 'rb') as fh:
        return fh.read()


def readc(path):
    return read(path).decode('utf-8')


def serve_files():
    out = []
    for n in sorted(os.listdir(WEB)):
        p = os.path.join(WEB, n)
        if os.path.isfile(p) and n.lower().endswith(SERVE_EXT) and not n.startswith('.'):
            out.append((n, p))
    return out


# ------------------------------------------------- JS 分词（注释/串/正则）--
OPS = set('(,=:[!&|?{};+-*%^<>~')
KEYW = ('return', 'case', 'typeof', 'in', 'of', 'new', 'delete', 'void', 'do', 'else', 'yield')


def js_split(src):
    """扫描 JS 源码，返回 (去注释后的等长文本, 配对错误信息)。
    认字符串/模板/正则字面量/行注释/块注释——够做括号配平和注释剥离，不是完整解析器。"""
    out = []
    stack = []
    pairs = {')': '(', ']': '[', '}': '{'}
    i, n, line, tail = 0, len(src), 1, ''
    while i < n:
        c = src[i]
        nxt = src[i + 1] if i + 1 < n else ''
        if c == '\n':
            line += 1
            out.append(c)
            i += 1
            continue
        if c == '/' and nxt == '/':
            j = src.find('\n', i)
            j = n if j < 0 else j
            out.append(' ' * (j - i))
            tail += '//'
            i = j
            continue
        if c == '/' and nxt == '*':
            j = src.find('*/', i + 2)
            if j < 0:
                return src, '第 %d 行块注释未闭合' % line
            seg = src[i:j + 2]
            out.append(''.join(ch if ch == '\n' else ' ' for ch in seg))
            line += seg.count('\n')
            i = j + 2
            continue
        if c in '"\'`':
            q, j = c, i + 1
            while j < n:
                if src[j] == '\\':
                    j += 2
                    continue
                if src[j] == '\n' and q != '`':
                    return src, '第 %d 行字符串里有裸换行（引号未闭合）' % line
                if src[j] == q:
                    break
                j += 1
            if j >= n:
                return src, '第 %d 行 %s 引号未闭合' % (line, q)
            seg = src[i:j + 1]
            out.append(seg)
            line += seg.count('\n')
            i, tail = j + 1, q
            continue
        if c == '/' and (not tail or tail[-1] in OPS or tail.rstrip().endswith(KEYW)):
            j, incls = i + 1, False
            while j < n:
                ch = src[j]
                if ch == '\\':
                    j += 2
                    continue
                if ch == '\n':
                    return src, '第 %d 行正则字面量未闭合' % line
                if ch == '[':
                    incls = True
                elif ch == ']':
                    incls = False
                elif ch == '/' and not incls:
                    break
                j += 1
            if j >= n:
                return src, '第 %d 行正则字面量未闭合' % line
            k = j + 1
            while k < n and src[k].isalpha():
                k += 1
            out.append(src[i:k])
            i, tail = k, '/'
            continue
        if c in '([{':
            stack.append((c, line))
        elif c in ')]}':
            if not stack:
                return src, '第 %d 行：多余的 %s' % (line, c)
            o, ol = stack.pop()
            if o != pairs[c]:
                return src, '第 %d 行 %s 与第 %d 行的 %s 不配对' % (line, c, ol, o)
        out.append(c)
        if not c.isspace():
            tail = (tail + c)[-14:]
        i += 1
    if stack:
        return src, '文件尾还有未闭合的 %s（起于行 %d）' % (stack[-1][0], stack[-1][1])
    return ''.join(out), ''


def code_of(name):
    """返回去注释后的源码（HTML/CSS 原样返回）"""
    txt = readc(os.path.join(WEB, name))
    if not name.endswith('.js'):
        return txt, ''
    return js_split(txt)


# ------------------------------------------------------- a) 外链 ---------
def check_no_external():
    print('\n[a] 零外链 / 零外部依赖')
    for name, _p in serve_files():
        if not name.endswith(('.html', '.css', '.js')):
            continue
        txt, _e = code_of(name)
        hits = []
        for m in re.finditer(r'https?://\S*', txt, re.I):
            hits.append('第 %d 行 http(s) 外链 %s' % (txt.count('\n', 0, m.start()) + 1, m.group(0)[:40]))
        for m in re.finditer(r'(?:src|href)\s*=\s*["\']([^"\']+)', txt, re.I):
            v = m.group(1)
            if '://' in v or v.startswith('//') or v.startswith('data:'):
                hits.append('第 %d 行 %s 指向外部' % (txt.count('\n', 0, m.start()) + 1, v[:40]))
        for rx, why in ((r'@import', 'CSS @import'),
                        (r'url\(\s*["\']?\s*[a-z][a-z0-9+.-]*:', 'CSS url() 带协议'),
                        (r'jquery|vue|react|bootstrap|tailwind|unpkg|jsdelivr|cdn\.', '第三方库名'),
                        (r'fonts\.(googleapis|gstatic)|@font-face|google\.analytics', '外部字体/统计')):
            for m in re.finditer(rx, txt, re.I):
                hits.append('第 %d 行 %s' % (txt.count('\n', 0, m.start()) + 1, why))
        for m in re.finditer(r'font(?:-family)?\s*:\s*([^;}\n]+)', txt, re.I):
            for fam in m.group(1).split(','):
                fam = fam.strip().strip('\'"').lower()
                fam = re.sub(r'^\d.*$', '', fam)                 # font: 15px/1.45 这种前缀
                fam = fam.replace('var(--mono)', 'monospace')
                for tok in fam.split():
                    if tok and tok not in FONTS and not tok.startswith('var('):
                        hits.append('第 %d 行 非系统字体族 %r' %
                                    (txt.count('\n', 0, m.start()) + 1, tok))
        ok('%s 无外链/外部资源' % name, not hits, '；'.join(hits[:5]))


# ------------------------------------------- b) ACP 命令 / tag 集合 ------
def doc_sets():
    text = readc(DOC)
    wide = set(re.findall(r'\b[A-Z][A-Za-z0-9]{1,9}\b', readc(DOC)))
    for extra in DOCS[1:]:
        fp = os.path.join(ROOT, 'docs', extra)
        if os.path.exists(fp):
            wide |= set(re.findall(r'\b[A-Z][A-Za-z0-9]{1,9}\b', readc(fp)))
    cmds, tags, in_fence = set(), set(), False
    for line in text.split('\n'):
        if line.strip().startswith('```'):
            in_fence = not in_fence
            continue
        if not in_fence:
            continue
        for q in re.finditer(r'["“]([A-Z][A-Z0-9]{0,8})[ <”"]', line):
            tags.add(q.group(1))
        if '->' not in line:
            continue
        lhs, rhs = line.split('->', 1)
        m = re.match(r'\s*([A-Z][A-Z0-9]{1,8})(?=[\s<|.])', lhs)
        if m:
            cmds.add(m.group(1))
        m2 = re.match(r'\s*"?\[?([A-Z][A-Z0-9]{1,8})(?=[\s<|.])', rhs)
        if m2:
            tags.add(m2.group(1))
    for m in re.finditer(r'([A-Z]{2,}(?:\s*/\s*[A-Z]{2,})+)\s*行', text):
        for t in re.split(r'\s*/\s*', m.group(1)):
            tags.add(t.strip())
    for m in re.finditer(r'推\s+([A-Z]{2,})\s+行', text):
        tags.add(m.group(1))
    if re.search(r'->\s*OK', text):
        tags.add('OK')
    return cmds, tags, wide


def app_verbs():
    """R1 调用点 / R2 多词命令字面量 / R3 单词全大写命令字面量（表格里的命令）"""
    verbs = {}
    for fn in ('app.js', 'index.html'):
        p = os.path.join(WEB, fn)
        if not os.path.exists(p):
            continue
        txt, _e = code_of(fn)
        marks = []
        for m in re.finditer(r'(?:^|[^\w])(?:cmd|ncmd|act|enqueue)\(\s*[\'"]([A-Z][A-Z0-9]{1,8})\b',
                             txt, re.M):
            marks.append((m.group(1), 'cmd'))
        for m in re.finditer(r'[\'"]([A-Z][A-Z0-9]{1,8})\s+[A-Z0-9]', txt):
            marks.append((m.group(1), '多词'))
        for m in re.finditer(r'data-q="([A-Z][A-Z0-9]{1,8})\b', txt):
            marks.append((m.group(1), 'data-q'))
        for v, kind in marks:
            verbs.setdefault(v, []).append('%s(%s)' % (fn, kind))
    return verbs


def app_singles():
    out = {}
    for fn in ('app.js', 'index.html'):
        if not os.path.exists(os.path.join(WEB, fn)):
            continue
        txt, _e = code_of(fn)
        for m in re.finditer(r'[\'"]([A-Z][A-Z0-9]{2,9})[\'"]', txt):
            out.setdefault(m.group(1), fn)
        for m in re.finditer(r'data-(?:q|mode|zone)="([A-Z][A-Z0-9]{2,9})"', txt):
            out.setdefault(m.group(1), fn)
    return out


def app_tags():
    txt = readc(os.path.join(WEB, 'app.js'))   # 哨兵在注释里，这里必须用原文
    b, e = txt.find('==ACP-TAGS-BEGIN=='), txt.find('==ACP-TAGS-END==')
    if b < 0 or e < 0:
        return None, 'app.js 缺少 ==ACP-TAGS-BEGIN/END== 标记'
    return set(m.group(1) for m in re.finditer(r"case '([A-Z][A-Z0-9_]*)'", txt[b:e])), ''


def check_acp():
    print('\n[b] ACP 命令 / 应答 tag 是否都在 docs/02 里')
    dcmd, dtag, dupper = doc_sets()
    verbs = app_verbs()
    singles = app_singles()
    for k in singles:                       # 表格/数组里独立成词的命令也算「用到」
        if k in dcmd:
            verbs.setdefault(k, []).append('单词')
    bad = sorted(v for v in verbs if v not in dcmd)
    ok('命令名 ⊆ docs/02（查到 %d 个用法）' % len(verbs), not bad,
       'docs/02 里没有: ' + ', '.join(bad) if bad else '')
    note('docs/02 命令 %d 个 / 应答 tag %d 个' % (len(dcmd), len(dtag)))
    note('用到的命令: ' + ' '.join(sorted(verbs)))
    if not bad:
        left = sorted(dcmd - set(verbs))
        note('docs/02 有但页面没发的: ' + (' '.join(left) if left else '（无）'))
    bad3 = sorted(k for k in singles if k not in dupper)
    ok('全大写字面量都是文档里出现过的词（值/命令/tag，%d 个）' % len(singles), not bad3,
       'docs/02~04 里没有: ' + ', '.join(bad3) if bad3 else '')
    tags, why = app_tags()
    if tags is None:
        ok('tag 标记存在', False, why)
        return
    badt = sorted(t for t in tags if t not in dtag)
    ok('应答 tag ⊆ docs/02（处理 %d 个）' % len(tags), not badt,
       'docs/02 里没有: ' + ', '.join(badt) if badt else '')
    note('处理的 tag: ' + ' '.join(sorted(tags)))


# ------------------------------------------------------- c) 危险调用 -----
def check_danger():
    print('\n[c] 无 document.write / eval / 未转义 innerHTML')
    for name in ('app.js', 'index.html'):
        if not os.path.exists(os.path.join(WEB, name)):
            continue
        txt, _e = code_of(name)
        hits = []
        for rx, why in ((r'\beval\s*\(', 'eval('), (r'document\s*\.\s*write', 'document.write'),
                        (r'new\s+Function\s*\(', 'new Function()'),
                        (r'setTimeout\s*\(\s*[\'"]', 'setTimeout(字符串)'),
                        (r'insertAdjacentHTML\s*\(', 'insertAdjacentHTML')):
            for m in re.finditer(rx, txt):
                hits.append('第 %d 行 %s' % (txt.count('\n', 0, m.start()) + 1, why))
        for m in re.finditer(r'\.innerHTML\s*=[^;\n]*', txt):
            seg = m.group(0)
            for v in re.finditer(r'\+\s*([A-Za-z_$][\w$.]*)(\s*\()?', seg):
                if not v.group(2):
                    ln = txt.count('\n', 0, m.start()) + 1
                    hits.append('第 %d 行 innerHTML 直接拼变量 %s（应过 esc()）' % (ln, v.group(1)))
        ok('%s 干净' % name, not hits, '；'.join(hits[:5]))


# ------------------------------------------------------- d) 字节预算 -----
def check_size():
    print('\n[d] 大小预算（要塞进 app 分区 PROGMEM）')
    items = serve_files()
    total = sum(os.path.getsize(p) for _n, p in items)
    for n, p in items:
        print('        %-14s %6d B' % (n, os.path.getsize(p)))
    ok('总字节 %d ≤ %d (90 KiB)' % (total, BUDGET), total <= BUDGET,
       '超预算 %d B' % (total - BUDGET) if total > BUDGET else '余量 %d B' % (BUDGET - total))
    ok('总字节 %d ≤ 90000（十进制 KB 口径也过）' % total, total <= 90000,
       '超 %d B' % (total - 90000) if total > 90000 else '余量 %d B' % (90000 - total))
    md = os.path.join(WEB, 'README.md')
    if os.path.exists(md):
        note('README.md %d B 不进包（mkwebui 只打包 %s）' % (os.path.getsize(md), '/'.join(SERVE_EXT)))
    return items


# ------------------------------------------------------- e) 头文件 -----
def parse_header():
    txt = readc(HDR)
    m = re.search(r'WEBUI_BLOB\[\]\s+PROGMEM\s*=\s*\{(.*?)\n\};', txt, re.S)
    if not m:
        return None, None, '找不到 WEBUI_BLOB 数组'
    nums = re.findall(r'\b(\d+)\b', m.group(1))
    blob = bytes(int(x) for x in nums)
    tb = re.search(r'WEBUI_TAB\[[^\]]*\]\s*=\s*\{(.*?)\n\};', txt, re.S)
    if not tb:
        return blob, None, '找不到 WEBUI_TAB 表'
    raw = re.findall(r'\{\s*"([^"]+)"\s*,\s*(\d+)L?\s*,\s*(\d+)L?\s*,\s*"([^"]*)"\s*,\s*'
                     r'([^,]*?)\s*,\s*(\w+)\s*\}', tb.group(1))
    rows = []
    for path, o, ln, mime, dexpr, kind in raw:
        n = re.findall(r'(\d+)L?', dexpr)
        rows.append((path, o, ln, mime, n[-1] if n else '-1', kind))
        if 'WEBUI_BLOB' not in dexpr:
            rows[-1] = (path, o, ln, mime, '-1', kind)   # data 没指进 blob，后面按 offset 判失败
    tot = re.search(r'#define\s+WEBUI_TOTAL_BYTES\s+(\d+)', txt)
    cnt = re.search(r'#define\s+WEBUI_FILE_COUNT\s+(\d+)', txt)
    for i, x in enumerate(nums):
        if int(x) > 255:
            return blob, None, '数组里出现 >255 的数（第 %d 个）' % (i + 1)
    return blob, {'rows': rows, 'total': int(tot.group(1)) if tot else -1,
                  'count': int(cnt.group(1)) if cnt else -1}, ''


def check_header(items):
    print('\n[e] webui.h 与 webui/ 源目录逐字节一致')
    global self_struct
    self_struct = readc(HDR)
    if not os.path.exists(HDR):
        ok('头文件存在', False, '先跑 python3 -I tools/mkwebui.py')
        return
    blob, meta, why = parse_header()
    if blob is None or meta is None:
        ok('解析头文件', False, why)
        return
    byname = dict(items)
    src = b''.join(read(byname[r[0]]) for r in meta['rows'] if r[0] in byname)
    ok('数组长度 %d == 源文件字节和 %d' % (len(blob), len(src)), len(blob) == len(src),
       '差 %d 字节' % (len(blob) - len(src)))
    ok('数组内容按表顺序拼接后逐字节相同', blob == src)
    ok('WEBUI_TOTAL_BYTES 宏 = %d' % len(src), meta['total'] == len(src), '宏里是 %d' % meta['total'])
    ok('WEBUI_FILE_COUNT 宏 = %d' % len(items), meta['count'] == len(items), '宏里是 %d' % meta['count'])
    off, probs = 0, []
    for path, o, ln, mime, doff, macro in meta['rows']:
        p = byname.get(path)
        if int(doff) != int(o):
            probs.append('%s data 指针偏移 %s != offset %s' % (path, doff, o))
        if mime not in ('text/html; charset=utf-8', 'text/css; charset=utf-8',
                        'application/javascript; charset=utf-8', 'text/plain; charset=utf-8',
                        'application/json; charset=utf-8', 'image/svg+xml', 'image/x-icon',
                        'image/png'):
            probs.append('%s 的 Content-Type 奇怪: %s' % (path, mime))
        if 'const char *data;' not in self_struct or 'const char *type;' not in self_struct:
            probs.append('WebRes 缺 data/type 成员（net.cpp 要用 r->data / r->type）')
        if not p:
            probs.append('%s 不在源目录' % path)
            continue
        real = os.path.getsize(p)
        if int(o) != off:
            probs.append('%s offset=%s 应为 %d' % (path, o, off))
        if int(ln) != real:
            probs.append('%s len=%s 应为 %d' % (path, ln, real))
        if read(p) != blob[int(o):int(o) + int(ln)]:
            probs.append('%s 切片内容与源文件不符' % path)
        want = TYPES_BY_EXT.get(os.path.splitext(path)[1].lower())
        if want and want != macro:
            probs.append('%s type=%s 应为 %s' % (path, macro, want))
        off += int(ln)
    miss = [n for n, _p in items if n not in set(r[0] for r in meta['rows'])]
    if miss:
        probs.append('表里缺文件: ' + ', '.join(miss))
    ok('索引表 offset/len/内容/type 正确（%d 项，index.html 在偏移 0）' % len(meta['rows']),
       not probs, '；'.join(probs))
    if meta['rows'] and meta['rows'][0][0] != 'index.html':
        ok('index.html 必须在表首（GET / 直接回它）', False, '表首是 ' + meta['rows'][0][0])


# --------------------------------------------- f) 引用 / id 存在 -------
def check_refs():
    print('\n[f] 本地引用与控件 id')
    html = readc(os.path.join(WEB, 'index.html'))
    ids = set(re.findall(r'id="([^"]+)"', html))
    refs = set(re.findall(r'<link[^>]+href="([^"?#]+)', html)) | \
        set(re.findall(r'<script[^>]+src="([^"?#]+)', html))
    bad = [r for r in refs if not os.path.exists(os.path.join(WEB, r))]
    ok('index.html 引用的 %d 个本地文件都存在' % len(refs), not bad, '缺: ' + ', '.join(bad))
    ok('恰好 1 个 script + 1 个 stylesheet（不引额外库）',
       len(re.findall(r'<script', html)) == 1 and len(re.findall(r'<link', html)) == 1)
    js, _e = code_of('app.js')
    used = set(re.findall(r"\$\('([A-Za-z0-9_:-]+)'\)", js))
    dyn = {'alarmClr2'}            # showAlarm() 里现造的按钮
    miss = sorted(used - ids - dyn)
    ok("app.js 的 $('id') 全部存在（引用 %d 个）" % len(used), not miss,
       'index.html 里缺: ' + ', '.join(miss))
    tabp = [b for b in re.findall(r'data-p="(\w+)"', html)]
    ok('导航 7 页且都有对应 section', len(tabp) == 7 and
       all(('p-' + t) in ids for t in tabp), '页签: ' + ','.join(tabp))
    for sec in re.findall(r'id="p-(\w+)"', html):
        if sec not in tabp:
            ok('section p-%s 有入口' % sec, False, '没有对应导航按钮')
    unused = sorted(ids - used - dyn)
    if unused:
        note('HTML 未被 $() 引用的 id（纯 CSS 钩子/静态块）: ' + ' '.join(unused[:10]) +
             ('…' if len(unused) > 10 else ''))


# ------------------------------------------------------- g) JS 语法 ------
def check_js():
    print('\n[g] JS 语法')
    src = readc(os.path.join(WEB, 'app.js'))
    _code, why = js_split(src)
    ok('括号/引号/注释/正则配对（python 侧 sanity）', not why, why)
    counts = dict((k, len(re.findall(r'\b%s\b' % k, _code)))
                  for k in ('function', 'if', 'for', 'var', 'case'))
    note('计数: ' + '  '.join('%s=%d' % (k, counts[k]) for k in sorted(counts)))
    node = None
    for cand in ('node', 'nodejs'):
        try:
            subprocess.run([cand, '--version'], stdout=subprocess.PIPE,
                           stderr=subprocess.PIPE, check=True)
            node = cand
            break
        except Exception:
            pass
    if node:
        r = subprocess.run([node, '--check', os.path.join(WEB, 'app.js')],
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        ok('%s --check app.js（真语法解析）' % node, r.returncode == 0,
           r.stderr.decode('utf-8', 'replace')[:500])
    else:
        note('环境里没有 node：只做了上面的配对 sanity，没有完整语法解析')


# ------------------------------------------------------ h) ES 级别 -------
def check_es():
    print('\n[h] 老引擎兼容（Android 8 / iOS 12 级）')
    code, _w = code_of('app.js')
    pats = ((r'\?\.', '可选链 ?.'), (r'\?\?=|\|\|=|&&=', '逻辑赋值 ??='),
            (r'[^?\w]\?\?[^?]', '空值合并 ??'), (r'\bawait\b', 'await/顶层 await'),
            (r'\bglobalThis\b|\bstructuredClone\b|\bObject\.hasOwn\b', 'ES2021+ 内置'),
            (r'\.replaceAll\(|\.at\(|\.flatMap\(|\.matchAll\(', 'ES2019+ 方法'),
            (r'\bclass\s+\w+\s*\{[^}]*\w+\s*=', 'class 字段'),
            (r'\bBigInt\b|\btoSorted\(|\bfindLast\(', 'ES2022+ 方法'))
    hits = []
    for rx, why in pats:
        for m in re.finditer(rx, code):
            hits.append('第 %d 行 %s' % (code.count('\n', 0, m.start()) + 1, why))
    ok('app.js 无过新语法（注释已剥离后判定）', not hits, '；'.join(hits[:6]))
    ok('用了 var/let、普通函数为主（function 计数见 [g]）',
       len(re.findall(r'\bfunction\b', code)) > 50)


def main():
    print('=' * 66)
    print('webui 静态自检   源目录 %s' % os.path.relpath(WEB, ROOT))
    print('=' * 66)
    if not os.path.isdir(WEB):
        print('FAIL: 找不到 webui 目录 %s' % WEB)
        return 1
    if not os.path.exists(DOC):
        print('FAIL: 找不到协议文档 %s' % DOC)
        return 1
    check_no_external()
    check_acp()
    check_danger()
    items = check_size()
    check_header(items)
    check_refs()
    check_js()
    check_es()
    print('\n' + '=' * 66)
    if FAILS:
        print('结论: %d 项 FAIL' % len(FAILS))
        for f in FAILS:
            print('  - ' + f)
        return 1
    print('结论: 全部 PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())
