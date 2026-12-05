#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""mkwebui.py — 把 webui/ 打包成 ESP32 可用的 C 头文件。

用法:
    python3 -I tools/mkwebui.py            # 生成 firmware/esp32s3_arm/webui.h
    python3 -I tools/mkwebui.py --check    # 只校验头文件是否与 webui/ 源目录一致（CI）

规则:
  * 只用 Python 标准库；输出**纯 C 字节数组**（十进制），不依赖任何压缩库。
  * 只打包会被浏览器请求的文件（见 SERVE_EXT）；README.md / *.py / 隐藏文件跳过。
  * 所有文件拼进一个 WEBUI_BLOB，另出一张 WebRes{path, offset, len, type} 索引表。
  * path 已做归一化：无前导 '/'、无查询串；'/' 与空路径由 webui_find() 映射到 index.html。
  * index.html 固定放在偏移 0，因此宏 WEBUI_HTML 直接指向 blob 起始。
"""
from __future__ import print_function

import argparse
import datetime
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_DEFAULT = os.path.join(ROOT, 'webui')
OUT_DEFAULT = os.path.join(ROOT, 'firmware', 'esp32s3_arm', 'webui.h')

# 扩展名 -> (C 类型宏, Content-Type)
TYPES = {
    '.html': ('WEBUI_TYPE_HTML', 'text/html; charset=utf-8'),
    '.htm': ('WEBUI_TYPE_HTML', 'text/html; charset=utf-8'),
    '.css': ('WEBUI_TYPE_CSS', 'text/css; charset=utf-8'),
    '.js': ('WEBUI_TYPE_JS', 'application/javascript; charset=utf-8'),
    '.json': ('WEBUI_TYPE_JSON', 'application/json; charset=utf-8'),
    '.txt': ('WEBUI_TYPE_TXT', 'text/plain; charset=utf-8'),
    '.svg': ('WEBUI_TYPE_SVG', 'image/svg+xml'),
    '.ico': ('WEBUI_TYPE_ICO', 'image/x-icon'),
    '.png': ('WEBUI_TYPE_PNG', 'image/png'),
}
SERVE_EXT = tuple(sorted(TYPES))
INDEX = 'index.html'
BUDGET = 90 * 1024           # 未压缩总字节预算（README 里同一数字）
PER_LINE = 22                # 字节数组每行元素个数


def collect(src):
    """返回 [(归一化路径, 字节)]，index.html 在最前，其余按名字排序。"""
    if not os.path.isdir(src):
        raise SystemExit('找不到源目录: %s' % src)
    picked, skipped = [], []
    for name in sorted(os.listdir(src)):
        full = os.path.join(src, name)
        if not os.path.isfile(full):
            continue
        if name.startswith('.') or name.endswith('~'):
            skipped.append(name)
            continue
        ext = os.path.splitext(name)[1].lower()
        if ext not in SERVE_EXT:
            skipped.append(name)
            continue
        with open(full, 'rb') as fh:
            data = fh.read()
        picked.append((name.replace(os.sep, '/'), data))
    if not picked:
        raise SystemExit('%s 里没有任何可打包的文件' % src)
    picked.sort(key=lambda it: (it[0] != INDEX, it[0]))
    if picked[0][0] != INDEX:
        raise SystemExit('必须有 %s（GET / 要返回它）' % INDEX)
    return picked, skipped


def blob_of(items):
    out = bytearray()
    table = []
    for path, data in items:
        table.append((path, len(out), len(data), TYPES[os.path.splitext(path)[1].lower()]))
        out += data
    return bytes(out), table


def emit_blob_array(data):
    lines = []
    for i in range(0, len(data), PER_LINE):
        chunk = data[i:i + PER_LINE]
        row = ','.join(str(b) for b in bytearray(chunk))
        lines.append('    %s,' % row)
    if lines:
        lines[-1] = lines[-1].rstrip(',')
    return '\n'.join(lines)


def emit_table(table):
    """每行同时给出 offset 与 data 指针：net.cpp 直接用 r->data / r->type，
       而 offset+kind 留给需要按枚举分支或自己算指针的场合。"""
    lines = []
    off = 0
    for path, _o, ln, (macro, mime) in table:
        lines.append('    { "%s", %dL, %dL, "%s", (const char *)WEBUI_BLOB + %dL, %s },'
                     % (path, off, ln, mime, off, macro))
        off += ln
    if lines:
        lines[-1] = lines[-1].rstrip(',')
    return '\n'.join(lines)


def header_text(items, stamp, src_rel):
    data, table = blob_of(items)
    total = len(data)
    longest = max(len(p) for p, _d in items)
    type_macros = sorted(set(m for _p, _o, _l, (m, _c) in table))
    body = []
    w = body.append
    w('/* ============================================================================')
    w(' *  webui.h —— 由 tools/mkwebui.py 自动生成，请勿手工编辑（改 webui/ 再重跑）')
    w(' *  源目录: %s' % src_rel)
    w(' *  生成时间: %s' % stamp)
    w(' *  文件数: %d   总字节: %d   预算: %d   余量: %d' % (len(items), total, BUDGET, BUDGET - total))
    w(' *')
    w(' *  · 全部资源拼成一个 PROGMEM 字节数组 WEBUI_BLOB，WEBUI_TAB[] 按 offset/len 切片。')
    w(' *  · ESP32 上 flash 直接映射地址，用普通指针读即可，无需 pgm_read_*；PROGMEM')
    w(' *    仅为兼容 AVR 风格的写法，非 Arduino 环境也能编译（见下面的兜底 define）。')
    w(' *  · 本头文件自带数据定义（static const），请**只在一个 .cpp** 里 #include，')
    w(' *    多处包含会为每个编译单元各复制一份 %d 字节进 flash（链接器不会合并）。' % total)
    w(' *    若第二个编译单元也想要声明，请在 #include 之前 #define WEBUI_NO_DATA。')
    w(' *  *=== 本文件内容必须与 webui/ 源目录一致；改完请跑: python3 -I tools/mkwebui.py ===*')
    w(' * ============================================================================ */')
    w('#ifndef WEBUI_H')
    w('#define WEBUI_H')
    w('')
    w('#include <stdint.h>')
    w('#ifndef PROGMEM')
    w('#define PROGMEM          /* 非 Arduino 环境下的兜底 */')
    w('#endif')
    w('')
    w('#define WEBUI_GENERATED_AT "%s"' % stamp)
    w('#define WEBUI_FILE_COUNT   %d' % len(items))
    w('#define WEBUI_TOTAL_BYTES  %dL' % total)
    w('#define WEBUI_BUDGET_BYTES %dL' % BUDGET)
    w('#define WEBUI_MAX_PATH     %d      /* 最长资源路径字符数（不含结尾 0）*/' % longest)
    w('')
    for i, macro in enumerate(type_macros):
        w('#define %-16s %d' % (macro, i))
    w('')
    w('typedef struct WebRes {')
    w('    const char *path;      /* 归一化路径：无前导 /、无查询串 */')
    w('    uint32_t    offset;    /* 在 WEBUI_BLOB 中的起始偏移 */')
    w('    uint32_t    len;       /* 字节数（= 响应 Content-Length） */')
    w('    const char *type;      /* Content-Type 字符串，可直接 printf 进响应头 */')
    w('    const char *data;      /* == (const char*)WEBUI_BLOB + offset，白拿来 */')
    w('    uint8_t     kind;      /* WEBUI_TYPE_* 枚举，需要分支判断时用 */')
    w('} WebRes;')
    w('/* 字段命名跟 net.cpp 对齐：它取 r->data / r->len / r->type，')
    w('   老写法 r->offset + r->kind 仍然可用，两者指向同一段 PROGMEM 数据。 */')
    w('')
    if total > 400000:
        w('#error "WEBUI_BLOB 超过 400000 字节，检查是否误打包了大文件"')
    w('')
    w('#ifndef WEBUI_NO_DATA')
    w('')
    w('/* ---- 全部资源拼成的字节数组（index.html 在偏移 0）---- */')
    w('static const uint8_t WEBUI_BLOB[] PROGMEM = {')
    w(emit_blob_array(data))
    w('};')
    w('')
    w('/* ---- 资源索引表 ---- */')
    w('static const WebRes WEBUI_TAB[WEBUI_FILE_COUNT] = {')
    w(emit_table(table))
    w('};')
    w('')
    w('#else   /* WEBUI_NO_DATA: 只要声明，不要重复落地数据 */')
    w('extern const uint8_t WEBUI_BLOB[] PROGMEM;')
    w('extern const WebRes WEBUI_TAB[WEBUI_FILE_COUNT];')
    w('#endif')
    w('')
    w('/* index.html 在偏移 0，可直接把 WEBUI_HTML 当作整页内容（长 WEBUI_INDEX_LEN） */')
    w('#define WEBUI_HTML      ((const char *)WEBUI_BLOB)')
    w('#define WEBUI_INDEX_LEN (%dL)' % len(items[0][1]))
    w('#define WEBUI_AT(i)     (&WEBUI_TAB[(i) < 0 ? 0 : ((i) >= WEBUI_FILE_COUNT ? WEBUI_FILE_COUNT - 1 : (i))])')
    w('#define WEBUI_DATA(i)   ((const char *)WEBUI_BLOB + WEBUI_TAB[i].offset)')
    w('#define WEBUI_KIND(r)   ((r)->kind)')
    w('')
    w('#ifdef __cplusplus')
    w('extern "C" {')
    w('#endif')
    w('')
    w("""/* URI -> 表内路径匹配：忽略查询串/锚点/空白；目录形式补 index.html */
static int webui_uri_eq(const char *uri, const char *path)
{
    while (*uri && *uri != '?' && *uri != '#' && *uri != ' ' && *uri != '\\t' &&
           *uri != '\\r' && *uri != '\\n') {
        if (*uri != *path) return 0;
        uri++; path++;
    }
    if (*path == '\\0') return 1;                  /* x 与 x?a=1 都算命中 */
    if (*path == '/') {                            /* /x/ -> x/index.html */
        const char *a = path, *b = "/index.html";
        while (*b) { if (*a != *b) return 0; a++; b++; }
        return *a == '\\0';
    }
    return 0;
}

/* 查资源："" 与 "/" -> index.html；剥前导斜杠、去查询串。找不到返回 0。 */
static const WebRes *webui_find(const char *uri)
{
    const char *p = uri;
    int i;
    if (!p) return 0;
    while (*p == ' ' || *p == '\\t') p++;
    while (*p == '/') p++;                         /* 前导斜杠全部剥掉 */
    if (*p == '\\0' || *p == '?' || *p == '#' || *p == ' ' || *p == '\\r' || *p == '\\n')
        return &WEBUI_TAB[0];                      /* 根路径 = index.html */
    for (i = 0; i < WEBUI_FILE_COUNT; i++)
        if (webui_uri_eq(p, WEBUI_TAB[i].path)) return &WEBUI_TAB[i];
    return 0;
}""")
    w('')
    w('/* 取 Content-Type（找不到也给个安全的默认值，别让响应头空着） */')
    w('static inline const char *webui_mime(const WebRes *r)')
    w('{')
    w('    return (r && r->type) ? r->type : "text/plain";')
    w('}')
    w('')
    w('#ifdef __cplusplus')
    w('}')
    w('#endif')
    w('')
    w('#endif /* WEBUI_H */')
    w('')
    return '\n'.join(body), total


def main(argv=None):
    ap = argparse.ArgumentParser(description='打包 webui/ 到 firmware/esp32s3_arm/webui.h')
    ap.add_argument('--src', default=SRC_DEFAULT, help='源目录（默认 <repo>/webui）')
    ap.add_argument('-o', '--out', default=OUT_DEFAULT, help='输出头文件路径')
    ap.add_argument('--check', action='store_true', help='只校验已生成头文件是否一致，不写文件')
    args = ap.parse_args(argv)

    items, skipped = collect(args.src)
    rel_src = os.path.relpath(args.src, ROOT).replace(os.sep, '/')

    old = None
    if args.check or os.path.exists(args.out):
        try:
            with open(args.out, 'r', encoding='utf-8') as fh:
                old = fh.read()
        except IOError:
            old = None

    if args.check:
        if old is None:
            print('FAIL: 头文件不存在: %s（先跑 python3 -I tools/mkwebui.py）' % args.out)
            return 1
        # 时间戳必然不同：沿用旧头文件里的生成时间再重排一次，做逐字比对
        stamp = ''
        for line in old.splitlines():
            if line.startswith('#define WEBUI_GENERATED_AT'):
                stamp = line.split('"')[1] if '"' in line else ''
                break
        text, total = header_text(items, stamp or '(unknown)', rel_src)
        if text == old:
            print('OK: webui.h 与 %s 一致（%d 个文件 / %d 字节）' % (rel_src, len(items), total))
            return 0
        # 区分"只差时间戳"与"内容真的过期"
        text2, _t = header_text(items, '#STAMP#', rel_src)
        old2 = old.replace('WEBUI_GENERATED_AT "%s"' % stamp, 'WEBUI_GENERATED_AT "#STAMP#"') if stamp else old
        if text2 == old2:
            print('OK: 仅生成时间戳不同，内容一致')
            return 0
        print('FAIL: webui.h 已与 %s 不一致，请重新生成：python3 -I tools/mkwebui.py' % rel_src)
        _cmp_report(old, text, items)
        return 1

    stamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')
    text, total = header_text(items, stamp, rel_src)
    outdir = os.path.dirname(os.path.abspath(args.out))
    if not os.path.isdir(outdir):
        os.makedirs(outdir)
    with open(args.out, 'w', encoding='utf-8', newline='\n') as fh:
        fh.write(text)
    print('生成 %s' % os.path.relpath(args.out, ROOT))
    for path, _d in items:
        print('  + %-14s %6d B' % (path, len(_d)))
    for name in skipped:
        print('  - 跳过 %s（不是可打包的资源类型）' % name)
    print('合计 %d B / 预算 %d B（余量 %d B）→ 头文件 %d B' %
          (total, BUDGET, BUDGET - total, len(text.encode('utf-8'))))
    if total > BUDGET:
        print('!! 超出预算 %d B，请精简 webui/ 内容' % (total - BUDGET))
        return 2
    return 0


def _cmp_report(old, new, items):
    """简要指出差异位置，方便 CI 日志看。"""
    o = old.splitlines()
    n = new.splitlines()
    diff = 0
    for i in range(max(len(o), len(n))):
        a = o[i] if i < len(o) else '<无>'
        b = n[i] if i < len(n) else '<无>'
        if a != b:
            print('  第 %d 行不同:' % (i + 1))
            print('    现有: %s' % (a[:90] + ('…' if len(a) > 90 else '')))
            print('    应为: %s' % (b[:90] + ('…' if len(b) > 90 else '')))
            diff += 1
            if diff >= 5:
                print('  …（后续差异略）')
                break


if __name__ == '__main__':
    sys.exit(main())
