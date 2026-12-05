#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
tools/c_fwcheck.py — 固件源码静态交叉检查（本机没有编译器时的替代验证手段）

做四件事：
  1) 括号/花括号配对（剥掉注释与字符串字面量之后）
  2) 每个 #include "xxx.h" 的文件是否真的存在
  3) 收集全工程"定义/声明过的函数名"，再收集"被调用的函数名"，报出没定义的调用
     （能抓到写错的函数名、忘了实现的钩子、拼错的成员调用）
  4) 抓常见的危险写法：裸 while(x==y); 无超时、SPI 在多任务里裸用（人工核对提示）

用法：  python3 -I tools/c_fwcheck.py [固件目录]
退出码：0=通过，1=有 FAIL
"""
import os, re, sys

SKIP_EXT = {'.h': 1, '.cpp': 1, '.ino': 1}

KEYWORDS = set('''if for while switch case default return break continue do else sizeof new delete class struct enum union
typedef static inline virtual public private protected const constexpr volatile extern this throw try catch namespace using
bool char int long short unsigned signed float double void auto register goto template operator friend explicit override
nullptr true false NULLacosf asinf atanf atan2f acos asin ceil ceilf cosh expf floorf fminf fmaxf frexp ldexp
va_start va_end va_list vsnprintf vsprintf
pgm_read_byte pgm_read_word pgm_read_dword PROGMEM ICACHE_RAM_ATTR IRAM_ATTR DRAM_ATTR
strpbrk strcoll strncasecmp memmove strchrnul
F FPSTR PSTR N_ NULL
defined static_assert _Static_assert __has_include
SPIbeginTransaction SPIendTransaction
'''.split())

# Arduino / ESP32 / POSIX / C 运行库里会出现的名字（不够就加，宁可宽松也别误报成"没定义"）
ALLOWED = set('''
delay delayMicroseconds millis micros yield yieldInternal setup loop
pinMode digitalRead digitalWrite digitalToggle analogRead analogWrite
Serial printf sprintf snprintf vsnprintf sscanf atoi atof atol strtol strtoul strtod
min max abs constrain map round lround floor ceil pow sqrt hypot sin cos tan atan atan2 asin acos
fabsf fabsf powf sqrtf sinf cosf tanf atan2f exp log log10 fmod remainder
begin end available read write print println flush setTimeout setClock setPins transfer transfer16
beginTransmission endTransmission requestFrom
beginTransaction endTransaction setFrequency
String c_str length indexOf substring startsWith toInt toFloat toCharArray concat
ESP getFreeHeap getChipModel getCpuFreqMhz restart getSketchSize
xTaskCreate xTaskCreatePinnedToCore vTaskDelay vTaskDelayUntil xTaskGetTickCount
xSemaphoreCreateMutex xSemaphoreTake xSemaphoreGive xSemaphoreCreateBinary xQueueSend xQueueReceive
portMAX_DELAY pdMS_TO_TICKS attachInterrupt detachInterrupt digitalPinToInterrupt
strftime localtime gmtime time mktime rand srand qsort bsearch
strlen strcpy strncpy strcat strncat strcmp strncmp strcasecmp strncasecmp strchr strrchr strstr strtok
strtok_r strspn strcspn strncpy memcpy memmove memset memcmp memchr malloc calloc realloc free
strcasestr strdup strerror sscanf strtol strtoll toupper tolower isdigit isalpha isalnum isspace isxdigit
isprint ispunct toupper tolower
acosf asinf atanf atan2f acos asin ceil ceilf cosh expf floorf fminf fmaxf lroundf roundf nearbyint
va_start va_end va_list pgm_read_byte pgm_read_word PROGMEM F FPSTR PSTR
strpbrk strdup defined static_assert _Static_assert Wire SPI LittleFS Preferences File exists open close mkdir format read write readBytes size name
isDirectory openNextFile remove seek position
fs FS
acosf asinf atanf atan2f acos asin ceil ceilf cosh expf floorf fminf fmaxf frexp ldexp
va_start va_end va_list vsnprintf vsprintf
pgm_read_byte pgm_read_word pgm_read_dword PROGMEM ICACHE_RAM_ATTR IRAM_ATTR DRAM_ATTR
strpbrk strcoll strncasecmp memmove strchrnul
F FPSTR PSTR N_ NULL
defined static_assert _Static_assert __has_include
SPIbeginTransaction SPIendTransaction
'''.split())

def strip_src(s):
    """去注释 + 字符串/字符字面量内容，保留结构（把字面量替换成占位 X）"""
    out = []
    i, n = 0, len(s)
    while i < n:
        c = s[i]
        if c == '/' and i + 1 < n and s[i+1] == '/':
            j = s.find('\n', i)
            i = n if j < 0 else j
        elif c == '/' and i + 1 < n and s[i+1] == '*':
            j = s.find('*/', i + 2)
            i = n if j < 0 else j + 2
            out.append(' ')
        elif c == '"' or c == "'":
            q = c; i += 1
            while i < n:
                if s[i] == '\\': i += 2; continue
                if s[i] == q: i += 1; break
                i += 1
            out.append('"X"' if q == '"' else "'X'")
        else:
            out.append(c); i += 1
    return ''.join(out)

def check(d):
    files = []
    for root, dirs, fs in os.walk(d):
        dirs[:] = [x for x in dirs if x not in ('.pio', 'build', 'dl', 'node_modules')]
        for f in fs:
            if os.path.splitext(f)[1] in SKIP_EXT: files.append(os.path.join(root, f))
    files.sort()
    clean = {}
    fails = warns = 0

    # ---- 1) 配对 ----
    for f in files:
        src = open(f, encoding='utf-8', errors='replace').read()
        c = strip_src(src)
        clean[f] = c
        for a, b in (('{', '}'), ('(', ')'), ('[', ']')):
            if c.count(a) != c.count(b):
                print(f"FAIL {os.path.basename(f)}: '{a}{b}' 不平衡 {c.count(a)}/{c.count(b)}")
                fails += 1
        # 行尾连续反斜杠
        for k, ln in enumerate(src.split('\n'), 1):
            if ln.rstrip().endswith('\\') and ln.rstrip().endswith('\\\\') is False and k > len(src.split('\n')):
                pass

    # ---- 2) include 存在性 ----
    base = os.path.basename
    hdrs = {base(f) for f in files if f.endswith('.h')}
    for f in files:
        raw = open(f, encoding='utf-8', errors='replace').read()
        for m in re.finditer(r'#\s*include\s+"([^"]+)"', raw):
            if m.group(1) not in hdrs:
                print(f"FAIL {base(f)}: #include \"{m.group(1)}\" 不存在")
                fails += 1

    # ---- 3) 调用 vs 定义 ----
    defined = set()
    decl_re = re.compile(r'\b([A-Za-z_][A-Za-z0-9_]*)\s*(?:\([^;{}]*\))?\s*\(', re.S)
    for f in files:
        c = clean[f]
        # 函数定义/声明的名字
        for m in re.finditer(r'(?m)^\s*(?:[\w:<>,\s\*&\)]*?)\b([A-Za-z_][A-Za-z0-9_]*)\s*\(', c):
            defined.add(m.group(1))
        # 类成员定义 Type::name
        for m in re.finditer(r'\b[A-Za-z_][A-Za-z0-9_]*::([A-Za-z_~][A-Za-z0-9_]*)\s*\(', c):
            defined.add(m.group(1))
        # 结构体字段声明里的名字、宏、typedef、变量名也收进来（减少误报）
        for m in re.finditer(r'\b([A-Za-z_][A-Za-z0-9_]*)\b\s*(?:=|;|,|\[)', c):
            defined.add(m.group(1))
        for m in re.finditer(r'\(\*\s*([A-Za-z_][A-Za-z0-9_]*)\s*\)', c):
            defined.add(m.group(1))          # 函数指针变量/typedef
        for m in re.finditer(r'#\s*define\s+([A-Za-z_][A-Za-z0-9_]*)', c):
            defined.add(m.group(1))
        for m in re.finditer(r'\b(?:struct|class|enum)\s+([A-Za-z_][A-Za-z0-9_]*)', c):
            defined.add(m.group(1))

    called = {}
    for f in files:
        c = clean[f]
        for m in re.finditer(r'(?<![\w.>])([A-Za-z_][A-Za-z0-9_]*)\s*\(', c):
            n = m.group(1)
            if n in KEYWORDS: continue
            called.setdefault(n, set()).add(base(f))
    # 成员调用 obj.name( / p->name( 也算已定义（类里声明过即可），单独收集
    member = set()
    for f in files:
        for m in re.finditer(r'(?:\.|->)\s*([A-Za-z_][A-Za-z0-9_]*)\s*\(', clean[f]):
            member.add(m.group(1))
    # 注意：这里**不能**把所有"name("都塞进 member，否则任何被调用的名字都算"已定义"，
    # 这一项检查会永远通过、失去意义。成员调用只认 obj.name( / p->name( 形式。

    undef = []
    for n, where in sorted(called.items()):
        if n in defined or n in ALLOWED or n in member: continue
        undef.append((n, sorted(where)))
    for n, where in undef:
        print(f"FAIL 未定义的函数: {n}  ← 被调用于 {', '.join(where)}")
        fails += 1

    # ---- 4) 危险写法提示 ----
    for f in files:
        c = clean[f]
        for m in re.finditer(r'while\s*\(\s*read8[^)]*\)\s*\{?\s*;|while\s*\([^)]*\)\s*;\s*(?!\")', c):
            print(f"WARN {base(f)}: 无超时的忙等循环 `{m.group(0)[:48].strip()}` —— 确认硬件一定会让它退出")
            warns += 1
        for m in re.finditer(r'\bdelay\s*\(\s*(\d+)\s*\)', c):
            if int(m.group(1)) >= 1000:
                print(f"WARN {base(f)}: delay({m.group(1)}) 在任务里可能饿死别的任务")
                warns += 1
        if f.endswith('.cpp') and re.search(r'\bSPI\.(begin|transfer)', c) and 'netTask' not in c and 'w5500' not in base(f):
            print(f"WARN {base(f)}: 直接用了 SPI，确认它在 netTask 之外的任务里不会被并发调用")
            warns += 1

    # ---- 5) 经典 C++ 错误：case 标签跳过变量初始化（GCC 直接 error）----
    DECL = re.compile(
        r"^\s*(?:(?:const|unsigned|signed|volatile)\s+)*"
        r"(?:int|int8_t|int16_t|int32_t|uint8_t|uint16_t|uint32_t|long|short|char|float|double|bool|size_t|"
        r"Ip4|Pose|MbZone|Top|PrgSt|PrgInfo|Stmt|Args|Opts|Ctx|TeachPoint|AxisCal|Settings|MbStats|"
        r"MbWantWrite|char)\s+[A-Za-z_][A-Za-z0-9_]*(?:\s*=|\s*;|\s*\[)")
    for f in files:
        raw = open(f, encoding='utf-8', errors='replace').read().split('\n')
        c = clean[f].split('\n')
        i = 0
        while i < len(c):
            ln = c[i]
            if re.match(r"^\s*(?:case\s+[\w:]+|default)\s*:", ln) and '{' not in ln.split(':')[-1]:
                depth = 0
                j = i + 1
                while j < len(c):
                    l2 = c[j]
                    if re.match(r"^\s*(?:case\s+[\w:]+|default)\s*:", l2) and depth == 0:
                        break
                    depth += l2.count('{') - l2.count('}')
                    if depth < 0:
                        break
                    if depth == 0 and DECL.match(l2):
                        print(f"FAIL {base(f)}:{j+1} case 标签跳过变量初始化 —— "
                              f"给这条 case 的语句体加花括号：`case X: {{ ... }}`  "
                              f"[{raw[j].strip()[:56]}]")
                        fails += 1
                        break
                    j += 1
                i = j
            else:
                i += 1

    # ---- 6) 用了 strcasecmp/strncasecmp 却没 include <strings.h> ----
    for f in files:
        raw = open(f, encoding='utf-8', errors='replace').read()
        if re.search(r'\b(strcasecmp|strncasecmp|strcasestr|ffs)\s*\(', raw) and '#include <strings.h>' not in raw:
            print(f"WARN {base(f)}: 用了 strcasecmp/strcasestr 但没 #include <strings.h>（部分 core 版本会报未声明）")
            warns += 1

    print(f"\n检查 {len(files)} 个文件：FAIL={fails} WARN={warns}")
    return fails, warns

if __name__ == '__main__':
    d = sys.argv[1] if len(sys.argv) > 1 else 'firmware/esp32s3_arm'
    if not os.path.isdir(d):
        print(f"目录不存在: {d}", file=sys.stderr); sys.exit(2)
    f, w = check(d)
    sys.exit(1 if f else 0)
