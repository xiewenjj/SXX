# webui/ —— ESP32-S3 内嵌 Web 上位机（示教盒）

浏览器直接访问 `http://<臂的 IP>` 就能用的上位机，免安装（手机/平板/PC 都行）。
三个文件全部存在固件 Flash 里，由固件的 HTTP+WebSocket 服务发出去，走的是
`docs/02_ACP文本协议.md` 里那套文本行——和 `telnet ip 5000` 手敲完全等价。

```
index.html   结构 + 7 页静态骨架（总览/手动/点位/程序/PLC/配置/终端）
app.js       全部逻辑：WS 队列、协议解析、渲染、绑定
style.css    深色工业风，纯 CSS 画图标（无字体/图标库）
README.md    本文件——不进包，mkwebui.py 只打包 html/css/js/json/txt/svg/ico/png
```

## 改完怎么生效（必做）

```bash
python3 -I tools/mkwebui.py            # 重新生成 firmware/esp32s3_arm/webui.h
python3 -I tools/webui_selftest.py     # 静态自检，必须全 PASS
python3 -I tools/mkwebui.py --check    # CI 用：验证头文件没过期
```

`webui.h` 是**生成物**，不要手改。只改 webui/ 不重跑生成器，`--check` 会红。
没有 npm / webpack / babel：浏览器直接吃这些源码，生成器只用 Python 标准库。

## 大小预算

当前 **88 435 B / 92 160 B（90 KiB）**，余量约 3.7 KB（按 90000 B 口径还剩 1.6 KB）。
上限的由来：整包要作为 PROGMEM 字节数组塞进 3~4 MB 的 app 分区，还得给固件代码留地方。
生成出来的 `webui.h` 文本约 330 KB（每字节写成十进制），编译进闪存的只有 87.6 KB。

- `tools/webui_selftest.py` 的 [d] 项就是这道门，超了直接 FAIL（两种口径都判：90 KiB 与 90000 B）。
- 要腾地方，优先砍：终端折叠文案、模板程序行数、`style.css` 里没用到的规则（自检会列出
  HTML 里没被 `$('id')` 用到的 id）。**别加第三方库**——自检 [a] 项会拦外链。

## 运行时约定（写代码时请保持）

- **只有一个 WebSocket**（`ws://<host>/ws`），所有命令串行：同一时刻只允许一条在途，
  400 ms 无应答重发一次，再失败就报错并放行下一条。急停/点动停止/JOG 走插队（hi）。
- 状态刷新靠 `MON START 10` 推来的 `TST` 行，**不要轮询 `STA`**。页面隐藏发 `MON STOP`。
  `STA` 只在连接后和回到前台时各发一次（冷启动填充）。
- 断线自动重连：1→2→4→5 s 封顶的指数退避，顶栏状态灯同步。
- 目标浏览器：Android 8 / iOS 12 级。只用 ES2016 子集：无 `?.`、`??`、`??=`、class 字段、
  顶层 await；`Promise` 可用。自检 [h] 项会拦。
- 点动按钮 ≥ 48 px 高；`run=ESTOP/ALARM` 时运动控件全部置灰；急停按钮常驻顶栏。

## 生成的 `webui.h` 怎么用

```c
#include "webui.h"                 // 只在一个 .cpp 里 include（数据是 static const，多处包含会各存一份）
const WebRes *r = webui_find(uri); // uri 形如 "/app.js?v=2"；"" 与 "/" 都落到 index.html；找不到返回 NULL
if (r) { send(r->data, r->len); header("Content-Type: %s", r->type); }
```

字段：`path / offset / len / type / data / kind`。
`type` 是 Content-Type 字符串、`data` 是指向 PROGMEM 的指针——这两个是照着
`net.cpp` 里 `r->type ? r->type : mimeFor(r->path)` 和 `c.pgSrc = r->data` 的写法放的；
`offset` + `kind`（`WEBUI_TYPE_*` 枚举）留给需要自己算偏移或按类型分支的场合，两组指向同一段数据。
ESP32 上 flash 直接映射，普通指针读就行，不用 `pgm_read_*`。
另有 `WEBUI_TOTAL_BYTES / WEBUI_FILE_COUNT / WEBUI_GENERATED_AT / WEBUI_HTML / WEBUI_AT(i) / webui_mime(r)`。
`webui_find()` 自带归一化：剥前导 `/`、砍掉 `?查询串` 与 `#锚点`、目录形式补 `index.html`，
`..` 进不去（`/../../etc/passwd` 返回 NULL）。

## 服务端要满足这 5 件事（给写固件 HTTP/WS 的人对齐）

1. **`GET /` 必须返回 `index.html`**，`Content-Type: text/html; charset=utf-8`。
   查表用 `webui_find(uri)`——它已经做了归一化：剥前导 `/`、去 `?查询串`/`#锚点`、
   空路径与 `/` 都落到 `index.html`，认不出来的返回 `NULL`（回 404），`..` 进不去。
2. **Content-Type 要对**，否则手机浏览器会拒绝执行脚本。用 `webui_mime(res)`：
   `text/css; charset=utf-8`、`application/javascript; charset=utf-8`。
   静态资源可以带 `Cache-Control: max-age=86400`；页面本体建议 `no-store`（现场改完能立刻看到）。
3. **`GET /favicon.ico` 回 204（或 200 + 空 body）**。浏览器一定会请求它，
   返回 404 会让固件日志刷屏，某些浏览器还会重试。
4. **WebSocket 升级要正确回 `Sec-WebSocket-Accept`**：
   `base64(SHA1(<Sec-WebSocket-Key> + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"))`，
   响应 `101 Switching Protocols`。key 原样取用（去尾部空格再拼），大小写敏感。
5. **WS 帧按文本帧（opcode 0x1）收发**，且：
   - 本页面**只用单帧**，不分片（不会发 continuation/opcode 0x0），固件可以不支持分片重组；
   - 上行 payload **≤ 1200 B**（含结尾 `\r\n`；程序上传是**一行一帧**，绝不会超）；
   - 一帧 = 一行命令，行尾带 `\r\n`；服务端也请按"一行一帧"回，别把多行拼一帧
     （页面能容忍拼帧与拆帧，但固件侧按行 flush 最简单）；
   - 客户端会发 ping/close，请回 pong 或直接忽略 ping 而不影响后续数据；
   - 掩码：浏览器发来的帧**一定带 mask**，固件必须解掩码；服务端→客户端不要掩码。
   - 另外：`PRG BEGIN` 之后的**源码行必须静默收下**（不回 `OK`），只有 `END.` 回
     `OK bytes=… lines=…`。否则页面的串行队列会被多余的空 `OK` 提前放行。

## 已验证 / 未验证

*已验证*（见 `tools/webui_selftest.py` 输出）：无外链、ACP 命令与应答 tag 全在 docs/02 内、
无 `eval`/`document.write`、体积、`webui.h` 与源目录逐字节一致、id 引用齐全、
`node --check` 语法通过、老引擎语法子集。
另外用 node + 假 DOM + 假固件跑过一遍协议行为（引导序列、单行/多行 TST 解析、
串行与超时重发、ERR 中文化、JOG 按下/松手、`PRG BEGIN…END.→COMMIT` 上传顺序、
断线重连、停住未推进横幅），55 项断言全过。该脚本是临时验证件，不在交付清单里，故未随仓库保留。

*本环境无法验证*：**真实浏览器渲染**（布局、触摸手势、`pointer*` 在 iOS 上的实际行为）、
**真实 WS 握手**（需要固件那 5 件事落地）、以及固件端 ACP 的应答细节（`PT GET` 的回包形态、
`TST` 是单行还是分行——页面两种都兼容）。上板第一件事请开「终端」页手敲 `STA` 对一下字段。
