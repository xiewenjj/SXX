#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ABB5-S3 PC 上位机（Tkinter GUI）打包脚本 —— PyInstaller 参数的唯一真相来源。

为什么要这么一个脚本：以前 PyInstaller 的一长串参数散在 CI 的 YAML、README、
你自己的命令历史里，改一个地方忘另一个，最后本地能跑、CI 打出来的 exe 缺文件。
现在 **本地和 CI 跑的是同一条命令**：

    python packaging/build_host.py              # 打包 + 生成当前平台的压缩包
    python packaging/build_host.py --dry-run    # 只打印将要执行的命令，不真打
    python packaging/build_host.py --entry host/abb_host.py --icon none

产物（在 packaging/dist/ 下，已被 .gitignore 忽略）：

    abb-host-gui/
      abb-host-gui.exe          ← Windows
      启动先看.txt
      SHA256SUMS.txt
    abb-host-gui-win64.zip      ← 给人下载的那个包

要点（都是踩过的坑）：

* PyInstaller **不能交叉编译**。在 Linux 上打不出 Windows 的 .exe。所以
  `.github/workflows/host-gui.yml` 用三个系统的 runner 各打各的包。
* 本项目 host/ 只用 Python 标准库，所以 **不需要** `--collect-all` /
  `--hidden-import` 之类的堆料；加了反而把包撑大、把无关模块拖进去。
  Tkinter 的 tcl/tk 数据文件由 PyInstaller 自带的 hook 处理。
* --onefile 解开到临时目录运行，Windows Defender 有时会报误报（见“启动先看.txt”）。
"""

from __future__ import annotations

import argparse
import io
import hashlib
import os
import platform
import shutil
import subprocess
import sys
import tarfile
import time
import zipfile
from pathlib import Path

APP_NAME = "abb-host-gui"

# 入口候选：docs/07 定的是 gui_app.py（GUI 只做界面，协议在 core.py）；
# docs/00 早期写的 abb_host.py 也兜一下，免得别人改名这边就编不出来。
ENTRY_CANDIDATES = ["host/gui_app.py", "host/abb_host.py", "host/main.py"]

ICON_CANDIDATES = ["packaging/abb.ico", "packaging/app.ico", "host/abb.ico"]

# 允许出现在 host/ 里的“非标准库但不是第三方”的名字（本工程自己的模块）
LOCAL_MODULES = {"core", "gui", "gui_app", "abb_host", "abb5s3", "packaging", "tools"}


# --------------------------------------------------------------------------- #
# 小工具
# --------------------------------------------------------------------------- #
def repo_root() -> Path:
    """仓库根 = 本脚本所在目录的上一级（packaging/../）。"""
    return Path(__file__).resolve().parent.parent


def rel(p: Path) -> str:
    try:
        return str(p.relative_to(repo_root()))
    except ValueError:
        return str(p)


def sha256_of(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def human_size(n: int) -> str:
    x = float(n)
    for unit in ("B", "KB", "MB", "GB"):
        if x < 1024.0 or unit == "GB":
            return "%.1f %s" % (x, unit)
        x /= 1024.0
    return "%d B" % n


def platform_tag(force_machine: str = "") -> str:
    """决定压缩包名字里的平台段。可用 --suffix 强行覆盖。"""
    system = platform.system().lower()
    machine = (force_machine or platform.machine()).lower()
    if system.startswith("win"):
        return "win64" if machine in ("amd64", "x86_64") else "win-" + machine
    if system == "darwin":
        return "macos-arm64" if machine in ("arm64", "aarch64") else "macos-x86_64"
    if machine in ("x86_64", "amd64"):
        return "linux-x86_64"
    if machine in ("aarch64", "arm64"):
        return "linux-aarch64"
    return "linux-" + machine


def archive_kind(tag: str) -> str:
    """Windows/macOS 用 zip（双击就能看），Linux 用 tar.gz（保权限位最稳）。"""
    return "tar.gz" if tag.startswith("linux") else "zip"


# --------------------------------------------------------------------------- #
# 标准库体检（只提醒，不拦门）
# --------------------------------------------------------------------------- #
def check_stdlib_only(entry: Path) -> list:
    """扫 host/ 下的 import，把既不是标准库也不是本工程模块的名字列出来。"""
    import ast

    stdlib = set(getattr(sys, "stdlib_module_names", ()))
    stdlib |= set(getattr(sys, "builtin_module_names", ()))
    stdlib |= {"__future__"}
    root = repo_root()
    host_dir = entry.parent
    offenders = []
    if not host_dir.is_dir():
        return offenders
    # 同仓库的模块名一律算“自己人”（例如测试里的 fake_core.py、子包 gui/）
    local = set(LOCAL_MODULES)
    for p in host_dir.rglob("*.py"):
        local.add(p.stem)
    for p in host_dir.iterdir():
        if p.is_dir() and (p / "__init__.py").is_file():
            local.add(p.name)
    local.add(host_dir.name)
    for py in sorted(host_dir.rglob("*.py")):
        try:
            tree = ast.parse(py.read_text(encoding="utf-8-sig"), filename=str(py))
        except (SyntaxError, UnicodeDecodeError, OSError) as exc:
            offenders.append("%s: 解析失败 %s" % (rel(py), exc))
            continue
        nodes = []
        nodes += [n for n in ast.walk(tree) if isinstance(n, ast.Import)]
        nodes += [n for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)]
        for node in nodes:
            if isinstance(node, ast.ImportFrom):
                if node.level:          # from . import x —— 相对导入，自己人
                    continue
                top = (node.module or "").split(".")[0]
            else:
                top = ""
                for alias in node.names:
                    top = alias.name.split(".")[0]
            if not top:
                continue
            if top in stdlib or top in local:
                continue
            offenders.append("%s:%d 导入了非标准库模块 '%s'"
                             % (rel(py), node.lineno, top))
    return offenders


# --------------------------------------------------------------------------- #
# PyInstaller 命令构造（**唯一**一处拼参数的地方）
# --------------------------------------------------------------------------- #
def build_pyinstaller_args(entry: Path, icon: Path, out_dir: Path, work_dir: Path,
                           name: str, extra: list) -> list:
    args = [
        sys.executable, "-m", "PyInstaller",
        "--noconfirm",
        "--clean",
        "--onefile",            # 单文件：一个 exe，免安装
        "--noconsole",          # 不弹黑色控制台窗口（= --windowed / --disable-console）
        "--name", name,
        "--paths", str(entry.parent),   # 让 PyInstaller 能找到 host/ 里的 core.py、gui/
        "--distpath", str(out_dir),
        "--workpath", str(work_dir / "build"),
        "--specpath", str(work_dir),
    ]
    if icon is not None:
        args += ["--icon", str(icon)]
    args += list(extra)
    args += [str(entry)]
    return args


def exe_name(name: str) -> str:
    return name + (".exe" if platform.system().lower().startswith("win") else "")


# --------------------------------------------------------------------------- #
# “启动先看.txt”
# --------------------------------------------------------------------------- #
README_TEMPLATE = """{bar}
 {title} —— 启动前先看这一页
{bar}

这是个免安装的单文件程序，不用装 Python，双击就能跑。但不同系统第一次跑
都会有“警告”，那不代表程序有病毒，看下面对应你系统的那一段。

--------------------------------------------------------------------------
Windows
--------------------------------------------------------------------------
1. 解压（**一定要先解压再运行**，直接在压缩包里双击会因为解到临时目录而失败
   或报 “找不到 xxxx.dll”）。
2. 双击 {exe}。
3. 如果弹出蓝色 “Windows 已保护你的电脑 / SmartScreen”：
   点 [更多信息] → [仍要运行]。
   为什么会有这个提示：程序没有花钱买代码签名证书，微软按“来路不明的新程序”
   对待它。它跟有没有病毒无关。
4. 如果 Windows Defender 报毒/直接删掉文件：
   * 这是 PyInstaller 单文件包的常见误报（它会在 %TEMP% 自我解压）。
   * 处理：把该文件加入“病毒和威胁防护 → 排除项”，或解压到自己建的目录
     （比如 D:\\abb\\）再运行，不要放在 Downloads/Temp 里。
   * 不放心的话先比对校验和：见同目录 SHA256SUMS.txt。

--------------------------------------------------------------------------
macOS（Apple Silicon M 系列）
--------------------------------------------------------------------------
1. 双击 {exe} 会报 “无法打开，因为它来自身份不明的开发者” —— Gatekeeper 拦截，
   因为程序没有做 Apple 公证(notarization)。两种解决办法，任选：
   A. 右键点文件 → [打开] → 再点 [打开]（只需要做一次）。
   B. 终端里进到这个目录后执行：
        chmod +x {exe}
        xattr -dr com.apple.quarantine {exe}
      （`chmod +x` 是因为 zip 解压后可能丢可执行位）
2. 如果是从浏览器下载的，还需要“彻底去掉隔离属性”，否则上面 A/B 之后
   还可能报 “已损坏，无法打开”：
        xattr -dr com.apple.quarantine {exe}
3. macOS 上它是命令行式单文件（不是 .app 图标），建议放在“应用程序”或
   自己的目录里，从 Finder 双击或终端 ./ 执行都可以。

--------------------------------------------------------------------------
Linux
--------------------------------------------------------------------------
    tar xzf {archive}
    cd {dir}
    chmod +x {exe}
    ./{exe}
需要系统装了 Tkinter（Debian/Ubuntu: sudo apt install python3-tk 只在你想
自己跑源码时才需要；这个包是自带的，一般不用装）。如果启动报
`_tkinter.so` 相关错误，说明该 Linux 缺 Tk 运行库，装 `tk` / `python3-tk` 包。

--------------------------------------------------------------------------
连机械臂之前
--------------------------------------------------------------------------
* 机械臂默认 IP 192.168.1.66，ACP 端口 5000，Modbus 502（见 docs/02、docs/03）。
* 电脑和 S3 要在同一个网段（比如电脑设 192.168.1.100 / 255.255.255.0）。
* 上电默认舵机不使能 —— 先在界面上点 [使能] 才会动，急停在 [ESTOP]。
* 版本：{version}   构建时间：{built}
* 这一包是 GitHub Actions 自动编译的，构建日志在仓库的 Actions 页里可以查。
"""


def make_readme(out_dir: Path, name: str, arch: str, folder: str, version: str) -> Path:
    exe = exe_name(name)
    bar = "=" * 74
    text = README_TEMPLATE.format(
        bar=bar,
        title=APP_NAME,
        exe=exe,
        archive=arch,
        dir=folder,
        version=version,
        built=time.strftime("%Y-%m-%d %H:%M:%S UTC", time.gmtime()),
    )
    path = out_dir / "启动先看.txt"
    path.write_text(text, encoding="utf-8", newline="\n")
    return path


# --------------------------------------------------------------------------- #
# 打包成 zip / tar.gz（保留可执行位）
# --------------------------------------------------------------------------- #
def add_to_zip(zf: zipfile.ZipFile, path: Path, arcname: str, exec_bit: bool) -> None:
    info = zipfile.ZipInfo(arcname, date_time=(1980, 1, 1, 0, 0, 0))
    info.compress_type = zipfile.ZIP_DEFLATED
    # 用 unix 外部属性保住 0755，否则 macOS/Linux 解压后要手动 chmod
    info.create_system = 3
    info.external_attr = (0o755 if exec_bit else 0o644) << 16
    zf.writestr(info, path.read_bytes())


def make_archive(files: list, tag: str, out_dir: Path, prefix: str) -> Path:
    kind = archive_kind(tag)
    top = prefix
    if kind == "tar.gz":
        arc = out_dir / ("%s.tar.gz" % prefix)
        with tarfile.open(arc, "w:gz") as tf:
            for path, exec_bit in files:
                ti = tf.gettarinfo(str(path), arcname="%s/%s" % (top, path.name))
                ti.mode = 0o755 if exec_bit else 0o644
                ti.uid = ti.gid = 0
                ti.uname = ti.gname = "abb"
                with path.open("rb") as fh:
                    tf.addfile(ti, fh)
    else:
        arc = out_dir / ("%s.zip" % prefix)
        with zipfile.ZipFile(arc, "w", zipfile.ZIP_DEFLATED) as zf:
            for path, exec_bit in files:
                add_to_zip(zf, path, "%s/%s" % (top, path.name), exec_bit)
    return arc


# --------------------------------------------------------------------------- #
# 主流程
# --------------------------------------------------------------------------- #
def _utf8_stdio():
    """把 stdout/stderr 强制成 UTF-8（实在写不出的字自动变 '?'）。

    为什么专门写这个：Windows 上 sys.stdout 的编码跟随控制台代码页 —— GitHub 的
    windows runner 常见是 cp1252，于是本脚本里任何一句中文 print 都会抛

        UnicodeEncodeError: 'charmap' codec can't encode characters in position 0-1

    把整条 CI 步骤打死（Linux/macOS runner 默认 UTF-8，所以只有 win job 红，很容易被
    误判成“PyInstaller 装不上”）。先试 reconfigure；不可用就退回用底层 buffer 包一层
    errors='replace' 的 TextIOWrapper；再不行由 say() 兜底 ——
    **绝不允许因为“说不出话”而让打包流程失败。**
    """
    for name in ("stdout", "stderr"):
        s = getattr(sys, name, None)
        if s is None:
            continue
        try:
            s.reconfigure(encoding="utf-8", errors="replace")
            continue
        except (AttributeError, ValueError, OSError):
            pass
        try:
            buf = s.buffer                       # 极端环境（stdout 被换成非 TextIOWrapper）的退路
            setattr(sys, name, io.TextIOWrapper(buf, encoding="utf-8", errors="replace",
                                                line_buffering=True))
        except (AttributeError, ValueError, OSError):
            pass


def say(msg="", to_err=False):
    """安全打印：编码再刁钻也不因为打印中文而中断打包。"""
    stream = sys.stderr if to_err else sys.stdout
    try:
        print(msg, file=stream)
    except UnicodeEncodeError:
        enc = getattr(stream, "encoding", None) or "ascii"
        print(str(msg).encode(enc, "replace").decode(enc, "replace"), file=stream)


def main(argv=None) -> int:
    _utf8_stdio()          # 第一件事：别让中文打印把 Windows CI 打挂
    ap = argparse.ArgumentParser(
        prog="build_host.py",
        description="打包 host/ 的 Tkinter 上位机为免安装单文件（本地与 CI 同一条命令）",
    )
    ap.add_argument("--entry", default="", help="GUI 入口 .py（默认在 %s 里找第一个存在的）"
                                                    % ", ".join(ENTRY_CANDIDATES))
    ap.add_argument("--icon", default="", help="图标 .ico/.icns；写 none 或找不到就跳过")
    ap.add_argument("--name", default=APP_NAME, help="输出程序名（默认 %s）" % APP_NAME)
    ap.add_argument("--out-dir", default="", help="产物目录（默认 packaging/dist）")
    ap.add_argument("--work-dir", default="", help="中间文件目录（默认 packaging/build）")
    ap.add_argument("--suffix", default="", help="压缩包平台段，默认自动判定 "
                                                 "(win64 / linux-x86_64 / macos-arm64)")
    ap.add_argument("--version", default="", help="写进“启动先看.txt”的版本号，默认读 VERSION")
    ap.add_argument("--no-archive", action="store_true", help="只打可执行文件，不生成压缩包")
    ap.add_argument("--no-readme", action="store_true", help="不生成 启动先看.txt")
    ap.add_argument("--readme", default="", help="用指定文件代替自动生成的 启动先看.txt")
    ap.add_argument("--extra-file", action="append", default=[],
                    help="额外塞进压缩包的文件，可重复（例如 CHANGELOG.md）")
    ap.add_argument("--dry-run", action="store_true", help="只打印 PyInstaller 命令，不执行")
    ap.add_argument("--check-only", action="store_true", help="只做入口/图标/标准库体检，不打包")
    ap.add_argument("extra", nargs="*",
                    help="其它参数原样传给 PyInstaller（放在 -- 后面），例如 --log-level=DEBUG")
    args = ap.parse_args(argv)

    root = repo_root()
    os.chdir(root)   # 一切路径按仓库根算，CI 里从哪儿调都一样

    # ---- 入口 ---------------------------------------------------------------
    if args.entry:
        entry = Path(args.entry)
        if not entry.is_file():
            print("错误: 指定的入口不存在: %s" % rel(entry), file=sys.stderr)
            return 2
    else:
        entry = None
        for cand in ENTRY_CANDIDATES:
            if Path(cand).is_file():
                entry = Path(cand)
                break
        if entry is None:
            print("错误: 没找到 GUI 入口。已尝试: %s" % ", ".join(ENTRY_CANDIDATES),
                  file=sys.stderr)
            print("      入口文件写好后重跑，或用 --entry 路径 指定。", file=sys.stderr)
            return 3

    # ---- 图标（缺了就跳过，不报错）---------------------------------------------
    icon = None
    if args.icon.lower() == "none":
        pass
    elif args.icon:
        p = Path(args.icon)
        icon = p if p.is_file() else None
    else:
        for cand in ICON_CANDIDATES:
            if Path(cand).is_file():
                icon = Path(cand)
                break
    if icon is None:
        print("提示: 没有图标文件，跳过 --icon（想加就放 packaging/abb.ico）。")

    # ---- 版本 ---------------------------------------------------------------
    version = args.version
    if not version:
        vfile = Path("VERSION")
        version = vfile.read_text(encoding="utf-8").strip() if vfile.is_file() else "unknown"

    out_dir = Path(args.out_dir) if args.out_dir else Path("packaging/dist")
    work_dir = Path(args.work_dir) if args.work_dir else Path("packaging/build")

    print("=" * 72)
    print(" 打包 %s" % APP_NAME)
    print("   入口   : %s" % rel(entry))
    print("   图标   : %s" % (rel(icon) if icon else "(无)"))
    print("   版本   : %s" % version)
    print("   平台   : %s / python %s" % (platform.system(), platform.python_version()))
    print("   产物   : %s" % rel(out_dir))
    print("=" * 72)

    bad = check_stdlib_only(entry)
    if bad:
        print("\n[提醒] host/ 里出现了非标准库导入 —— 打出来的包体积/可移植性会变差：")
        for line in bad:
            print("   ! %s" % line)
        print("   （这一步不拦门。真想强制只用标准库，就把这些依赖去掉或装上再说。）\n")

    cmd = build_pyinstaller_args(entry, icon, out_dir, work_dir, args.name, args.extra)

    if args.dry_run or args.check_only:
        print("将要执行:")
        print("  " + " ".join(repr(c) if " " in c else c for c in cmd))
        if args.check_only:
            print("（--check-only: 未执行 PyInstaller，也没有打包）")
        else:
            print("（--dry-run: 未执行 PyInstaller，也没有打压缩包）")
        return 0

    # ---- 清场 ---------------------------------------------------------------
    exe_path = out_dir / exe_name(args.name)
    if exe_path.exists():
        exe_path.unlink()

    print("\n>> 运行 PyInstaller（可能需要 1-3 分钟）")
    print("   " + " ".join(cmd))
    try:
        proc = subprocess.run(cmd)
    except FileNotFoundError:
        print("\n错误: 找不到 Python 模块 PyInstaller。先装它：", file=sys.stderr)
        print('  python -m pip install "pyinstaller>=6,<7"', file=sys.stderr)
        return 4
    if proc.returncode != 0:
        print("\n错误: PyInstaller 退出码 %d" % proc.returncode, file=sys.stderr)
        print("常见原因：", file=sys.stderr)
        print("  1) 没装 PyInstaller → python -m pip install \"pyinstaller>=6,<7\"", file=sys.stderr)
        print("  2) 入口里有 GUI 之外的第三方依赖没装（pymodbus 之类）→ 本项目不允许，", file=sys.stderr)
        print("     应该改用 host/core.py 里的标准库实现", file=sys.stderr)
        print("  3) 报 Missing module '_tkinter' → 该 Python 没带 Tk（Linux 上装 python3-tk）",
              file=sys.stderr)
        return proc.returncode

    if not exe_path.is_file():
        print("\n错误: PyInstaller 说成功了，但 %s 不存在（版本差异？用 --name 撞车？）"
              % rel(exe_path), file=sys.stderr)
        return 5

    print("\n>> 打包结果: %s  (%s)" % (rel(exe_path), human_size(exe_path.stat().st_size)))

    if args.no_archive:
        return 0

    # ---- 组装压缩包 ----------------------------------------------------------
    tag = args.suffix or platform_tag()
    kind = archive_kind(tag)
    prefix = "%s-%s" % (args.name, tag)
    arch_name = "%s.%s" % (prefix, kind)

    readme = None
    if args.readme:
        readme = Path(args.readme)
        if not readme.is_file():
            print("错误: --readme 指定的文件不存在: %s" % rel(readme), file=sys.stderr)
            return 2
    elif not args.no_readme:
        readme = make_readme(out_dir, args.name, arch_name, prefix, version)

    files = [(exe_path, True)]
    if readme is not None:
        files.append((readme, False))
    for extra in args.extra_file:
        p = Path(extra)
        if p.is_file():
            files.append((p, False))
        else:
            print("提示: 跳过不存在的 --extra-file %s" % extra)

    # 校验和清单
    sums = out_dir / "SHA256SUMS.txt"
    lines = ["# sha256 校验和（发布构建: %s）" % arch_name]
    for path, _ in files:
        lines.append("%s  %s" % (sha256_of(path), path.name))
    sums.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")
    files.append((sums, False))

    arc = make_archive(files, tag, out_dir, prefix)
    print(">> 压缩包: %s  (%s)" % (rel(arc), human_size(arc.stat().st_size)))
    for path, _ in files:
        print("      + %s" % path.name)
    print("\n完成。这个 %s 就是 Actions 上传/Release 挂的文件。" % arc.name)
    return 0


if __name__ == "__main__":
    sys.exit(main())
