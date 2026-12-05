#!/usr/bin/env bash
# =============================================================================
#  push.sh —— 把这个目录一次性推到 GitHub（只用一次，以后正常 git add/commit/push）
#
#  用法:
#      bash push.sh                      交互式（会问你仓库地址）
#      bash push.sh --dry-run            只打印将要执行的命令，什么都不改
#      bash push.sh --dry-run git@github.com:你/你的仓库.git
#      bash push.sh git@github.com:你/你的仓库.git
#
#  ★ 这个脚本里**没有任何账号、密码、token**。它只调用 git 命令，
#    认证交给 git 自己完成（推荐 SSH key；用 HTTPS 就靠 gh 登录或凭弹窗）。
#    绝对不要把 token 写进 remote URL（形如 https://user:ghp_xxx@github.com/...），
#    那样它会永久留在 .git/config 和 git remote -v 的输出里，等于泄露。
#    本脚本检测到这种写法会直接拒绝。
# =============================================================================
set -euo pipefail

DRY=0
URL="${1:-}"
if [ "${URL:-}" = "--dry-run" ] || [ "${URL:-}" = "-n" ]; then
  DRY=1
  URL="${2:-}"
fi
case "${URL:-}" in
  -h|--help)
    sed -n '2,20p' "$0"
    exit 0
    ;;
esac

STEP=0
say() {
  STEP=$((STEP + 1))
  printf '\n[%d] %s\n' "$STEP" "$*"
}
run() {
  printf '    $ %s\n' "$*"
  if [ "$DRY" = "1" ]; then
    return 0
  fi
  "$@"
}

cd "$(dirname "$0")"
echo "工作目录: $(pwd)"
if [ "$DRY" = "1" ]; then
  echo "*** dry-run 模式：只打印命令，不会真的执行 ***"
fi

# ---------------------------------------------------------------- 0. 前置检查 --
say "检查 git 是否可用"
if ! command -v git >/dev/null 2>&1; then
  echo "没找到 git。先装：Windows 装 Git for Windows；Ubuntu: sudo apt install git"
  exit 1
fi
git --version

if ! git config --global user.name  >/dev/null 2>&1 || [ -z "$(git config --global user.name 2>/dev/null || true)" ]; then
  echo "提示: 你还没设 git 的提交身份，commit 会失败。执行（名字邮箱随便写，会公开在仓库里）:"
  echo "    git config --global user.name  \"你的名字\""
  echo "    git config --global user.email \"you@example.com\""
fi

# ------------------------------------------------------------ 1. 建本地仓库 ----
if git rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  say "这里已经是一个 git 仓库，跳过 git init"
else
  say "当前不是 git 仓库，初始化一个"
  run git init
fi

# ------------------------------------------------------ 2. 忽略项自检（防误伤） --
if [ "$DRY" != "1" ] && [ -f firmware/esp32s3_arm/webui.h ]; then
  say "检查内嵌网页生成物有没有被 .gitignore 误伤"
  if git check-ignore -q firmware/esp32s3_arm/webui.h 2>/dev/null; then
    echo "  ❌ firmware/esp32s3_arm/webui.h 被忽略了。它必须入库（Arduino IDE 直接编译要用）。"
    echo "     看是哪条规则命中:  git check-ignore -v firmware/esp32s3_arm/webui.h"
    echo "     改 .gitignore 后重跑本脚本。"
    exit 1
  fi
  echo "  OK: webui.h 会正常入库"
fi

# ------------------------------------------------------------ 3. 全部加入并首次提交 --
say "把所有文件加入暂存区并做首次提交"
run git add -A
if [ "$DRY" != "1" ]; then
  if git diff --cached --quiet; then
    echo "  没有待提交的改动（工作区干净），跳过 commit"
  else
    COUNT="$(git diff --cached --name-only | wc -l | tr -d ' ')"
    echo "  本次将提交 $COUNT 个文件"
    run git commit -m "初始提交：ESP32-S3 机械臂固件 + PC 上位机 + 云端编译流水线"
  fi
else
  printf '    (dry-run: 若有改动则执行 git commit -m "初始提交：...")\n'
fi

# ---------------------------------------------------------------- 4. 分支改名 --
say "把当前分支统一改名为 main（GitHub 默认分支名； Actions 的触发规则也按 main 写的）"
run git branch -M main

# ---------------------------------------------------------- 5. 确认远程地址 ----
say "准备远程仓库地址"
cat <<'GUIDE'
  先去网页上建一个 **空仓库**（很重要）：
    https://github.com/new
    - Repository name: 自己起，例如 abb5-s3-arm
    - Private / Public 看你需求（Private 也有 Actions 免费额度，见 docs/06 第 8 节）
    - ☑ 勾选 Add a README 请 **不要** 勾！
    - ☑ Add .gitignore / license 请 **不要** 选！
    因为远程一旦有了提交，这里 push 就会被拒（要先 pull --rebase，麻烦）。
GUIDE

if [ -z "${URL:-}" ]; then
  if [ -t 0 ]; then
    printf '  粘贴仓库地址（推荐 SSH 的 git@github.com:用户名/仓库.git）:\n  > '
    read -r URL
  else
    echo "  非交互模式且没给地址。用法: bash push.sh <仓库URL> ；例:"
    echo "    bash push.sh git@github.com:alice/abb5-s3-arm.git"
    exit 2
  fi
fi
URL="$(printf '%s' "$URL" | tr -d ' \t')"
if [ -z "$URL" ]; then
  echo "  地址为空，退出（什么都没改）"
  exit 2
fi

# 安全闸：URL 里不许带凭证
case "$URL" in
  *://*:*@*|*://*token*@*|*ghp_*|*github_pat_*)
    echo "  ❌ 这个地址里带了用户名/密码或 token。别这样——它会明文留在 .git/config 里。"
    echo "     改用 SSH:  git@github.com:用户名/仓库.git"
    echo "     或干净的 HTTPS:  https://github.com/用户名/仓库.git  （认证走 gh auth login / 凭据管理器）"
    exit 1
    ;;
esac
case "$URL" in
  git@github.com:*|https://github.com/*|ssh://git@github.com/*|git://github.com/*) : ;;
  *)
    echo "  ⚠ 地址看起来不是 GitHub 仓库（$URL）。GitHub 仓库形如:"
    echo "      git@github.com:用户名/仓库.git          （SSH，推荐）"
    echo "      https://github.com/用户名/仓库.git      （HTTPS）"
    if [ -t 0 ]; then
      printf '  确定用这个地址吗? [y/N] > '
      read -r OK
      [ "$OK" = "y" ] || [ "$OK" = "Y" ] || { echo "  已取消"; exit 2; }
    fi
    ;;
esac
echo "  使用地址: $URL"
case "$URL" in
  git@github.com:*|ssh://*)
    echo "  （SSH 方式：确认你已经把公钥加到 GitHub → Settings → SSH keys）"
    echo "   测试: ssh -T git@github.com"
    ;;
  https://*)
    echo "  （HTTPS 方式：需要登录。三选一）"
    echo "    a) 装了 GitHub CLI:  gh auth login   ← 最省事，会自动配好凭据"
    echo "    b) 用微软/浏览器的凭据管理器弹窗登录"
    echo "    c) 用 Personal Access Token 当密码（在网页 Settings→Developer settings→"
    echo "       Personal access tokens 生成，勾 repo + workflow 权限），"
    echo "       **push 时当密码输入，不要写进本脚本或 URL**"
    ;;
esac

# ------------------------------------------------------------ 6. 绑定远程 ----
say "绑定 origin"
if [ "$DRY" != "1" ] && git remote get-url origin >/dev/null 2>&1; then
  CUR="$(git remote get-url origin)"
  if [ "$CUR" = "$URL" ]; then
    echo "  origin 已存在且地址相同，不重复添加"
  else
    echo "  origin 已存在，地址是: $CUR"
    if [ -t 0 ]; then
      printf '  改成新地址吗? [y/N] > '
      read -r CHG
      if [ "$CHG" = "y" ] || [ "$CHG" = "Y" ]; then
        run git remote set-url origin "$URL"
      else
        echo "  保持原地址继续 push"
      fi
    else
      echo "  非交互模式：保持原地址继续 push（要换就手动 git remote set-url origin <URL>）"
    fi
  fi
else
  run git remote add origin "$URL"
fi

# -------------------------------------------------------------- 7. 推送 -------
say "推送 main 分支"
run git push -u origin main

say "推送已有的标签（标签会触发 release.yml 自动发 Release）"
if [ "$DRY" != "1" ] && [ -n "$(git tag -l | head -n 1)" ]; then
  git tag -l | sed 's/^/  已有标签: /'
  run git push origin --tags
else
  echo "  还没有标签。想发第一个 Release 就做三步:"
  echo "    1) 确认 VERSION / platformio.ini / CHANGELOG.md 都写了同一个版本号"
  echo "    2) git tag v1.0.0 && git push origin v1.0.0"
  echo "    3) 去仓库的 Actions 页看 release.yml 跑完 → 右侧 Releases 出现安装包"
fi

cat <<'DONE'

============================================================================
 完成。接下来（第一次一定要做）：
   1) 网页上打开这个仓库 → Settings → Actions → General
        - "Actions permissions" 选 Allow all actions and reusable workflows
        - "Workflow permissions" 选 Read and write（发 Release 需要写权限）
        最下面点 Save。不做这一步，workflow 会直接失败或没权限发布。
   2) 仓库顶部 Actions 标签页 → 看三条流水线：
        firmware (esp32-s3, PlatformIO)  → 编固件
        host GUI (PyInstaller, 3 OS)     → 打上位机 exe
        ci tests (python only)           → 语法/自测
      点进任何一条 → 底部 Artifacts 下载产物。
   3) 细节和排错见 docs/06_云端编译与发布.md
 如果是 --dry-run：上面所有以 "$" 开头的命令都还没执行。
============================================================================
DONE
