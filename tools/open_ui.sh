#!/bin/bash
# 在 kj-ubuntu 桌面上以应用窗口打开 Web 界面（远程桌面查看用）。已打开则先关闭再重开（加载新版前端）。
# 用法：tools/open_ui.sh [端口，默认 8080 = 原生网关；18082 = 过渡期旧接口兼容层]
PORT=${1:-8080}
PROFILE="$HOME/.config/micromani-ui-chrome"          # 独立配置目录，避免与日常 Chrome 配置冲突
pkill -f -- "--user-data-dir=${PROFILE}( |$)" 2>/dev/null
sleep 1
export DISPLAY=${DISPLAY:-:1}
export XAUTHORITY=${XAUTHORITY:-/run/user/$(id -u)/gdm/Xauthority}
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/run/user/$(id -u)}
export DBUS_SESSION_BUS_ADDRESS=${DBUS_SESSION_BUS_ADDRESS:-unix:path=$XDG_RUNTIME_DIR/bus}
nohup google-chrome --user-data-dir="$PROFILE" --no-first-run --no-default-browser-check --start-maximized \
  --app="http://127.0.0.1:${PORT}/" > /tmp/micromani_ui_chrome.log 2>&1 < /dev/null &
echo "界面已在桌面打开：http://127.0.0.1:${PORT}/"
