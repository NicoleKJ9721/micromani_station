#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="sim"
PORT="8080"
OPEN_BROWSER="1"
EXTRA_ARGS=()

usage() {
  cat <<'EOF'
一键启动 micromani_station 上位机并自动打开 Web 界面

用法：
  ./start_station.sh              默认无硬件仿真模式（端口 8080），就绪后自动打开浏览器
  ./start_station.sh --sim        显式指定无硬件仿真模式
  ./start_station.sh --real       真机模式（使用 config/sides.yaml 启动 station.launch.py）
  ./start_station.sh --port 8090  指定 Web 端口
  ./start_station.sh --no-browser 仅启动服务，不自动打开浏览器
  ./start_station.sh -- [其他参数] 透传给 sim_station.py 或 ros2 launch
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --sim)
      MODE="sim"
      shift
      ;;
    --real)
      MODE="real"
      shift
      ;;
    --port)
      PORT="${2:?--port 需要指定端口号}"
      shift 2
      ;;
    --no-browser)
      OPEN_BROWSER="0"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    --)
      shift
      EXTRA_ARGS+=("$@")
      break
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

URL="http://127.0.0.1:${PORT}/"

open_browser() {
  if [[ "$OPEN_BROWSER" != "1" ]]; then
    return 0
  fi
  if command -v google-chrome >/dev/null 2>&1; then
    nohup google-chrome --app="$URL" >/dev/null 2>&1 </dev/null &
  elif command -v xdg-open >/dev/null 2>&1; then
    nohup xdg-open "$URL" >/dev/null 2>&1 </dev/null &
  elif command -v firefox >/dev/null 2>&1; then
    nohup firefox "$URL" >/dev/null 2>&1 </dev/null &
  else
    echo "[start_station] 未检测到可用浏览器，请手动访问：${URL}"
  fi
}

WAITER_PID=""
CHILD_PID=""
STOPPING=0

forward_signal() {
  STOPPING=1
  if [[ -n "$CHILD_PID" ]] && kill -0 "$CHILD_PID" 2>/dev/null; then
    # 向子进程所在的整个进程组广播 SIGINT，与终端按 Ctrl+C 行为一致
    kill -INT -- "-${CHILD_PID}" 2>/dev/null || kill -INT "$CHILD_PID" 2>/dev/null || true
  fi
}

on_exit() {
  local code=$?
  if [[ -n "$WAITER_PID" ]]; then
    kill "$WAITER_PID" 2>/dev/null || true
  fi
  if [[ $STOPPING -eq 0 && $code -ne 0 && $code -ne 130 && $code -ne 143 && -t 0 && -t 1 ]]; then
    echo ""
    echo "[start_station] 启动异常退出（exit code ${code}）。按回车键关闭窗口..."
    read -r _
  fi
}
trap forward_signal INT TERM HUP
trap on_exit EXIT

# 若目标端口已有 micromani 网关在运行，直接打开界面避免重复启动冲突
if curl -sf --max-time 1 "http://127.0.0.1:${PORT}/api/config" >/dev/null 2>&1; then
  echo "[start_station] 检测到服务已在 ${URL} 运行，直接打开 Web 界面。"
  open_browser
  exit 0
fi

cd "$ROOT"

# 加载 ROS 2 与项目工作空间环境（临时放宽 set -u 以兼容 ROS setup.bash）
set +u
source /opt/ros/humble/setup.bash
source "${ROOT}/ros2_ws/install/setup.bash"
set -u

if [[ "$OPEN_BROWSER" == "1" ]]; then
  (
    for _ in $(seq 1 60); do
      if curl -sf --max-time 1 "http://127.0.0.1:${PORT}/api/config" >/dev/null 2>&1; then
        echo "[start_station] Web 网关已就绪，正在打开：${URL}"
        open_browser
        exit 0
      fi
      sleep 0.5
    done
    echo "[start_station] 等待 ${URL} 超时，请查看上方日志。"
  ) &
  WAITER_PID=$!
fi

echo "============================================================"
echo "  MicroMani Station 上位机一键启动"
echo "  模式：$( [[ "$MODE" == "real" ]] && echo "真机模式 (config/sides.yaml)" || echo "无硬件仿真模式 (sim_station)" )"
echo "  地址：${URL}"
echo "  停止：按 Ctrl+C 即可安全退出全部节点"
echo "============================================================"

if [[ "$MODE" == "real" ]]; then
  setsid ros2 launch micromani_drivers station.launch.py \
    "config:=${ROOT}/config/sides.yaml" \
    "web_port:=${PORT}" \
    "${EXTRA_ARGS[@]}" &
else
  setsid "${ROOT}/.venv/bin/python" "${ROOT}/tools/sim_station.py" \
    --port "${PORT}" \
    "${EXTRA_ARGS[@]}" &
fi
CHILD_PID=$!

# wait 在收到 trap 信号时会立即返回 >128，继续 wait 直到子进程安全收尾
STATUS=0
while kill -0 "$CHILD_PID" 2>/dev/null; do
  wait "$CHILD_PID" && STATUS=0 || STATUS=$?
done
exit "$STATUS"
