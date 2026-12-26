#!/usr/bin/env bash
# Start/stop helper for rm-vision-cpp on Raspberry Pi.
# Runtime files are kept under artifacts/ (ignored by Git).
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT" || exit 1

BIN="$ROOT/build/rm-vision-cpp"
ART="$ROOT/artifacts"
PIDFILE="$ART/rm-vision.pid"
LOGFILE="$ART/rm-vision.log"
LOCKFILE="$ART/rm-vision.lock"
mkdir -p "$ART"

usage() {
    cat <<'EOF'
用法：
  ./run.sh start [rm-vision 额外参数...]   后台启动（默认 --config config.toml；有图形会话时加 --display）
  ./run.sh stop                            停止主程序及其 rpicam-vid 子进程
  ./run.sh restart [额外参数...]            重启
  ./run.sh status                          查看运行状态
  ./run.sh logs [行数]                     查看最近日志（默认 80 行）
  ./run.sh foreground [额外参数...]         前台运行，便于直接看终端输出/Ctrl-C
  ./run.sh                                 不带参数：运行中则停止，否则开始后台启动

示例：
  ./run.sh start --no-serial
  ./run.sh start --color blue --no-serial
  ./run.sh logs 120
  ./run.sh stop
EOF
}

read_pid() {
    if [ -r "$PIDFILE" ]; then
        tr -cd '0-9' < "$PIDFILE"
    fi
}

is_our_process() {
    local pid="${1:-}"
    [ -n "$pid" ] || return 1
    kill -0 "$pid" 2>/dev/null || return 1
    [ -r "/proc/$pid/cmdline" ] || return 1
    tr '\0' ' ' < "/proc/$pid/cmdline" | grep -q 'rm-vision-cpp'
}

is_running() {
    local pid
    pid="$(read_pid)"
    is_our_process "$pid"
}

acquire_lock() {
    if command -v flock >/dev/null 2>&1; then
        exec 9>"$LOCKFILE"
        if ! flock -n 9; then
            echo "另一个 run.sh 操作正在进行，请稍后重试。"
            exit 1
        fi
    fi
}

start_program() {
    if [ ! -x "$BIN" ]; then
        echo "找不到可执行文件: $BIN"
        echo "请先运行: cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j4"
        return 1
    fi
    local pid
    pid="$(read_pid)"
    if is_our_process "$pid"; then
        echo "程序已在运行，PID=$pid。需要重启请用: ./run.sh restart"
        return 0
    fi
    if [ -n "$pid" ]; then
        echo "清理过期 PID 文件（原 PID=$pid 已不是 rm-vision-cpp）。"
        rm -f "$PIDFILE"
    fi
    {
        echo
        echo "===== $(date '+%F %T') start ====="
    } >> "$LOGFILE"
    local display_args=()
    if [ -n "${DISPLAY:-}" ] || [ -n "${WAYLAND_DISPLAY:-}" ]; then
        display_args=(--display)
    else
        echo "未检测到图形会话（DISPLAY/WAYLAND_DISPLAY 为空）：后台启动不自动加 --display，"
        echo "因此没有曝光滑块。需要预览/滑块请到树莓派桌面终端里运行 ./run.sh start。"
    fi
    if command -v setsid >/dev/null 2>&1; then
        # Close lock fd 9 in the child, record the real session leader PID, then exec.
        setsid bash -c 'exec 9>&-; echo "$$" > "$1"; shift; exec "$@"' _ \
            "$PIDFILE" "$BIN" --config config.toml "${display_args[@]}" "$@" >> "$LOGFILE" 2>&1 < /dev/null &
    else
        nohup bash -c 'exec 9>&-; echo "$$" > "$1"; shift; exec "$@"' _ \
            "$PIDFILE" "$BIN" --config config.toml "${display_args[@]}" "$@" >> "$LOGFILE" 2>&1 < /dev/null &
    fi
    local i
    for i in $(seq 1 30); do
        [ -s "$PIDFILE" ] && break
        sleep 0.05
    done
    pid="$(read_pid)"
    sleep 0.5
    if is_our_process "$pid"; then
        echo "已启动 rm-vision-cpp，PID=$pid"
        echo "PID: $PIDFILE"
        echo "日志: $LOGFILE"
        echo "停止: ./run.sh stop    状态: ./run.sh status"
        return 0
    fi
    echo "启动失败或程序很快退出。最近日志："
    tail -n 30 "$LOGFILE" 2>/dev/null || true
    rm -f "$PIDFILE"
    return 1
}

stop_program() {
    local pid
    pid="$(read_pid)"
    if [ -z "$pid" ]; then
        echo "程序未运行。"
        rm -f "$PIDFILE"
        return 0
    fi
    if ! is_our_process "$pid"; then
        echo "PID=$pid 不是当前 rm-vision-cpp 进程，按过期 PID 文件处理，不发送信号。"
        rm -f "$PIDFILE"
        return 0
    fi
    echo "正在停止 rm-vision-cpp 进程组（PID=$pid）..."
    # Negative PID signals the whole session/process group, including rpicam-vid.
    if ! kill -TERM -- "-$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
    fi
    local i
    for i in $(seq 1 50); do
        if ! kill -0 "$pid" 2>/dev/null; then
            break
        fi
        sleep 0.1
    done
    if kill -0 "$pid" 2>/dev/null; then
        echo "5 秒内未退出，发送 SIGKILL 结束进程组..."
        kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
        sleep 0.2
    fi
    echo "已停止，PID=$pid。"
    echo "===== $(date '+%F %T') stop =====" >> "$LOGFILE"
    rm -f "$PIDFILE"
    return 0
}

show_status() {
    local pid
    pid="$(read_pid)"
    if is_our_process "$pid"; then
        echo "运行中: rm-vision-cpp PID=$pid"
        echo "日志: $LOGFILE"
        return 0
    fi
    if [ -n "$pid" ]; then
        echo "未运行（清理过期 PID 文件 PID=$pid）"
        rm -f "$PIDFILE"
    else
        echo "未运行"
    fi
    return 1
}

show_logs() {
    local lines="${1:-80}"
    case "$lines" in
        ''|*[!0-9]*) echo "行数必须是正整数"; return 1 ;;
    esac
    if [ ! -f "$LOGFILE" ]; then
        echo "还没有日志: $LOGFILE"
        return 1
    fi
    tail -n "$lines" "$LOGFILE"
}

cmd="${1:-toggle}"
if [ "$#" -gt 0 ]; then
    shift
fi

case "$cmd" in
    -h|--help|help)
        usage
        ;;
    start)
        acquire_lock
        start_program "$@"
        ;;
    stop)
        acquire_lock
        stop_program
        ;;
    restart)
        acquire_lock
        stop_program || exit 1
        start_program "$@"
        ;;
    status)
        show_status
        ;;
    logs)
        show_logs "$@"
        ;;
    foreground)
        if [ ! -x "$BIN" ]; then
            echo "找不到可执行文件: $BIN"
            exit 1
        fi
        if [ -n "${DISPLAY:-}" ] || [ -n "${WAYLAND_DISPLAY:-}" ]; then
            exec "$BIN" --config config.toml --display "$@"
        else
            echo "未检测到图形会话：前台运行不自动加 --display（无曝光滑块）。"
            exec "$BIN" --config config.toml "$@"
        fi
        ;;
    toggle)
        acquire_lock
        if is_running; then
            stop_program
        else
            start_program
        fi
        ;;
    *)
        echo "未知命令: $cmd"
        usage
        exit 2
        ;;
esac
