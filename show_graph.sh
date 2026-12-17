#!/usr/bin/env bash
# 主入口不依赖 ROS。实时模式只读 ROS 图，--demo 另启本项目的仿真。
set -eo pipefail
root=$(cd -- "$(dirname -- "$0")" && pwd)
graph="$root/src/wheelleg_nav/graph"
usage() {
    cat <<'EOF'
bash show_graph.sh                       查看原生截图和正交分图（离线）
bash show_graph.sh --live [auto|map|nav|stereo|scan|legs|lock|all]
                                         连接运行中的仿真，分组查看实时 rqt_graph
bash show_graph.sh --rqt                 打开原版 rqt_graph
bash show_graph.sh --demo [--rough]      同时启动仿真和实时图（Ctrl+C 停止）
bash show_graph.sh --capture 目录        记录当前阶段的 JSON、DOT 和 Qt 画面
bash show_graph.sh --render 目录         用两个阶段的采集文件生成离线图
bash show_graph.sh --check               核对仓库中的计算图与采集数据
实验域默认 61。可用 LAB_DOMAIN=75 bash show_graph.sh --live 指定。
EOF
}
mode=$1
if (( $# )); then shift; fi
case "$mode" in
    -h|--help) usage; exit 0 ;;
    ""|--offline)
        file="$graph/example/index.html"
        [[ -r "$file" ]] || { echo "缺少 $file，请保留整个 graph 目录。" >&2; exit 1; }
        printf '离线计算图  %s\n' "$file"
        if [[ -n "$DISPLAY$WAYLAND_DISPLAY" ]] && command -v xdg-open >/dev/null; then
            exec xdg-open "$file"
        fi
        echo '当前终端没有桌面或 xdg-open。可直接用浏览器打开上面的 HTML 文件。'
        exit 0 ;;
    --check) exec python3 "$graph/diagrams.py" "$graph/example" --check ;;
    --render)
        [[ $# == 1 ]] || { usage >&2; exit 2; }
        exec python3 "$graph/diagrams.py" "$1" ;;
    --capture|--live|--demo|--rqt) ;;
    *) usage >&2; exit 2 ;;
esac
if [[ -z "$DISPLAY$WAYLAND_DISPLAY" && "$mode" != --capture && "$QT_QPA_PLATFORM" != offscreen ]]; then
    echo '实时窗口需要图形桌面。无界面可以使用 --capture 或查看离线图。' >&2
    exit 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo '实时图需要 ROS 2 Humble。离线图可以用 bash show_graph.sh 查看。' >&2
    exit 1
fi
source /opt/ros/humble/setup.bash
export LAB_DOMAIN="${LAB_DOMAIN:-${ROS_DOMAIN_ID:-61}}"
export ROS_DOMAIN_ID="$LAB_DOMAIN" ROS_LOCALHOST_ONLY=1
if ! command -v rqt_graph >/dev/null || ! command -v dot >/dev/null; then
    echo '实时视图需要 ros-humble-rqt-graph 和 graphviz。' >&2
    exit 1
fi
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  ROS_LOCALHOST_ONLY=1"
case "$mode" in
    --rqt) exec rqt_graph "$@" ;;
    --live)
        [[ $# -le 1 ]] || { usage >&2; exit 2; }
        exec /usr/bin/python3 "$graph/live.py" --view "${1:-auto}" ;;
    --capture)
        [[ $# == 1 ]] || { usage >&2; exit 2; }
        export QT_QPA_PLATFORM=offscreen QT_SCALE_FACTOR=1.5
        exec /usr/bin/python3 "$graph/live.py" --capture "$1" ;;
    --demo)
        [[ $# == 0 || ( $# == 1 && $1 == --rough ) ]] || { usage >&2; exit 2; }
        /usr/bin/python3 "$graph/live.py" --view auto &
        viewer=$!
        close_graph() {
            kill -TERM "$viewer" 2>/dev/null || true
            wait "$viewer" 2>/dev/null || true
        }
        trap close_graph EXIT
        bash "$root/run_lab.sh" "$@" ;;
esac
