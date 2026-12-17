#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname -- "$0")"
usage() {
    cat <<'HELP'
  WheelLeg  /  HEU                             ROS 2 Humble
  ─────────────────────────────────────────────────────────
  1   完整实验        装备舱 → 港区，依次运行
  2   装备舱          建图、巡检、视觉对接与轮足切换
  3   集装箱港区      绕障、对接、上楼、换向、下楼
  4   单独建图        七点巡测，保存 PGM + YAML
  5   近距对接        直接从会合区开始
  6   对接对比        3 种方法 × 4 个工况，自动记录
  7   越障对比        单机双轮 / 合体轮式 / 合体步态
  8   ROS 计算图      离线图册或实时连接
  9   回放中心        浏览随附演示或本地实验记录
  0   退出
  ─────────────────────────────────────────────────────────
  bash demo.sh [编号] [--view full|gui|gz|batch] [--saved]
      [--scene deck|port] [--mode fixed|visual|fusion]
      [--probe solo|wheels|rigid|all] [--graph offline|live|rqt]
      [--dry-run] [--latest]
HELP
}
fail() { echo "提示  $*" >&2; exit 2; }
choose() {
    local key=$1 prompt=$2 fallback=$3 value
    if [[ -n "${!key}" ]]; then return; fi
    if ((interactive)); then
        read -r -p "$prompt [$fallback]  " value || exit 0
    fi
    printf -v "$key" '%s' "${value:-$fallback}"
}
job= view= scene= mode= probe= graph= saved= replay=
preview=0; interactive=0
if [[ $# == 0 ]]; then interactive=1; usage; choose job '选择实验，首次可选 9 看回放' 9; fi
while (($#)); do
    case $1 in
        [0-9]) job=$1 ;;
        --view|--scene|--mode|--probe|--graph)
            (($# >= 2)) || fail "请补全 $1 的参数"
            printf -v "${1#--}" '%s' "$2"; shift ;;
        --latest) replay=2 ;;
        --saved) saved=2 ;;
        --dry-run) preview=1 ;;
        --help|-h) usage; exit 0 ;;
        *) fail '参数有误。运行 bash demo.sh --help 查看可用选项。' ;;
    esac
    shift
done
invoke() {
    printf '  › '; printf '%q ' "$@"; printf '\n'
    if ((preview)); then return 0; fi
    "$@"
}
case "$job" in
    0) exit 0 ;;
    8)
        choose graph '1 离线图册   2 已运行仿真的实时图   3 原版 rqt_graph' 1
        case $graph in
            offline|1) invoke bash show_graph.sh ;;
            live|2) invoke bash show_graph.sh --live ;;
            rqt|3) invoke bash show_graph.sh --rqt ;;
            *) fail '计算图类型无效' ;;
        esac
        exit 0 ;;
    9)
        choose replay '1 随附交互回放   2 本机最近一次回放' 1
        case $replay in
            1) page="$PWD/docs/index.html" ;;
            2) page=$(python3 - <<'PY'
from pathlib import Path
p=Path("runs")
files=list(p.glob("pair-*/轮腿仿真入口.html"))+list(p.glob("*/index.html"))
print(max(files,key=lambda f:f.stat().st_mtime).resolve() if files else "")
PY
);;
            *) fail '回放类型无效' ;;
        esac
        [[ -f "$page" ]] || fail '没有找到对应回放。按 9 并选择 1 可看随附示例。'
        if [[ -n "$DISPLAY$WAYLAND_DISPLAY" ]] && command -v xdg-open >/dev/null; then invoke xdg-open "$page"; else echo "$page"; fi
        exit 0 ;;
    1|2|3) choose saved '1 从头建图   2 载入随附地图，直接开始导航' 1 ;;
    4) choose scene '1 装备舱   2 港区' 2 ;;
    5) choose mode '1 固定对接头   2 视觉控制   3 多传感器融合' 3 ;;
    6) view=batch ;;
    7) choose probe '1 单机双轮   2 合体轮式   3 合体步态   4 依次运行三组' 4 ;;
    *) fail '请输入 0～9。' ;;
esac
if [[ -n $saved ]]; then
    [[ $job =~ ^[123]$ && $saved =~ ^[12]$ ]] || fail '地图选项只适用于实验 1～3'
fi
case $job in
    5|7) choose view '1 Gazebo + 实时图   3 Gazebo   4 后台' 3 ;;
    *) choose view '1 Gazebo + RViz2 + 实时图   2 Gazebo + RViz2   3 Gazebo   4 后台' 2 ;;
esac
flags=(); live=0
case $view in
    1|full) live=1; flags=(--gui --rviz) ;;
    2|gui) flags=(--gui --rviz) ;;
    3|gz) flags=(--gui) ;;
    4|batch) ;;
    *) fail '显示方式无效' ;;
esac
if [[ $job == 5 || $job == 7 ]] && ((${#flags[@]})); then flags=(--gui); fi
args=()
case $job in
    1) args=(--both); if [[ $saved == 2 ]]; then args+=(--saved); fi ;;
    2) if [[ $saved == 2 ]]; then args=(--map-from maps/deck); fi ;;
    3) args=(--rough); if [[ $saved == 2 ]]; then args+=(--map-from maps/port); fi ;;
    4)
        args=(--map-only)
        case $scene in 1|deck) ;; 2|port) args+=(--rough) ;; *) fail '场景无效' ;; esac ;;
    5)
        case $mode in
            1|fixed) args=(--trial fixed) ;; 2|visual) args=(--trial visual) ;;
            3|fusion) args=(--trial fusion) ;; *) fail '对接方法无效' ;;
        esac ;;
    6) args=(--compare) ;;
    7)
        case $probe in
            1|solo) args=(--solo) ;; 2|wheels) args=(--probe wheels) ;;
            3|rigid) args=(--rough --map-from maps/port) ;; 4|all) probe=all ;;
            *) fail '越障方式无效' ;;
        esac ;;
esac
export LAB_DOMAIN="${LAB_DOMAIN:-61}"
[[ $LAB_DOMAIN =~ ^(0|[1-9][0-9]*)$ ]] || fail "LAB_DOMAIN 需要填非负整数。"
if ((!preview)); then
    [[ -n $DISPLAY ]] || fail '相机需要 X11/XWayland 桌面。无桌面可打开 docs/index.html。'
    [[ -f /opt/ros/humble/setup.bash ]] || fail '请先按 README 配置 ROS 2 并执行 bash install.sh。'
fi
if ((live)); then
    if ((preview)); then echo '  › bash show_graph.sh --live'; else
        bash show_graph.sh --live &
        reader=$!
        close_reader() { kill -TERM "$reader" 2>/dev/null || true; wait "$reader" 2>/dev/null || true; }
        trap close_reader EXIT
    fi
fi
echo "  本机实验域 $LAB_DOMAIN   ·   输出目录 runs/   ·   Ctrl+C 结束"
if [[ $job == 7 && $probe == all ]]; then
    out="runs/stairs-$(date +%Y%m%d-%H%M%S)"
    invoke bash run_lab.sh --solo --out "$out/solo" "${flags[@]}"
    invoke bash run_lab.sh --probe wheels --out "$out/wheels" "${flags[@]}"
    invoke bash run_lab.sh --rough --map-from maps/port --out "$out/rigid" "${flags[@]}"
    invoke /usr/bin/python3 src/wheelleg_nav/scripts/stair_controls.py "$out/rigid" "$out/solo" "$out/wheels"
    echo "对比结果  $out/rigid/controls.png"
else
    invoke bash run_lab.sh "${args[@]}" "${flags[@]}"
fi
