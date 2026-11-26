#!/usr/bin/env bash
set -eu

carton_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
carton_python="$carton_root/environment/labelme/bin/python"
carton_images="$carton_root/annotation_task/images"
carton_output="$carton_root/annotations/round_01"
carton_state="$carton_root/logs/labelme_runtime"

if [[ ! -x "$carton_python" ]]; then
    printf 'CARTON-03 专用 LabelMe 环境不可用。详见 %s。\n' "$carton_root/reports/CARTON-03_人工标注准备报告.md" >&2
    exit 1
fi

if [[ "${1:-}" == "--version" && $# == 1 ]]; then
    QT_API=pyqt5 MPLCONFIGDIR="$carton_root/environment/matplotlib" \
        "$carton_python" -B -I "$carton_root/scripts/labelme_entry.py" --version
    exit
fi
if [[ $# != 0 ]]; then
    printf '用法: bash scripts/launch_labelme.sh [--version]\n' >&2
    exit 2
fi
if [[ -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
    printf '请在 Ubuntu 图形会话的终端运行本脚本。\n' >&2
    exit 1
fi
carton_storage="$(findmnt -n -T "$carton_root" -o UUID,FSTYPE)"
if [[ "$carton_storage" != "32eb02e3-31f1-42c4-9b1a-6af81f5751e3 ext4" || ! -d "$carton_output" || ! -w "$carton_output" ]]; then
    printf 'CARTON-03 的 SSD 或注释目录不可写，启动停止。\n' >&2
    exit 1
fi

mkdir -p -- "$carton_state/config" "$carton_state/cache" "$carton_state/data" "$carton_state/state" "$carton_state/matplotlib"
cd -- "$carton_state"
export QT_API=pyqt5 XDG_CONFIG_HOME="$carton_state/config" XDG_CACHE_HOME="$carton_state/cache"
export XDG_DATA_HOME="$carton_state/data" XDG_STATE_HOME="$carton_state/state"
export MPLCONFIGDIR="$carton_state/matplotlib"
printf '图像目录 %s\nJSON 输出 %s\n日志目录 %s\n' "$carton_images" "$carton_output" "$carton_state"
exec "$carton_python" -B -I "$carton_root/scripts/labelme_entry.py" "$carton_images" \
    --config "$carton_root/environment/labelme_config.yaml" --output "$carton_output" \
    --logger-level info >> "$carton_state/labelme.log" 2>&1
