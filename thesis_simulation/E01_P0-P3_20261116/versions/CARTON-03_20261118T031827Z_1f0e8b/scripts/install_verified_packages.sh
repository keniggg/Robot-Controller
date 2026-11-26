#!/usr/bin/env bash
set -eu

carton_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
carton_python="$carton_root/environment/labelme/bin/python"
carton_wheels="$carton_root/environment/wheelhouse"
cd "$carton_root/logs"
export PYTHONNOUSERSITE=1 TMPDIR="$carton_root/environment/pip_tmp" PIP_CONFIG_FILE=/dev/null
export MPLCONFIGDIR="$carton_root/environment/matplotlib" QT_API=pyqt5
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
"$carton_python" -B -I -m pip --disable-pip-version-check --no-cache-dir install \
    --no-index --no-build-isolation --find-links "$carton_wheels" \
    "labelme==5.5.0" "numpy==1.24.4" "scipy==1.10.1" "scikit-image==0.21.0" "Pillow==10.4.0"
"$carton_python" -B -I -m pip --disable-pip-version-check freeze --local > "$carton_root/environment/requirements-installed.txt"
"$carton_python" -B -I "$carton_root/scripts/labelme_entry.py" --version
"$carton_python" -B -I "$carton_root/scripts/labelme_entry.py" --help > "$carton_root/environment/labelme_cli_help.txt"
