#!/usr/bin/env bash
# Run only static P0 operations in a freshly initialized SSD version.
set -euo pipefail
root=${1:?provide a fresh P0 release path}
iface="$(dirname "$root")/SIM-E04-B-IFACE_20261118T154446Z_1fdf3f"
test -f "$root/audit/design_freeze.json"
test ! -e "$root/SHA256SUMS"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=disable
export PYTHONPATH="$root:$(dirname "$iface")/../project/vendor/mujoco-3.2.3"
export MPLCONFIGDIR="$root/logs/matplotlib_cache"
guard="$root/scripts/guarded_static_run.py"
run_dir() {
    local name=$1
    shift
    mkdir "$root/logs/${name}_cwd"
    (
        cd "$root/logs/${name}_cwd"
        "$@"
    ) > "$root/logs/$name.log" 2>&1
}
run_dir source python3 -B "$root/scripts/source_scope_audit.py" --root "$root"
run_dir model_kin python3 -B "$guard" --root "$root" --stage model_kin --script scripts/model_kin_audit.py -- --root "$root" --iface "$iface"
run_dir dynamics python3 -B "$root/scripts/dynamics_audit.py" --root "$root"
fcl_lib=/opt/ros/noetic/lib/x86_64-linux-gnu
run_dir fcl_compile g++ -std=c++14 -O2 -I/opt/ros/noetic/include -I/usr/include/eigen3 \
    "$root/scripts/fcl_translation_probe.cpp" -L"$fcl_lib" -Wl,-rpath,"$fcl_lib" -lfcl -lccd \
    -o "$root/collision/fcl_translation_probe"
ldd "$root/collision/fcl_translation_probe" > "$root/logs/fcl_linked_libraries.log"
mkdir "$root/logs/fcl_probe_cwd"
(
    cd "$root/logs/fcl_probe_cwd"
    "$root/collision/fcl_translation_probe"
) > "$root/collision/fcl_translation_probe.json" 2> "$root/logs/fcl_probe.log"
run_dir collision python3 -B "$guard" --root "$root" --stage collision --script scripts/collision_audit.py -- --root "$root"
run_dir certificate python3 -B "$guard" --root "$root" --stage certificate --script scripts/certificate_audit.py -- --root "$root"
test_jobs=()
for name in kinematics collision certificates; do
    run_dir "test_$name" python3 -B "$guard" --root "$root" --stage "test_$name" --tests "test_$name.py" &
    test_jobs+=("$!")
done
test_status=0
for job in "${test_jobs[@]}"; do
    wait "$job" || test_status=1
done
test "$test_status" -eq 0
run_dir figures python3 -B "$root/scripts/figures_p0.py" --root "$root" --destination figures
run_dir figure_rebuild python3 -B "$root/scripts/figures_p0.py" --root "$root" --destination results/figure_rebuild
run_dir reporting python3 -B "$root/scripts/report_p0.py" --root "$root"
