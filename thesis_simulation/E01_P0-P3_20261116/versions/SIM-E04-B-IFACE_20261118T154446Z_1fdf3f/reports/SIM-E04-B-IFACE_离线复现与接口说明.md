# SIM-E04-B-IFACE 离线复现与接口说明

复现使用同级封存的 SIM-E04-A、SIM-E03-A 和 SIM-E02-B。绑定的 XML 与资源副本、静态公开反馈以及完整软件测试随版本发布。整个过程保持 SHADOW_ONLY。

在执行命令前，将 ROOT 设为此版本绝对路径。分别在显式指定的独立 cwd 执行。以下命令用保存的静态公开状态和原始前序建议重新生成桥接记录，输出至一个新的验证目录。

    mkdir -p "$ROOT/logs/reproduction_cwd"
    cd "$ROOT/logs/reproduction_cwd"
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
    python3 -B "$ROOT/scripts/replay_iface.py" --root "$ROOT" --out "$ROOT/results/reproduction_check"

每个独立试次重置监督器和建议账本。每条命令以试次、条件、估计器和决策时刻构成唯一 ID。重建文件比较时，使用两份 replay_summary.json 中对应试次和条件记录的 SHA256。重建不使用模型重新推理和估计器重训。

- results/model_actuator_audit.json 与 results/mujoco_static_feedback_audit.json 保存原模型资源、关节与执行器、静态状态和不写入 ctrl 的核验。
- results/software_tests.json 中的回执来源为 software_fixture。将软件阶段字段和实际执行阶段区别解释。
- results/archived_replay 保存始终原样保留的估计、原建议、桥接建议和静态状态时间。M0 的六项已知失接触缺口单独列出。
- 主图与独立重建使用同一来源。新建空目录后可以运行 scripts/figures_iface.py，传入 --root 和 --out 参数。每张图的源文件、数值表和时间窗口见清单。

真实执行器接受、执行、执行反馈在本版本的历史回放均为空。实际运动许可生成 unavailable。版本封存后可在 ROOT 运行 sha256sum -c --quiet SHA256SUMS。
