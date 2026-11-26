# SIM-E04-B-GRIP-01 复现命令

封存版本可直接核验，生成输出时使用新的 SSD 独立版本。真实推进继续使用原隔离入口。主机无 bwrap 私有命名空间时中止，原 45 秒墙钟、8 秒仿真上限和原看门狗保持生效。

```bash
cd '/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-E04-B-GRIP-01_20261119T015908Z_784150'
sha256sum -c --quiet SHA256SUMS
# 以下命令为新建独立复现目录时的流程。
python3 -B scripts/grip_release.py --root "$new_run" initialize
# 把本版 scripts、tests 及三个 grip01_*.py 研究模块复制到新版本相同位置。
python3 -B "$new_run/scripts/install_hooks.py" --root "$new_run"
python3 -B "$new_run/scripts/grip_release.py" --root "$new_run" freeze
bash "$new_run/scripts/run_grip_steps.sh" "$new_run" G0 G1 G2 G3 G4
python3 -B "$new_run/scripts/report_grip01.py" --root "$new_run"
python3 -B "$new_run/scripts/document_grip.py" --root "$new_run"
```

每个阶段 plan、run、环境和工作目录保存在 logs。只有前序阶段通过，下一物理试次才能启动。复算脚本只读取原运行产物，输出目录需新建。截图由 `render_grip01.py` 从已有状态读取，使用项目内 MuJoCo 3.2.3 依赖，无步进。数值结果和论文图附数据源与 SHA-256。Windows 可以用既有查看器展示实际归档状态。本轮未启动 Windows。

[原计划与命令目录](../logs) · [执行与补丁身份](../source/execution_manifest.json)
