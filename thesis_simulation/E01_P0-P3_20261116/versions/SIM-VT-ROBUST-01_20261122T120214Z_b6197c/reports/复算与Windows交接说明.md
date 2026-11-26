# 复算与 Windows 交接

1. 先读中文总报告和 `results/decision.json`。原始物理来源只有 OBSPOSE-03 中止的一条接近轨迹。所有重新摆放的误差姿态和离线路径均从该来源引出。当前研究未采集图像或执行器反馈。
2. `raw/input_sha256.csv` 给出主输入的绝对路径、字节数和 SHA-256。`models/scene_semantics.json` 记录 MJCF、URDF、SRDF、场景物体与原生碰撞矩阵；`models/acm_pairs.csv` 可核对原有固定安装项及所有列出的物体对。`raw/windows_sources.json` 将完整包中的父版文件和 Windows 短路径映射回原文件。保留包中 UTF-8 文件名。
3. 误差复算使用 `scripts/recover.py`。视觉几何见 `scripts/pose_search.py`、`scripts/pose_certify.py` 和 `scripts/optical_stress.py`。连续视锥检查见 `scripts/optical_frustum.py`。图中的轮廓来自静态几何投影；模型没有生成相机画面。
4. 终点的实际原生查询及结果读回见 `scripts/endpoint_run.py`、`scripts/endpoint_readback.py` 和 `collision_analysis/endpoint_runs`。每个候选的 `all_states.csv.gz` 存实际查询与反馈。每行的负距离是该对象对的 FCL 已报告接触深度加负号。静态 MuJoCo 约束由 `scripts/scene.py` 单独取值。跨引擎复核比较接触身份和状态；数值保留各自口径。
5. 全路径的原生规划、重定时、名义查询、误差集合覆盖分别见 `scripts/path_plan.py`、`path_retime.py`、`path_native_grid.py`、`path_robust.py` 及同名前缀细分脚本。建立原版本目录布局，按各阶段的输入回执和 `configs` 冻结条件在新的空目录中复算。Linux 原生依赖包括归档 Robot-Controller、MoveIt/FCL、MuJoCo 3.2.3。CPU 静态几何工作进程独立隔离。Windows 阅读数值、图表和检查包无需机器人软件。外部依赖的原路径和身份随包提供。
6. 图件均有 PNG/PDF、绘图脚本、实际绘制的数值与来源哈希。原始高频数据另存于 `error_sets` 和 `collision_analysis`。见[图表清单](图表清单.md)。所有本轮回执，包括未完成的初次只读工具调用，按各自真实状态保留。

完整包与 CHAT_REVIEW 各含自己的 `文件清单.csv` 和 `SHA256SUMS`。在 Windows 短路径分别解压，进入包根目录后，用 PowerShell 核查清单所列的全部文件。

```powershell
$rows = Import-Csv -LiteralPath '.\文件清单.csv'
foreach ($r in $rows) {
    $p = Get-Item -LiteralPath (Join-Path (Get-Location) $r.path) -ErrorAction Stop
    if ($p.Length -ne [long]$r.bytes -or (Get-FileHash -LiteralPath $p.FullName -Algorithm SHA256).Hash -ne $r.sha256) {
        throw "文件校验失败 $($r.path)"
    }
}
"已核验 $($rows.Count) 个文件"
```

SSD 根目录的总 SHA256SUMS 另含两个 ZIP 及解压回执。
