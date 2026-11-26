# 归档核验与 Windows 手动交接

完整 ZIP 包含本轮恢复与原生测距源码、最小原生差异、原生二进制、输入身份、七状态原始输出、CSV、中文报告、六组图表及 SHA-256。CHAT_REVIEW 小包包含重要报告、决定、汇总表、图及本轮主要证据，包内另有自己的逐文件校验清单。大型历史模型、沉降轨迹及原连续证书按父版绝对路径和 SHA-256 引用。跨机核验压缩包不需要 ROS、MuJoCo 或真实设备。

两个压缩包应在不同空文件夹中解压。先用 PowerShell 的 `Get-FileHash -Algorithm SHA256` 对比 ZIP 同名 .sha256，再在各解压目录运行下列只读核验。

```powershell
$ErrorActionPreference = "Stop"
$rows = Get-Content -Encoding UTF8 -LiteralPath ".\PACKAGE_SHA256SUMS"
foreach ($row in $rows) {
    if ($row -notmatch '^([a-f0-9]{64})  (.+)$') { throw "清单格式异常" }
    $expected = $Matches[1]
    $item = $Matches[2]
    if ((Get-FileHash -Algorithm SHA256 -LiteralPath $item).Hash -ne $expected) {
        throw "哈希不符 $item"
    }
}
Write-Output ("已核验 {0} 个文件" -f $rows.Count)
```

阅读入口为 [中文总报告](SIM-VT-ROBUST-04A_中文总报告.md)、[28 项验收矩阵](../results/验收矩阵.csv)、[七状态逐项结果](../results/七状态碰撞与观察几何.csv)、[图表来源清单](../figures/figure_manifest.json)。复核逐对覆盖时可先查看 [525 行逐对表](../collision_pairs/all_pose_pair_distances.csv)。读回阶段原值以及 forward 后的值分别在 [NPZ](../restored_state/state_vectors.npz) 中。离线复核不需运行一次性恢复入口。
