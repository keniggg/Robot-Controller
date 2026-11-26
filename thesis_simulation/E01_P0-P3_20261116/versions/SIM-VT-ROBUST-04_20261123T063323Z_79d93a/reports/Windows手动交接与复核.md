# Windows 手动交接与复核

完整 ZIP 保存本轮所有研究文件、程序、报错日志、状态表、论文图及内容 SHA-256。CHAT_REVIEW 是同一版本的审阅选集。两包各有自己的 PACKAGE_SHA256SUMS。源模型及大型历史轨迹按文件路径、父清单与 SHA-256 引用。独立复算完整历史证书需要相应父资产。仅核验本包不需要 MuJoCo、ROS 或设备。

在 Windows 先用 `Get-FileHash -Algorithm SHA256` 对比 ZIP 同名 .sha256，然后将两个包分别解压到不同空目录。在其中一个解压目录打开 PowerShell，执行以下只读核验；另一个目录重复一次。

```powershell
$ErrorActionPreference = "Stop"
$rows = Get-Content -Encoding UTF8 -LiteralPath ".\PACKAGE_SHA256SUMS"
foreach ($row in $rows) {
    if ($row -notmatch '^([a-f0-9]{64})  (.+)$') { throw "清单格式异常" }
    $expected = $Matches[1]
    $item = $Matches[2]
    $actual = (Get-FileHash -Algorithm SHA256 -LiteralPath $item).Hash
    if ($actual -ne $expected) { throw "哈希不符 $item" }
}
Write-Output ("已核验 {0} 个文件" -f $rows.Count)
```

审阅顺序是中文总报告、18 项验收矩阵、P1 预写回执、唯一尝试、原始异常、证书适用范围。用于完整导入及 FCL 的脚本作执行证据保存；本版本的单次预算已经耗用。核验压缩包无需运行这些脚本。
