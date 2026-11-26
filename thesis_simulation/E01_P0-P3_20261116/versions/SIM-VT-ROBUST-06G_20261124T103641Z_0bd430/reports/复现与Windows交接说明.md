# 复现与 Windows 手动交接

完整 ZIP 包含本轮源码、零预算 Linux 构建、测试记录、七组图、数值源、绘图脚本及 06F 原完整交接 ZIP。CHAT_REVIEW 小包保留独立复核所需的源状态、证明摘要、正常测试事务、故障汇总、图片和代码。两包分别提供内部 PACKAGE_SHA256SUMS。外部 HANDOFF_SHA256SUMS 和两份 CSV 位于交接目录，可先核对 ZIP 本身，再核对解压的数据。

## Windows 或 Ubuntu 读回复核

解压到独立短路径，例如 Windows 的 `D:\\06G`，在解压根目录运行以下标准库命令。Windows 可用 `py -3` 替换 `python`。第一个命令检查每个提取文件并核对清单覆盖范围。第二个命令独立复算归档中的核心数字和证据类别。两者均不加载 MuJoCo。

```text
python -B audit/portable_verify.py --root .
python -B audit/readback.py --root .
```

设有 Python 包 cryptography 的环境还可独立复核软件域签名、完整首步回执及销票记录。随包提供的公钥仅适用于本次合成案例，原生授权须由独立审批方提供。请将下列冻结摘要与可信外部交接清单核对。

```text
python -B post_step_audit/check.py tests/runtime_normal/ledger/by_trial/NORMAL --freeze source_inputs/freeze.json --freeze-sha256 5848e7b02202d76f9d3acd95696a55d009919b4c9067abcab8f8a631e8d90833
```

## 在独立副本中重建科研图与测试

绘图依赖 Python、NumPy、Matplotlib 与支持中文的字体。先运行 `python -B figures/make_sources.py`，再运行 `python -B figures/plot.py`，将源码与读取的原始文件 SHA-256 逐图相连。PDF 的创建时间以及本机字体和库可影响重新绘出的文件字节。封存图的准确性通过随包哈希独立查验。

Ubuntu 零积分软件测试在新工作副本中运行。事务测试驱动 `tests/runtime_suite.py` 的 `--results`、`--work`、`--normal` 必须是该副本 tests 下尚未存在的路径。新运行使用新的测试密钥、试次文档、进程和单调时钟。定版用例逐项见 [事务矩阵](../tests/runtime_matrix.csv)。C++ 锁的独立替身测试仅链接系统标准库。06G 原生后端的构建依赖原研究机上的冻结 MuJoCo、FCL、模型与库路径，默认产物和审批的哈希在 [构建回执](../one_shot_executor/native/build_receipt.json)。

两项完整性边界需保留。其一，06F 历史控制器和监控器身份与 06G 新程序的身份分别核对。其二，实际后端加载和首步后的原生观测仍待独立批准。当前核验结束于 `APPLICATION_READY_ONLY`。
