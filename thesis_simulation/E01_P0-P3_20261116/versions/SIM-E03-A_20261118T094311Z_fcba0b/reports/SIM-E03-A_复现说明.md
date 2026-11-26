# SIM-E03-A 复现说明

在本版本根目录执行以下离线命令。它从已保存的三个源组折的检查点重放，验证全部预测和核心评价表。输出路径在 reproduction 新子目录中。封存的输入、模型和主结果继续只读。

    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B scripts/reproduce_e03a.py --root "$PWD"

训练环境由 environment/runtime.json 固定。本轮采用 Python 3.8、PyTorch CPU 和 NumPy。训练源码为 scripts/train_replay.py，训练前的配置、分组、标签和观测产物由 audit/design_freeze.json 绑定。

关键数据入口如下。

- datasets/derived/observations 是白名单 100 Hz 特征，labels 是独立监督，robot 只供诊断。
- datasets/derived/audit 记录源、交付、决策和事件索引。标签不经过模型输入接口。
- models 按折保存阈值、归一化与检查点，predictions 保存逐时刻输出。
- results 保存按试次、按折和条件的评价，及逐事件、拒识和失败样本。
- figures/numerical_sources 保存绘图数值，同一来源生成 PNG 和 PDF。逐图用途见清单。

通过当前封存验证时执行 sha256sum -c --quiet SHA256SUMS。重新拟合会生成新研究输出，现发布复现命令采用已有检查点。
