# 固定 CPU 策略的 50 项检查和 7 项资格草稿

此目录只准备三个小 helper，未应用当前1506，未启动测试/物理/服务。候选仍是已准备的两文件4f41/8ee9；runner沿用affinity_followup/b612，未重写框架。

根代理在当前1510完成、只读审计修正通过且任务/数据服务封口后，写入 ROOT_SELECTION.json，绑定本PREPARATION、独立审阅和实际1510通过结果。三个helper可按顺序手动调用；记录写已核验SSD，无隐式恢复或重试：

1. apply_affinity_r1520.py：冻结1506→1521的精确单文件改变和新增policy测试/runner/record。验证历史246/200/61实际import来源未变并保存证据；旧47资格来源只允许process_affinity变化。原感知/观察器/codec/production选择record原引用保留。
2. check_affinity_r1522.py：同一1521只移除process_affinity选择键，用完整4..11八核单worker先收集后运行固定43+7=50项，ID精确匹配且零skip。实际线程/exec继承用例必须执行。该步骤无物理。
3. qualify_affinity_r1523.py：保持1400原请求/模型/参数/40秒应用预算/300秒外层及[8,9]两核，实际运行4物理+3协议资格，要求新47来源binding完全一致，然后使用既有seal入口。旧31模型控制保留，不称38项全新；本步骤不执行apply_role，不能当作完整CPU策略验收。

新process_affinity_record同时被source1521、plan1520、checks1522和qualification1523引用。qualification的47来源binding只更新affinity代码SHA，不偷偷加入新物理值；实际策略选择及全部线程/CPU分配仍须随后完整任务逐项核对。六路方向worker保留rank0..5→6..11，与graph6..9/prediction10..11存在共享。

未准备或启动下一完整任务，也未改变当前1510基线、时钟、速度或观察器。
