# 当前可审阅的真机业务源码回迁清单

仿真已产出两项针对原业务源码的修复候选，且均在真实 MuJoCo 补视至双侧受力闭合流程中被实际调用。它们尚未写回本工作树生产 src，也未经过真机验证。本文件是新增状态说明，不覆盖早期 README、失败结果或准备状态。

依据是物理任务1583及已封口审核1589：真实执行来源1562，原30项物理检查和时钟候选检查通过；到位录制丢失30条，所以不能宣称全部32项证据通过。当前1599诊断codec对照仍待结束与审核，本文不引用未来成功。

## 1. mapped接触路径的几何验证参考对象

原 contact_linear_compensation.py 在两个连续几何验证调用处把重定时轨迹第0点当作已完成的静止控制参考。第0点位置正确，也可能有合法非零加速度；它与验证器要求的静止参考含义不同。

[r1382补丁](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/production_repair_candidate_r1382/production_candidate.patch) 在已有映射执行episode时，分别向原 _observation_reference_for_domain 读取physical/wire域实时已完成hold。新增helper核验模型、epoch、lease、源样本、路径完整性及原1e-9 rad起点契约；provider原有时效、已完成写入和零速度/加速度要求继续生效。轨迹不被改写，不把非零导数强行置零。

- 1383已实测441项检查全部通过，覆盖有效、移动/缺失参考，域/owner变化和原消费端；这是软件回归证据。
- 1583实际graph进程分别在physical/wire域调用一次，两次均返回原hold。首点加速度绝对最大值为2.4598346375151123e-05，hold速度/加速度为0；两次记录与原规划样本、模型和轨迹SHA对应，观察器未修改轨迹、样本或时间戳。该次完整物理阶段随后闭合通过。
- 范围只限mapped分支。mapped is None仍保留原第0点分支，旧语义问题未解决；缺少映射或有效参考时不制造零偏置/静止证据。未执行完全原版同输入完整任务的反事实对照，不能给出消除全部失败的比例。
- 历史真机记录缺少确认本原因所需的实时completed-reference provider快照，不能把全部历史失败归因于此，也不能宣布历史真机问题全部修复。

## 2. RGB有效域的None语义在caller边界丢失

rectification_rgb_valid_mask在没有整流契约时返回None，表示没有额外的整流填充无效区。原caller直接把None交给要求布尔图像的freeze_measured_face，触发measured_face_source_inputs_invalid，不能形成可选实测面参考。

[两行caller补丁](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1499/production_patch_readiness/rgb_valid_none_caller.patch) 只把这个None转为同尺寸全True布尔数组，同一有效域交给原冻结与外观参考构造器。显式无效掩模和错误形状/类型仍拒绝；未填补深度或降低几何门限。

- 1497已实测118项完整caller及相关检查通过，真实完整回调被加载；负例覆盖显式False、错误形状、uint8及float有效域。另有61项子进程接线检查，最近1571实测来源1562，不能写成新1592执行。
- 1583感知进程实际加载e24候选；保留的两对冻结输入/返回都收到布尔有效图并成功返回绑定实测面。已逐文件核对这两对JSON及有效域数组SHA，不把模块导入等同于算法成功。
- 共同面身份回退仍未验证。保留的5条外观返回都是ORIGINAL_HISTOGRAM_PASS，fallback_attempted=false。弱纹理、跨视角匹配和留出验证仍需独立覆盖；录制全集不完整，保留记录不能冒充全部调用。

## 精确源码范围

| 文件 | 当前生产原件SHA256 | 候选SHA256 |
|---|---|---|
| contact_linear_compensation.py | a089903b5f107146286e91950496cb0ee72e03410118a26164e1aec649cd3df7 | da3145a6034e1fd5e74e0002bb78a6d9972af2a047112da6545dea9b961703f1 |
| 新增contact_geometry_baseline.py | 生产路径不存在 | 2ec69cd34c21ee12b84f110adf8851775fd197aa717738322ced1c333b314a67 |
| unknown_tabletop_perception.py | 6f31da113c2c3920ff2955f80e4373d3e906b33aacbf6c008f9e961cdc7d4c1a | e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858 |

两项补丁涉及三个普通业务文件：修改两个、新增一个。已在内存中从当前原件重建变更，与完整候选逐字节匹配，没有执行部署。完整路径、补丁SHA及实际检查/调用记录见相邻[REFS.json](./REFS.json)。

## 尚缺的真机验证及不可直接搬入部分

下一步可审阅的是这两项业务补丁。实际回迁需明确部署范围并绑定当时生产版本；硬件验证须使用真实相机、控制参考、反馈及回执，确认mapped域/epoch/hold真实可得，整流有效域与实测面交接符合契约，并验证实际时效及执行结果。仿真完成不替代这些事实，本文件不授权启动真机。

源时间替换及其发布修复、虚拟反馈/传输、诊断codec、仿真提高的速度、夹爪联动求解参数与独立闭合验收均属仿真层，不能整体覆盖真机入口。真机保留真实时间和原运动限值；实时性能按实际运行记录单独评估。本阶段未测试抬升，不声称真机夹持或完整自主抓取成功。

本次只新增说明和引用文件，未修改生产源、旧文档或历史证据，未新增测试、部署或硬件动作。
