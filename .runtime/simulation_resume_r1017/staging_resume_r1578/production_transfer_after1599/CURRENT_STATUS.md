# 当前可审阅的真机业务源码回迁清单

仿真已经产出两项针对原业务源码的修复候选，且两项都在真实 MuJoCo 补视至双侧受力闭合流程中被实际调用；并非只有环境配置或演示轨迹。它们尚未写回本工作树的生产 `src`，也没有经过真机验证。本文件是新增状态说明，不覆盖早期 README、失败结果或准备状态。

以下结论以物理任务1583及已封口的审核1589为准：实际执行来源1562，原30项物理检查和时钟候选检查通过；到位录制丢失30条，因此不能宣称全部32项证据通过。1599诊断编解码对照已在第4次动作接收前失败并完成审核1600：48,701个物理步、97.402仿真秒、404.942秒物理任务wall。新诊断记录功能证据通过；首个driver PREPARE返回REFERENCE_PREPARE_NOT_STATIONARY，尚未完成预抓取、下降和闭合。资源门限未触发。它是新的未解决交接反例，不覆盖1583/1589已经完成的事实。

## 1. 映射接触路径的几何验证参考用错对象

原 `contact_linear_compensation.py` 在两个连续几何验证调用处把重定时轨迹的第0点当作已完成的静止控制参考。第0点的位置正确，也可能具有合法非零加速度；这与验证器要求的静止参考含义不同。

[r1382补丁](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/production_repair_candidate_r1382/production_candidate.patch) 在已有映射执行 episode 时，分别从原 `_observation_reference_for_domain` 读取 physical/wire 域的实时已完成 hold。新增 helper 核验模型、epoch、lease、源样本、路径完整性和原 `1e-9 rad` 起点契约；原 provider 的时效、完成写入及零速度/加速度要求继续生效。轨迹本身不被改写，也不把非零导数强行置零。

- 已有441项针对性检查全部通过，覆盖有效参考、移动/缺失参考、域与 owner 变化及原消费端；这是软件回归证据。
- 1583实际 graph进程的两次调用分别属于physical和wire域，均返回原hold；重定时首点加速度实测最大值为 `2.4598346375151123e-05`，hold速度/加速度为0。两次记录与原规划的样本、模型和轨迹SHA绑定，轨迹/样本/时间戳均未被观察器改写。之后该次完整物理阶段闭合通过。
- **范围只限 mapped 分支。** `mapped is None` 仍走原第0点分支；其旧语义问题未由本补丁解决。缺少有效映射或参考时不制造零偏置/静止证据。没有运行“完全原版同输入完整任务”的反事实对照，不能据此给出消除全部失败的比例。
- 以前真机记录缺少此问题所需的实时 completed-reference provider 快照，不能把全部历史真机失败归因于它，也不能宣布那些历史失败已经修复。

## 2. RGB有效域的 None 语义在调用边界丢失

`rectification_rgb_valid_mask` 在没有整流契约时返回None，表示没有额外的整流填充无效区。原caller把None直接交给要求布尔图像的 `freeze_measured_face`，会触发 `measured_face_source_inputs_invalid`，无法形成可选的实测面参考。

[两行caller补丁](/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime/simulation_resume_r1017/staging_resume_r1499/production_patch_readiness/rgb_valid_none_caller.patch) 只把该None转换成同尺寸全True布尔数组，并把同一有效域交给原冻结与外观参考构造器。显式无效掩模、错误形状/类型仍保留原拒绝；未填补深度、降低几何门限或赋予执行权限。

- 已有118项完整caller及相关检查通过；实际原回调被加载，而非只测试两行复制逻辑。其负例覆盖显式False、错误形状、uint8及float有效域；另有61项子进程接线验证，最近一次1571真实执行来源为1562。
- 1583感知子进程实际加载候选e24；保存的两对冻结输入/返回都接收到布尔有效图并成功返回绑定的实测面。本文已逐文件复核两对JSON与有效域数组SHA，不把模块导入当作算法成功。
- 这两次冻结成功不代表共同面身份回退通过。保留的5条外观返回均为 `ORIGINAL_HISTOGRAM_PASS`，`fallback_attempted=false`；弱纹理、匹配与留出验证仍需独立覆盖。录制全集不完整，不能把保留记录当作全部调用。

## 精确源码范围

| 文件 | 当前生产原件SHA256 | 候选SHA256 |
|---|---|---|
| `contact_linear_compensation.py` | `a089903b5f107146286e91950496cb0ee72e03410118a26164e1aec649cd3df7` | `da3145a6034e1fd5e74e0002bb78a6d9972af2a047112da6545dea9b961703f1` |
| 新增 `contact_geometry_baseline.py` | 生产路径尚不存在 | `2ec69cd34c21ee12b84f110adf8851775fd197aa717738322ced1c333b314a67` |
| `unknown_tabletop_perception.py` | `6f31da113c2c3920ff2955f80e4373d3e906b33aacbf6c008f9e961cdc7d4c1a` | `e24ce1cf27fbcdfeda17131f7ec804007368c91321e67d7be4b08cb089a5c858` |

两个补丁共涉及三个普通业务文件：修改两个文件、新增一个helper。已在内存中从当前原件重建两项变更并与完整候选逐字节匹配；没有执行部署。完整路径、补丁SHA、实际测试和调用记录均在相邻 [REFS.json](./REFS.json)。

## 新增未解决项：首次 PREPARE 与未变 hold 写入的交接窗口

1599前三次动作均正常终止；补视后已经重新感知并进行contact_replan。约39.894仿真秒后，首个driver PREPARE与一次idle hold写入发生在同一source时间，stationary/pending_complete从true翻为false。该hold的SDK words与decoded ctrl未变，实际qvel约5.4e-14；已发布SDK stamp仍对应100ms前的写入。1583成功对应PREPARE则在最近hold写入34ms后，SDK stamp已与当前写入一致。两轮相应hold、SDK与encoder字一致，不代表全任务输入或路径相同。

原native reference检查要求SDK证据与当前写入身份一致；真实driver也有同stamp关系。因此当前证据指向写入身份更新与消息交付之间的窗口，不能把它简单归为机械臂未停或延长运动截止即可解决。调用瞬间的全部内部e/environment向量和原request wire没有独立保存，固定交付顺序的组件复现与修复尚未完成；它目前是**待验证的交接问题，不是第三项已通过的回迁修复**。现有ARM屏障只在prepare成功后安装，不能据此前通过推断首次prepare已被覆盖。

两项既有业务补丁仍保留其原证据与范围；本次失败不证明它们失效，也不证明回迁后真机整个流程已可靠。不得因此放宽stationary、pending、真实反馈或原运动检查。确切相邻原记录与SHA见[时序事实](../prepare_stationary_diagnosis/FACTS.json)；本轮资源预算8/20/28与旧12/20/32独立，提前失败的更短wall不计作完整任务加速。

## 尚缺的真机验证与不可直接搬入部分

下一步可审阅的是上述业务补丁本身。实际回迁前需明确部署范围并绑定当时生产版本；硬件验证必须使用真实相机、控制参考、反馈和回执，确认mapped域/epoch/hold能够真实取得、整流有效域与实测面交接符合契约，并验证实际时效和执行结果。仿真完成不能替代这些事实，也不授权本文件自动启动真机。

源时间替换及其时钟发布修复、MuJoCo反馈/传输、诊断codec、仿真提高的速度、夹爪联动求解参数和独立闭合验收都属于本阶段仿真层，不能整体覆盖真机入口。真机保留真实时间和原运动限值；实时性能须按实际运行记录单独评估。此阶段未测试抬升，也不声称真机夹持或完整自主抓取已成功。

本次只新增说明及引用文件，未修改生产源、旧文档或历史证据，未新增测试、部署或硬件动作。
