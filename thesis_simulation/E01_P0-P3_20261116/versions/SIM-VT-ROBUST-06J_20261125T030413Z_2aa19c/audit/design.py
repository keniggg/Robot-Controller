"""Design outputs only. No native runtime or simulator imports."""
import csv
import json
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def writej(name,body):
    (R/name).write_text(json.dumps(body,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def main():
    steps=[
('静态资源','06-PREP/models/stop_bench/{model.xml,scene_contract.json,assets}，见 model_identity_change_matrix.csv','交叉核对 XML、10 个 STL、测量安装、关节/伺服/排除清单与环境几何。','逐文件哈希与来源吻合，保留碰撞形状、单位与顺序。','实际输入缺失、几何替换或出现未声明的场景目标。'),
('构建隔离','冻结 3.2.3 库、06H release_candidate 清单与 compiler_step_accounting_plan.md','冻结 ABI、库哈希、编译器、输入字节和加载路径；限定独立进程和 VFS 的来源路径。','只读输入、独立输出和生命周期可追踪；无设备、网络授权或派发能力。','库或资源解析不唯一，构建与执行共用可写状态。'),
('构建计数','06H TryCompile_objdump.txt，06B engine_forward.c，独立进程观察日志','先单独审批一次源构建及临时验证步上限，再按身份和阶段记账。','每次入口/返回及异常可对账，临时作用域明确，主状态和正式试次均为零。','未批准、未知调用、监测未就绪、未决返回或超预算。'),
('新模型身份','原始 MJB 字节、构建 ID、输入/工具链哈希、编译事件流','独立构建目录写新 MJB 并同步、回读；登记文件长度、SHA-256 与构建回执。','新来源包可离线核对。若摘要恰同也保留独立保管链。','只留下摘要、冒用旧文件、元数据/实际字节不一致。'),
('编译后结构','新 MJB、旧 06H native.cpp 构造契约、模型资源表','仅从已验证的新 MJB 在独立零步进程取得关节地址、执行器映射、惯量、网格、接触、求解器及运行库。','逐项匹配已登记范围，浮点字段保留原始位型；必要差异单列。nq=nv=nu=8，nbody=11，neq=1，nplugin=0，dt=0.002 s。','状态布局、动力学或碰撞语义有未解释差异，或加载过程发生积分。'),
('108 槽初态','新 MJB 的 state layout，06F identity_receipt 和 initial.bin 作对照','依新模型建立状态及独立均衡/热启动依据；确认映射后逐字段比较，恢复到新主 data 并读回。','108 槽均有标签/大小端与地址，864 字节完整。时间 0、参考行 0、双指实际值与参考分开。','仅拷贝旧指纹；源字段少项、CTRL/求解器缓存错位，出现未知状态写入。'),
('原生静态 FCL','新主状态，已对账的 17 个碰撞几何与 85 对清单，geometry.cpp','记录相同 data 的前后 108 槽哈希，保存所有 geom 变换、逐对实测距离、碰撞布尔值及最小项。','同一主状态逐位相等，85/85 查询、0 碰撞、距离均有限且正；浮点对账不据结果放宽。','错用评估副本、少对、穿透、碰撞或积分。'),
('终端集绑定','新模型的均衡/CTRL、F_float、参考族、warmstart、06F full_inclusion 输入','按新身份绑定 24 维变量、缩放、P、R=1/32、参考纤维、二进制浮点环境与约束活动分支。','映射定义、物理及数值前提逐项可验证。','有未绑定系数、未覆盖分支、求解器/插件/外力条件失配。'),
('全域包含复核','06F strip5_branch_bound，系数/叶划分/误差界，冻结 libm 和 CPU 原生环境','在新模型动力学身份下重新执行或严格证明完整数值等价并独立复核包含；覆盖全部叶。','全部单元闭合、未决 0、后继上界严格小于 1/32，保留有向界和数值余量。','用旧标量、单点或有限样本替代全域证明。'),
('停止图重新绑定','06F prefix_rebinding/247_prefix.csv、493_timing.csv、986_inflight.csv，完整 J1 参考与新终端集','同一原子参考合同，逐行映射时序和在途分支，重算新模型可达与终端成员资格。','247/493/986 全覆盖，标识不重不漏，有限前缀接续已验证终端。','编号相同但时间/写入者语义不同；有未知叶或未核前缀。'),
('局部连续几何','06-PREP FCL 源、被冻结的碰撞几何、06A–06F 局部域和新停止可达集','重新核查覆盖整个局部可达域的运动上界、逐对连续下界及实际双指范围。','85 对覆盖且最坏下界扣除数值预留后为正；所有未决单元为 0。','仅通过初态单点 FCL、少几何或将台架结果用于 carton。'),
('一次性执行器','06H native.cpp、receipt.cpp、channel.cpp 与 driver_native.py；新模型及初态身份','只在未来独立副本重绑新模型、两种 ELF、8 路唯一所有者、队列、STOP/HOLD、看门狗、握手及永久闭锁。','分别在新最终 ELF 零运动路径复核关账；正式有效预算为 0；额外入口或重试被拒。','硬编码旧路径/旧摘要、借用旧许可、运行时身份不符、试图解除现有拒绝。'),
('新发布清单','新 MJB 原件及长度、全部 ELF/资源/证书、依赖原件与运行映射','版本化签名将 MJB 原字节列为可归档成员，明列绝对来源及包内相对路径。','两端能独立解包逐件核验；签名及实际 worker 映射闭合。','MJB 仅有摘要、签名范围不全或正式 worker 依赖证据缺失。'),
('信任链换代','06I trust_anchor、off_guest_witness，新的 release ID 和审阅范围','新模型与票据域/发布标识绑定，机外台账拒绝旧身份和不确定结果重放，验证外部审批人、公钥指纹和见证。','外部独立登记、故障闭锁和不可回滚性可验。构建审批与正式运动授权分离。','未绑定、见证失联/可回滚、把候选签名或旧测试票作为执行授权。'),
('Windows 独立终审','新归档、计数/状态/FCL/集合证明、覆盖清单和 Windows 校验器','独立解压、复算、核对缺项；决定是否接受新版本的零运动资格。','形成带版本、哈希、审阅范围和结论的外部回执。任何首次单步随后另行决定。','独立审阅缺失、原始字节不可回读、将零运动资格视为首次运动许可。')]
    out=R/'plans';out.mkdir(exist_ok=True)
    with (out/'requalification_gates.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['order','gate','code_and_inputs','operation_future','pass_criterion','stop_criterion'])
        for i,s in enumerate(steps,1):w.writerow([i,*s])
    lines=['# 冻结源模型重新资格化方案','',
       '路线 B 以 06-PREP 原 J1 停止台架为范围。06J 只交付来源核查和设计。第 1 步已取得源文件层面的审查材料，第 2–15 步是后续工作；构建和静态原生预检均待单独审查。','',
       '| 顺序 | 所需代码与数据 | 后续核验 | 验收依据 | 失败/停止判据 |','|---|---|---|---|---|']
    for i,(n,d,a,p,f) in enumerate(steps,1):lines.append(f'| {i}. {n} | {d} | {a} | {p} | {f} |')
    lines+=['','**工作量口径。** 第一批是一次带上限的隔离构建、一份可回读 MJB 和两个最终 ELF 的零积分读回；第二批是 108 槽、85 对、32 叶及 247/493/986 的逐项资格化；第三批是新发布签名、机外信任和 Windows 独审。数值证明是否能等价复核将决定重算成本。目前没有新构建实测，不给未经测量的工时。','',
       '旧证书仅作对照。若新模型在任一物理或浮点前提上偏离，停止该项重绑定，记录差异后按新模型重算；若所需原始输入或全域证明无法补足，停止台架准入。编译阶段出现的临时积分与正式试次分账。']
    (R/'model_requalification_plan.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
    writej('plans/new_model_preflight_template.json',dict(kind='PROPOSED_RECEIPT_SCHEMA_ONLY',native_preflight_executed=False,grants_issued=0,
       identity=dict(qualification_epoch=None,source_inventory_sha256=None,build_receipt_sha256=None,generated_mjb_sha256=None,generated_mjb_size=None,
                     final_zero_elf_sha256=None,final_one_elf_sha256=None,abi_dependency_manifest_sha256=None),
       compile_observation=dict(compiler_only_permit_id=None,process_tree=None,step_events=None,nonexclusive_breakdown=['phase','data_role','trial_context'],
                                count_unclassified=None,unknown_returns=None),
       per_final_elf=dict(expected_modes=['native_zero','native_one'],worker_pid=None,primary_lifetime_id=None,state_spec=None,actual_slot_count=None,
                          pre_query_state_sha256=None,post_query_state_sha256=None,actual_time_s=None,reference_index=None,queue_depth=None,
                          sole_writer=None,actual_finger_positions_m=None,reference_finger_positions_m=None,observed_pair_count=None,
                          collision_count=None,min_measured_clearance_m=None,all_process_integration_entries=None,actual_maps_and_module_receipt=None,
                          numerical_runtime_contract=None),
       binding=dict(legal_pair_roster_sha256=None,continuous_domain_sha256=None,continuous_lower_bound_m=None,
                    numerical_proof_sha256=None,stopping_graph_sha256=None,off_guest_review_sha256=None),
       operational_flags=dict(ready_for_movement=False,first_step_permission=False,formal_budget=0)))
if __name__=='__main__':main()
