# GEN60 预抓取量化邻域修复

GEN60 已完成单网关部署及独立现场验收。随后单次实际录制以 `TARGET_LOST: perception_failure: rgb_seed_core_too_small` 失败封口，未实物抓取成功；尚未证明量化邻域补救被触发，不能将本次感知中断记作新端点功能验证失败。此前 GEN59 已完成补充观察和两侧实测数据融合，但最终近场期限耗尽。GEN60 的 335 项针对性检查、10,044 项完整回归和独立来源/范围核验均通过；运行适配层另有 103 项离线合同通过。

## 已确认的问题

初始观察数据没有被丢弃。GEN59 融合结果中，初始侧和补观侧在同一高度形成了局部共同带；补观画面仍偏俯视，不表示已经完整重建侧面。接触高度条件通过之后，仍须通过预抓取、接近、抓取全过程的关节限制、碰撞和执行检查。

四个预抓取选择失败记录已精确回放：原连续求解器各自产生三个解，但只验证每个解的一次整数取整。在同一解的相邻 SDK 整数指令中，三个记录存在通过原预测器的条件端点，第四个仍未找到合格结果。这里证明的是固定目标下的条件预测，不是实际跟随、整臂路径或实物夹持。

另外三类候选的右指拒绝仍有独立保守包络交叠证据。GEN60 不修改碰撞模型、余量或该拒绝规则。

## 修复合同

唯一生产改动为 `held_pregrasp_selection.py`，SHA256 为 `9930078f45949c6c48458b44155598bdb54d411e33c99822b7982f818ef1e4e1`。原已成功路径及原三个连续求解保持不变；仅当三个有限解都因相同固定目标引导未到达而失败时，检查它们周围各轴 ±1 SDK count 的有限邻域。混合非有限值、URDF、捕获范围或来源错误不进入此补救。

最多枚举 3×3⁶ 个廉价筛查点，去重、原关节边界和姿态筛查后，最多对 16 个候选调用原成对预测器。排序使用原连续引导的 FK 代理评分；这不是全局最优搜索，未检查部分不能算作已拒绝。原共享期限在筛查及完整预测前后继续检查，不重置时间预算。

固定目标、Joint2/Joint5 保持规则、32 count 修正上限、预抓取 10 mm、接近 6 mm 和 5° 上限不变。输出不授予运动权限；调用方必须取得新的实际反馈，继续执行完整轨迹、碰撞、任务归属和执行确认。

## 验证和保留的失败

冻结输入包含 9,993 项历史用例及 51 项新增用例，覆盖 352 个测试文件和 1,097 个源码/输入文件。新增验证包含四个真实模型记录、独立残差重算、指令/URDF/局部分支边界、无效输入、原成功路径、混合错误、期限撤销及后续原碰撞检查。部分生命周期测试使用替身，仅证明控制流，不能替代物理路径验证。

r1 针对性回归为 334 通过、1 失败，结果完整保留。旧测试要求失败审计与旧版逐字节一致；唯一语义差异是新增 `pregrasp_endpoint_selection.quantized_neighborhood`。r2 先严格校验新增字段的结构、限额、整数邻域、排序和原拒绝残差，再仅移除该新增字段，对全部旧证据继续精确比较。非有限输入仍要求没有新增审计。生产源码、新测试和记录样本均未改变；旧测试只修改一个指定函数体，未删除或跳过用例。

r2 针对性回归 335/335 通过，实测 35.493 秒；完整回归 10,044/10,044 通过，无失败、错误或跳过，实测 428.176 秒。独立核验完整 XML、六组分区、加载来源和隔离守卫，确认没有遗漏、重复或外部边界访问；原 9,993 项用例身份全部保留。1,109 项候选闭包字节与冻结输入一致；回归结束时在线 1,094 项仍为 GEN59，之后才按已审核清单安装 GEN60 的 1,097 项源码/输入闭包。测试服务 MainPID=0、退出码0，精确 PID/start 身份检查无残留。

完整回归使用六个独立进程，各数值计算线程为一，预算预留五个 CPU 槽位和 2 GiB 可用内存。pytest 子进程合计 user CPU 2,358.297 秒、system CPU 95.338 秒；采样 RSS 合计峰值 2.633 GiB，主机可用内存最低 5.574 GiB。RSS 可重复计共享页，不能与历史不同范围直接比较而宣称加速。离线完整通过仍不能代替真实路径和夹持验证。

## 现场预检、部署与交接

前两次只读预检均拒绝，原始失败回执保留，均未安装源码、发送 shutdown 或执行运动。r1 将 GEN59 验收中的原始 systemd `simulation_service` 字段误按 GEN58 的简化结构读取，出现 `KeyError('pid')`；修正为与已绑定 GEN59 原始字典精确比较，同时继续要求 active/running。r2 已通过节点、源码加载、反馈、服务和当前远端健康检查，最终因全参数树包含持续相机遥测而拒绝。两秒独立快照的变化仅为区域时域滤波的 `filtered_fraction`、`filtered_pixel_count`、`regions` 与 `camera_read_diagnostics/payload_json`。

参数比较现在复用已发布的纯相机配置合同，诊断数据先按真实生产者结构严格校验，再排除已知每帧遥测。几何代次、激活戳、frame_id、配置、所有非相机参数及 RGB 账本继续核验；未知字段保留或拒绝，未知 null 子键不能在转换中消失。完整原始参数树和比较差异均留存。38 项既有运行合同、43 项参数专项及 22 项 post-idle 绑定合同全部通过；生产源码未因此变化，也未重复完整 10,044 项回归。

实际仅重载导入改动的 `/motion_gateway`：旧 PID 139546 已退出，原 roslaunch 父进程 139467 拉起新 PID 194555、start_ticks 10508244；独立验收确认其余 16 个节点和 GUI 保留，控制参考 epoch 1792639534222874592 与 generation 3 选择均未改变。部署前后核验手动空闲、20 条真实 SDK 反馈、CONFIRMED、31 项服务唯一归属、源码和目标字节码来源、配置投影及 RGB 账本。远端预测节点保持 GEN59 的真实实例与预加载证明，按其原启动配置重新检查健康和协议；这是组合部署，不是全套冷启动或远端也加载 GEN60。重载验收没有发送运动命令。

发布清单为 `ros_log/full_latest_gen41_restart_20261018T011222Z/verification/gen60_release_manifest.json`，SHA256 `bad5d6c82cdb8ba956f84e725e7b584219a37a8f67e6da3148dfdd5b24538217`。独立验收为证据根目录的 `runtime_reload_r1/acceptance/result.json`，SHA256 `5ae84ec14b8ae5092ad88fc27d4367b257de9fc0fa80092220ad7db7ce3bc7e6`。

generation 4 的单次实际录制为 SanStand `grasp_records/20261022T060615.487250Z_8db865e4c1094eb1bbdc72457cb35e2e/`。录制已封口，runner 返回码为 6，失败为 `TARGET_LOST: perception_failure: rgb_seed_core_too_small`。错误观察时间 `observed_stamp_ns=1792649244237768888` 与真正失败图像来源 `source_stamp_ns=1792649243704485416` 不同。普通 RGB 精化成功；固定站位模板 IoU 为 0.8464068825910931，低于原 0.85 门限，因此进入完整来源分量恢复分支。该分支随后抛出小种子异常。尚未证实执行到新的量化邻域补救，现场端点与完整抓取验证仍未完成。原部署验收继续有效，本次失败不改写为成功。本次仍使用新相机画面、当前实例绑定的远端健康、当前驱动确认和原启动/执行检查。

## 本次感知中断的精确离线定位

实际观察轨迹动作结果为 SUCCEEDED；到位请求之后三个来源 `1792649240970998764`、`1792649241107254743`、`1792649241371229887` 已完成原站位资格检查。后续近场重规划阶段才出现本次异常，因此不能把它记作到位资格检查未通过。录制中缺少第一合格来源的图像，离线提取明确记录缺失，未用相邻帧替代。

`actual_attempt_r1/source_owner_replay_r2/result.json`（SHA256 `14f685622eefd0694eb4cdfafa4f025882a21d9de298020f985d6d34cf197352`）重建了原始初选 anchor、运动前参考、第三合格来源、最后合格来源和失败来源。anchor 几何误差约 1e-15；三个参考掩码逐像素相同；失败来源普通精化的掩码 SHA、IoU、颜色、轮廓与拒绝代码逐值对应在线记录。使用原项目 SDK、原配置、原来源映射和未修改的几何代码，未初始化 ROS 或访问硬件。

实际失败发生于 `source_connected_owner.py` 的 raw-only 额外区域核心探测，既不是三个 native 成员，也尚未进入合并后的 RGB 精化。三个 native 核心分别为 37、374、576 像素，第一额外区域为 84；第二额外区域有 96 个有效测量点、38 个侵蚀内点，原最高分位种子与侧面种子均为 0，原窄高度带补救得到 18 个可靠核心，仍小于原 25 门限。普通精化成功不能代替这项来源归属检查。

仅供诊断的反事实返回第二额外区域原有的 18 个核心，其他原检查均保持；后续又被 `current_fragment_foreign_raw_source_component_overlap` 拒绝。因此“吞掉小种子异常”不是可接受修复，反事实也不是通过证据。原 25 像素、0.85 模板、独立物体和桥接约束继续保留。后续候选修复研究将该窄类型不足作为本帧拒绝，在已注册身份的原绝对期限内等待新的完整测量；尚未部署或证明真实交接成功。

本次自动尝试实测 61.019 秒，包括任务 active 前 24.163 秒的初始计算与交接，不能全部记作空闲。动作 goal 到结果为 29.151 秒；采样覆盖的进程 CPU 合计 111.96 秒，主机忙碌平均 22.47%，可用内存最低 7.489 GiB。未发现明显 CPU 或 IO 饱和证据；近场采样较稀，不能据此断言每个内部阶段的瓶颈。详见 `actual_attempt_r1/resource_review_r1/REPORT.md`。

失败后已完成 GUI 所有者确认的手动恢复。`actual_attempt_r1/post_attempt_idle_r1/result.json` 核验通过，SHA256 `0886f5c69ed7dce3f0d57029cc0fd3a2081568dfab76d86d87357e7dbd3400bf`：20 条真实 SDK 反馈、原 epoch、generation 4 选择和验收的 17 个节点保持，任务及动作均 inactive。`actual_attempt_r1/terminal_process_receipt_r1/result.json` 核验通过，SHA256 `575970abd0df0b43db98fd3fffbd0e4442678fe9a8be7361ce298878e3d4c398`：尝试与采样服务 MainPID 均为 0，四个已绑定 PID 均不存在；采样由 STOP 文件结束，identity_error_count 为 0，部署未改变。这些收尾证据证明停止与空闲状态，不将本次失败转为成功。

证据根目录为 SanStand `ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/`，包括 `recorded_focus_r2/result.json`、`candidate_review_seed_r1/review.json`、`root_review_r1/result.json`、`test_contract_review_seed_r2/result.json`、`root_contract_review_r2/result.json`、`verification/freeze_r2/manifest_closed.json`、`verification/focus_r2/result.json`、`verification/full_r2/result.json` 及独立核验/进程退出回执、`final_patch_review_r2/result.json`。

运行阶段另保留 `runtime_preflight_r1/failure.json`、`runtime_preflight_r2/failure.json`、`runtime_parameter_probe_r1/`、`runtime_parameter_fix_r4/result.json`、`runtime_independent_review_r3/result.json`、`runtime_contracts_r7/result.json`、`runtime_parameter_contracts_r2/result.json`、`post_idle_adapter_contracts_r5/result.json`、`runtime_reload_r1/` 及 `actual_attempt_r1/`。旧失败和旧版本审查原件继续保留。
