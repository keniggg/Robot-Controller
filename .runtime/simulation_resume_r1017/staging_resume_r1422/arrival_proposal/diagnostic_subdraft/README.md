仅诊断分类的共用源码候选，尚未执行测试或接入仿真。

实际分支在 `arrival_dense_identity.py::evaluate_appearance`。`observation_appearance.py` 负责调用并记录证据，并非需要修改的定义位置。原分支把 `proposal is None`、非支持类型、真正 reference digest 错绑和 source stamp 错绑统一记为 `HOMOGRAPHY_SOURCE_BINDING_MISMATCH`。仓库内该码无执行放行消费者；接受仍取 `appearance_match`。

候选仅在原 chroma 拒绝之后插入两行：None 返回 `HOMOGRAPHY_PROPOSAL_UNAVAILABLE`，其返回布尔仍为 False。其他非 None 类型/错 digest/错 source 继续旧码，非法矩阵继续旧检查。入口、source/输入、Trained 证明、shape、histogram、chroma、deadline/finish 的原顺序和次数不改。不新增重试、H估计、来源刷新、门限或期限。删除这一个新增 If 节点后，整个文件 AST 与原件完全相同；反向字节替换也等于原件。

文件：
- `previous/arrival_dense_identity.py`：当前原文件原字节副本。
- `src/alicia_grasp_modes/src/alicia_grasp_modes/arrival_dense_identity.py`：完整普通生产候选文件。
- `arrival_missing_proposal.patch`：精确两行补丁。
- `tests/test_arrival_missing_proposal_diagnostic.py`：20项预计构造输入配对检查，原件与候选独立加载。逐项比较接受/拒绝、全部其他证据字段、真实输入字节和 clock 调用次数；覆盖合法 histogram/真实 dense 阳性、错误绑定/矩阵、None、shape/chroma/source 和入口/返回期限优先级。
- `src/alicia_grasp_modes/tests/test_arrival_dense_identity_recorded.py` 与 `recorded_expectation.patch`：原有 recorded 三种 binding 用例仅修正 missing 一项的预期码，真实错绑两项不变；原录制缺盘时不能把跳过算通过。
- `PREPARATION.json`：原件/候选/补丁/测试SHA、预计20例清单及未执行边界。

这不会让case07的23帧被接受，也没有重现其图像算法：精确RGB-D和mask缺失。它只能避免后续把“没有产生H”误认为“已经产生H但源错绑”，提高首个失败点归因精度。候选未部署，正式 src 与当前 simulation_validation 未修改，未写SSD、运行服务或物理。

若root执行，应先以实际源清单绑定这里的previous、candidate、test及原包依赖，并在kernel隔离和独立SSD测试目录中实际collect/执行20例；本目录无来源绕过或动态任意模块导入许可。此20例不能代替完整感知/图像录制回归或完整抓取。
