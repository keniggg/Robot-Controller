# 默认不执行的单次纯计算草稿

本目录只有草稿，没有运行driver、算法、测试或物理。没有修改实际SV、生产源码和正在运行的1484。

`replay_extract_once.py` 未给 `--execute` 时直接报告disabled，不读计划或导入算法；执行必须有私有kernel isolate、单次冻结计划、新执行清单中的driver绑定，以及保持1471原生产来源的依赖。`PLAN_TEMPLATE.json` 为 frozen=false、未选任何case的不可执行模板。父代理将在真实试验封口、只读提取及审核后另行选择最多一例/调用，执行入口和外层资源看门狗也须由新计划冻结；本脚本不延长原应用截止。

执行草稿只接收提取器已核验摘要中明确选中的一个freeze_input及原return：重新核验record/所有所用NPY SHA、dtype/shape、RGB/mask/depth像素摘要，并按原JSON构造公式核验FrozenMeasuredFaceSource绑定。保留原raw_depth/编码/scale/内参/transform/plane/config；metric depth转换使用原公式。随后只调用一次原 `extract_measured_face`，不调用原Node、freeze_measured_face、特征构造或新TF。成功记录原audit、返回mask/point摘要与normal/centre；失败记录该次原extract的原异常type/message。读取/重建/摘要错误不会伪装成原算法异常。

**None必须原样保留。** record中的 `rgb_valid:null` 是原实际参数，不当成缺失数组。默认captured_as_is把它作为None交给原extract，预期会由原输入检查拒绝；这是待实际重放确认的组件预期，不写成已执行结果。实际已有bool有效区数组始终原样传入，不能把其中False改True。

只有新的有限计划显式选择 `none_to_full_valid_only_if_none`，并提供与该input_record绑定的None语义证据JSON，才允许None转换为全幅bool ones；已有数组无任何转换。证据须声明kind=captured_none_means_full_rgb_valid_v1、none_full_valid_semantics_confirmed=true、producer_function=rectification_rgb_valid_mask及1471绑定的producer_source引用。它表达父方审核的原调用语义，不是driver从“缺少mask”自行推断可放行。全False、物体mask消费False像素、错误shape等仍由原函数拒绝；若False仅位于物体mask外，不应误记原算法也必须拒绝。

原check_current/源时钟闭包没有重放。传给纯extract的check仅计数，无owner、lease、时间、运动授权意义。original deadline数值不作为这个纯函数的身份/时效证明；纯extract签名本来只有check。成功也不等于原freeze、三帧arrival身份、整任务、实时或实机通过。

同源public原深度对照此版**不执行**，depth_variant仅接受captured_as_is。若后续声明该对照，须另冻明确同一source stamp的public metadata/NPZ、RGB像素和校准/单位一致性，且只替换原depth并更新其应变绑定，不能同时重分割mask、换视角或填补孔洞。1484已有原freeze的source_inputs_invalid且rgb_valid=None，先定位此交接，比扩深度变量更直接；不能先断言None归一化后几何/身份必通过。
