# 06K 一次隔离编译预算审批材料

**申请号 `06K-ba3d6e-build-01`，当前状态 `NOT_FOUND`，有效编译预算为 0。** 此页供独立审批人决定是否批准一次模型构建。审批人、批准时间、签名及来源在封存时均为空。

## 拟审批的对象

| 登记项 | 固定值 |
|---|---|
| 构建对象 | `SIM-VT-ROBUST-06K_20261125T033326Z_ba3d6e` 的单轴停止台架 |
| 原申请书 | 父版本 `admission/BUILD_STEP_BUDGET_REQUEST.md`。本包同名文件为逐字节副本 |
| 申请书 SHA-256 | `01084ac229bfe1cbabe3c98589a989f0fc647b73886d54bdd2ba74c263f908a0` |
| 源配方 SHA-256 | `d28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32` |
| 冻结 XML SHA-256 | `c2e4f6d7c16eb34306a412a0b2a035a842cf6f5157fb15730e1181d07724007c` |

## 申请上限

| 操作 | 申请上限 | 当前有效上限 |
|---|---:|---:|
| 使用冻结输入，在独立进程中加载 XML 并尝试构建 | 1 次 | 0 |
| TryCompile 对已确认临时 MjData 调用 mj_step | 最多 1 次 | 0 |
| 正式主状态积分、正式试次、运动 | 各 0 | 各 0 |
| 执行器派发、真实硬件连接 | 各 0 | 各 0 |
| RGB-D 曝光、YOLO 推理 | 各 0 | 各 0 |

06H 的记录表明，XML 编译本身可能推进临时数据。一次是申请的硬上限。若构建需要第二次临时步进，须在该步进入前终止。数据对象无法辨认、计数记录丢失或构建崩溃时终止并保留现场。本申请仅覆盖一次尝试。

## 独立审批方应提供的材料

请依据 `APPROVAL_RECEIPT_SCHEMA.json` 生成回执。填写申请编号、原申请书与配方及 XML 摘要、独立审批人身份、以 UTC 表达的批准时刻和时间基准、逐项批准上限、签发来源标识和公钥指纹。允许临时步进上限小于申请值。若批准的构建次数为零，临时步进也须为零。本接口只接受明确的批准决定。如审批人拒绝，请单独保存其原始决定并保持闭锁。

本封存包提供 Ed25519 离线验签接口。签名覆盖整个 `claim` 对象，包括签名域 `SIM-VT-ROBUST-06K/ISOLATED_BUILD_APPROVAL/v1`。签名输入为 `json.dumps(claim, sort_keys=True, separators=(',', ':'), ensure_ascii=True, allow_nan=False).encode('ascii')`。公钥指纹取原始 32 字节 Ed25519 公钥的 SHA-256。64 字节签名写成 128 个小写十六进制字符。请保留私钥在签发方。

核验人另从独立可信渠道取得审批来源登记及其 SHA-256。登记为 UTF-8 JSON，含 `approver_id`、`source_reference`、`domain`、`request_id`、`role`、`public_key_hex` 六个字段。角色值为 `independent_build_approver`，其余身份、申请和来源与签名回执对齐。来源标识应能定位到审批方记录。须由核验人确认审批方身份与独立性。从回执附件中自行计算的登记摘要不能建立独立信任。

在解压目录执行下列离线核查，环境需要 Python 3 及支持 Ed25519 的 `cryptography`。验签程序不启动子进程或写入许可。

```text
python -B review/receipt_review.py --receipt RECEIPT.json --trust-record TRUST.json --trusted-record-sha256 INDEPENDENTLY_CONFIRMED_SHA256
```

缺回执输出 `NOT_FOUND`。回执格式完整、缺少独立信任资料时输出 `TRUST_SOURCE_UNBOUND`。字段、预算或签名异常输出 `REJECTED`。签名与给定信任记录匹配时输出 `SIGNATURE_MATCHES_SUPPLIED_TRUST_RECORD`，供后续准入复核。输出始终含 `execution_enabled=false`，本快照的预算始终为零。采用其他签名格式时，应保留审批方原件供独立复核。

## 现有入口与等待状态

- 06K 的拟构建 worker 是可重定位目标文件，独立预算与实时计数联验符号尚未链接。源代码在调用 XML 加载器前检查该符号的返回值。
- 已链接的隔离探针仅查询库版本和隔离环境。真实库计数探针预算为零。故障用例的正数属于无模型替身。正式运动发布草案的预算为零，两个新执行 ELF 摘要均为空。静态核验依据在 `evidence/parent_entrypoints.json`。
- 本包唯一执行请求接口 `review/execution_lock.py` 对全部参数返回 `DENY`，退出码 77。它没有模型、执行后端或解锁分支。没有改变父版本或生产入口。
- `APPROVAL_STATUS.json` 引用上次已完成的 71 个版本目录及 93 个顶层 ZIP 核查结果。本次仅定点检查申请与相关入口。`EXECUTION_LOCK_STATUS.json` 区分当前预算与本次实际调用数。

## 封存复核

28 项离线软件检查的逐项结果在 `tests/lock_tests.json`。签名算法正对照复用 06H 已签发的历史发布证据，另行验证它被本次审批接口拒绝。本次没有签发测试批准或真实批准。独立批准正例仍待外部提供。

`SHA256SUMS` 列出包内材料的摘要。Windows 可在独立解压目录运行 `python -B review/verify_snapshot.py --root .` 复算。收到正式回执后应另建审阅记录。本次封存件保留审批前的事实。
