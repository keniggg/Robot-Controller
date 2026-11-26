# 06H 签名角色及公钥核验

|身份|公钥与可核验指纹（SHA-256，原始32字节）|能签署的对象|
|---|---|---|
|候选发布签名进程|release_candidate.pub，2f9edc7d660b270efa74136efb52cbd4b54c15313e6b90059f8013ab33b77a08|候选清单的完整字节散列，限定 RELEASE_CANDIDATE/v1 域及 RELEASE_EVIDENCE_ONLY 用途|
|替身独立见证进程|test_witness.pub，d437ed6381ae11eecc553919ef8627899cd1ef49bd8e2b7c10f2d81fe3dc7dc6|TEST_WITNESS_RESERVATION/v1 和 TEST_WITNESS/v1 的替身证据|
|TEST_SIGNING|由软件替身父进程管理，见握手套件的测试票据与公钥|软件测试票。正式入口须拒绝测试域|
|PRODUCTION_AUTHORIZATION|独立授权方应经另行认证渠道提供公钥及其固定指纹，部署根尚待确认|仅正式发行方可签发特定条件的执行授权。本轮签发0份|
|正式持久见证|须在整机回滚之外独立持有状态与私钥，并单独部署公钥指纹|正式预算预留和将来的实测返回凭证，部署待核验|

两个本地资格签名进程各自通过系统随机源创建 Ed25519 密钥，私钥只在进程内存存在。公钥、进程号和签署范围记录在同目录 identity.json 文件。独立程序 authority.py 对清单或见证行使不同职责；执行器不提供创建本节两把密钥的入口。岗位和持钥人仍在同一 Ubuntu 账户及 VM 的软件测试边界内。独立审批人的组织身份、外部硬件密钥和故障域在本轮均无实测证据。

候选签名流程在清单冻结后读取 release_candidate/RELEASE_CANDIDATE_MANIFEST.json 的原始字节，以 SHA-256 形成候选声明，Ed25519 签署有序键、无空白的 UTF-8/ASCII JSON。固定签名文件为 trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json，签名不进入被签清单。文件内容清单由发布审计另行逐项读回；公钥指纹须通过独立渠道核对。verify_release.py 接受预先持有的外部指纹，错误签名、指纹、域或文件字节均拒绝。软件替身的任何签名不具备正式执行权限。

Windows 可用 Python 和 cryptography 复核签名，命令参数依次为清单、签名、公钥、--expected-public-sha256 及上表候选签名公钥指纹。未经批准的真实步预算为0。

Windows 补充包 ROBUST_06G_CHAT_REVIEW_20261124T111419Z.zip 的完整文件 SHA-256 为 a8fe917bdf8de1e6f811619035b54d6b8229b3395b1ff88c612d7f73707799eb。归档共214项，两个清单分别验过213项和211项。release_06G 的 NATIVE_PUBLIC_KEY 与 NATIVE_TRIAL 均为空，NATIVE_BUDGET 为0。唯一公钥文件位于06G NORMAL软件替身目录，属于测试域。核验依据为 audit/windows_input_receipt.json（SHA-256 82f1d0a88d86c9c5797b95bbe28a31b70d0127c0a85bdad9b0fed7917f7e9de8）。截至本轮，PRODUCTION_AUTHORIZATION 为 UNBOUND。
