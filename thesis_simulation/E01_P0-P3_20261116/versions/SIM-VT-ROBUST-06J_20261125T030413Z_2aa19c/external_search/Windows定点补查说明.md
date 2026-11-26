# Windows 定点外部补查

归档的 06H Windows 核验已有实测记录。先读 `historical/mjb_search_receipt.json`。复用的 21 个归档覆盖 18 个具名外层包和 3 个具名嵌套包，包含 9,653 条目录记录。旧脚本对选定包的普通成员逐一取 SHA-256，另查交接目录和 C 盘指定审阅目录中的具名松散候选。旧回执的 `exact_digest_hits` 同时容许模型和库两种哈希；唯一命中的是 MuJoCo 库，模型精确命中为 0。旧程序的嵌套包规则为具名 06 系 ZIP，深度限制见原脚本。

该回执定位到 D 盘的 `成信研究生院\论文写作辅助工具\大论文写作\ubuntu文件供codex使用\交接包` 以及 `C:\Users\lv\OneDrive\文档\ChatGPT\毕业设计` 中的 06 系审阅目录。除这些已见范围，OneDrive 项目其他位置、D 盘项目其他位置及未挂载的外盘没有完整内容核查凭证。本轮 Ubuntu 只核验了先前 Windows ZIP 的身份、指定成员和 guest 可见挂载。VMware 共享列名工具退出 1；客体没有得到共享名。`windows_external_search_receipt.json` 的 `current_full_windows_match_count` 为空。

如 Windows 侧已另有覆盖扩大范围的检索回执，先交回该回执及来源哈希，无需再运行补查。否则可在 Windows 本机使用 PowerShell，将下例的具体目录换为已登记且本地可读取的额外毕业设计目录，输出文件放在输入树之外：

```powershell
py -3 -B .\external_search\windows_incremental.py --root 'D:\已登记的研究备份\具体子目录' --output '.\supplement_windows_result.json'
```

可重复提供 `--root`。没有命令行选项可改目标哈希。指定目录内的松散常规文件和支持的 ZIP/NPZ 成员按完整字节哈希核对；新 ZIP 嵌套以标志识别，与历史库存字节哈希相同的归档继承原检查范围。ZIP 序号随成员名保存，避免重复成员名混淆。未知封装、读取异常、链接/云占位文件或达到嵌套/解压预算均会留下范围缺口。默认不会下载云文件，不连接云账户，不遍历整盘。压缩流包中的非 ZIP 成员、任意自定义嵌入数据仅有整文件哈希。若获得命中，应保留原件和精确路径/成员编号，二次读回并将原件与回执一并交回。本工具只产生独立检索回执。

`supplement_fixture_receipt.json` 记录了 Linux 上的合成字节夹具测试。Windows 客体没有在本轮产生新的检索样本、模拟积分或正式授权。
