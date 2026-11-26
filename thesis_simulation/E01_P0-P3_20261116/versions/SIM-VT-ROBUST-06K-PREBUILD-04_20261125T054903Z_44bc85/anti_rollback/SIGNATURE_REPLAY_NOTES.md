# Windows 独立验签说明

初次 sealed 用例的 SQLite 记录和回执包含 Ed25519 签名及公钥指纹。测试私钥只保存在进程内；该批服务退出前未把原始 32 字节公钥另存，不能对这批原签名补写未知公钥。服务运行时客户端已完成验签，初次回执原样保留。

为使两项双存储回滚在 Windows 可独立复核，另用新服务和新测试身份各重做一次，仅增加纯公开材料与首次预留时的签名 HEAD。见 off_guest_witness/raw/pin_proof_05 和 pin_proof_16。跨平台运行 `python anti_rollback/verify_preserved_signatures.py`，Python 需要 cryptography。脚本验证测试域、公钥 SHA-256、序号、前一摘要、签名 RESERVATION、独立新随机数的签名 HEAD、持久 SQLite 的唯一记录及精确字节内容。封存回执按历史签名进行复核；当前日期不应使历史签名变为可消费授权。

HTTP 失败响应没有签名。已消费事实由成功时的签名预留、签名 HEAD 和在服务独立存储上读回的唯一预留记录佐证。两个个案补验不增加独立物理试次数。
