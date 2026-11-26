# 已封口固定板工位的无损归档

仅当上层流程确认紧邻后继工位已完成、后继处理也已释放旧前驱 `evidence.bag` 的全部读者，才可使用。调用方提供两个规范绝对路径，前驱在前、后继在后。脚本校验两站各自的终态与录制封口回执。相邻关系和剩余读者需要由上层调度确认。

```bash
nice -n 12 /usr/bin/python3 -sB archive_closed_bag.py \
  "$predecessor_station" "$successor_station" \
  --codec zstd6 --predecessor-readers-finished
```

`zstd3` 和 `zstd6` 使用本机 `libzstd.so.1`。`bz2` 使用 Python 标准库的第 9 级。每项任务最多选择一种编码。原 bag 保留在位。归档本身占用额外空间，运行前须为本次压缩文件预留空间。

压缩内容和回执在前驱工位目录内独立生成，最终文件名排他发布。程序从磁盘回读刚压缩的文件，逐字节解压，对比完整原数据的长度和 SHA256，再写入 `evidence.bag.l6.zst.verified.json` 等对应回执。程序返回 0 且压缩文件与回执齐全时才算成功。若只见压缩文件、回执缺失或路径已占用，请保留现状核查。程序不回收原袋，后续归档策略由上层单独处理。

测试证据见同目录的 `offline_benchmark_i0amkbt3.json`，包含封口记录、原始和回读 SHA256、三种压缩策略计时与容量、拒绝用例、候选源码 SHA256。该测试只在 `/tmp` 中对真实已封口袋的副本写入文件。
