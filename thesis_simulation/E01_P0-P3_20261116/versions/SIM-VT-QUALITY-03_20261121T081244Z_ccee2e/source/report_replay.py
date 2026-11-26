"""Summarize source-recovery and causal baseline evidence without loading observations."""
import argparse
from pathlib import Path

from recover_visual_sources import read, sha


def report(root):
    recovery = read(root / "audit/visual_source_recovery.json")
    base = root / "results/baseline"
    full = read(base / "causal_replay_receipt.json")
    prefix = read(base / "prefix_consistency.json")
    assert full["status"] == prefix["status"] == recovery["status"] == "PASS"
    counts = full["counts"]
    table = [
        "| 组件 | 已恢复的实际源码或配置 | SHA-256 |",
        "|---|---|---|",
    ]
    names = {
        "tracker": "V1/V2 TrackerSuite", "tracker_config": "跟踪配置", "quality": "Q0、Q-age、Q1 Gate",
        "quality_config": "质量门配置", "adapter": "检测接收与消费", "detector_code": "原检测锚点上游",
        "detector_wrapper": "原检测包装", "archived_detector_registry": "原冻结检测与帧登记",
    }
    for name, display in names.items():
        entry = recovery["source_records"][name]
        assert sha(root / entry["snapshot_path"]) == entry["sha256"]
        table.append(f"| {display} | `{entry['snapshot_path']}` | `{entry['sha256']}` |")
    paragraphs = [
        "# P0–P1 冻结视觉源码与完整因果回放",
        "",
        "SOURCE_RECOVERY 与 BASELINE_CAUSAL_REPLAY 均通过。源码和配置取自 CONTACT-COOBS 正式进程的实际加载配置，与导入执行回执、持久化哈希及版本原文件逐项对账。V1/V2、Q1 与接收消费源码已保存原字节。",
        "",
        *table,
        "",
        "TrackerSuite 和 Gate 的递归自有依赖由源码导入清单核验。两者直接依赖 Python 标准库、NumPy 和 OpenCV。接收消费适配器及上游冻结检测代码随正式执行证据保留。回放执行原适配器的 reset_sequence 和 consume，检测器构造、推理和渲染均不调用。模型权重仅记录原身份。",
        "",
        f"回放从正式帧 0 新的空状态开始，实际使用 {full['exposures']} 次顺序交付曝光及封存检测消息。调度检测 {counts['detector_scheduled']} 次，其中 {counts['accepted_detector_anchor']} 张已接受的检测掩码进入原始播种接口。视觉输入使用帧元数据白名单、当时 RGB-D、深度支持及已接收掩码。",
        "",
        f"V1/V2 共 {full['method_rows']} 条离散与诊断记录完全一致，包括跟踪参考、有效性、Q1 状态、原因及时间身份。浮点逐字段比较使用 IEEE 754 十六进制值，差异 {counts.get('different_rows',0)} 条。每种方法 {counts['candidate_masks_equal_V1']} 张候选的 NPY SHA-256 逐字节相符。候选、拒绝提案和区域外支持共 {counts['raster_pairs_equal']}/{counts['raster_pairs']} 项一致。前序参考更新和有效证据状态由原组件重新生成，选定帧还保留调用过程中的浮点仿射矩阵、光流点及内点和前后向诊断。",
        "",
        f"独立截断回放从同一帧 0 消费到帧 {prefix['prefix_exposures']-1}，共 {prefix['compared_method_rows']} 条输出与完整回放对应前缀逐字节一致。只读哈希核验涵盖完整封存索引。前缀实验的算法没有读取截断后的任何图像或消息。",
        "",
        f"本次完整回放实测墙钟 {full['replay_wall_seconds']:.3f} s。Python {full['runtime']['python_version'].split()[0]}，NumPy {full['runtime']['modules']['numpy']['version']}，OpenCV {full['runtime']['modules']['cv2']['version']}。运行记录和原在线交付时钟各有独立含义。Q1 原放行输出逐项复现，按照冻结掩码指标的监督评分在后续独立阶段完成。",
        "",
        "本轮新增物理试次、积分、RGB-D 渲染、YOLO 运行和硬件连接均为 0。基线进程不读取真值掩码、接触事件及阶段标签作为算法输入，候选和原可见性真值继续存放在其既有父版本。",
        "",
    ]
    with (root / "reports/P0-P1_冻结视觉源码与因果回放.md").open("x", encoding="utf-8") as f:
        f.write("\n".join(paragraphs))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", required=True, type=Path)
    report(p.parse_args().root.resolve(strict=True))
