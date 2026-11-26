"""Verify the blind annotation handoff and seal the Stage A artifacts."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path

from prepare_stage_a import (C01, C02, DOMAIN, VIEWS, hash_file, read_json,
                             repo_state, require_root, write_json)


def csv_rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def checks(root):
    from PIL import Image
    pack = root/"annotation_task"
    frame_index = csv_rows(pack/"annotation_index.csv")
    status = csv_rows(pack/"annotation_status.csv")
    lineage = csv_rows(root/"carton03_data_lineage.csv")
    coord = read_json(root/"results/frozen_coordinate_audit.json")
    assert len(frame_index) == len(status) == len(lineage) == coord["image_count"] == 30
    expected = [f"{view}_{i:06d}" for view in VIEWS for i in range(10)]
    assert all([r["image_id"] for r in table] == expected for table in (frame_index,status,lineage))
    fids = {r["image_id"]: r for r in frame_index}
    for row in status:
        assert row["annotation_completed"] == "false"
        assert not any(row[f] for f in ("visible_status","visibility_cause","annotator_confidence",
                                        "ignore_region_present","notes"))
    assert set(x.name for x in (pack/"images").iterdir()) == {f"{name}.png" for name in expected}
    for row in lineage:
        f = fids[row["image_id"]]
        copy = root / f["image_path"]
        assert hash_file(copy) == row["original_image_sha256"] == hash_file(Path(row["original_image_path"]))
        assert row["image_domain"] == f["image_domain"] == DOMAIN
        assert row["evaluation_status"] == "pending_human_annotation"
        assert not row["annotation_sha256"] and not row["annotation_path"]
        assert not (root/f["expected_json_path"]).exists()
        with Image.open(copy) as image:
            assert image.mode == "RGB" and image.size == (653,489)
    assert not list((root/"annotations/round_01").iterdir())
    for file in ("人工标注规范.md","LabelMe操作指南.md","标注质量检查规范.md"):
        assert (pack/"instructions"/file).stat().st_size > 300
    assert len(list((root/"environment/labelme/bin").glob("python*"))) > 0
    smoke=read_json(root/"results/labelme_gui_validation.json")
    assert smoke["passed"] and smoke["labelme_version"] == "5.5.0"
    assert smoke["formal_json_count_after"] == 0
    provenance = read_json(root / "source_snapshot/frozen_inputs.json")
    changed = [p for p,e in provenance["sources"].items() if hash_file(Path(p)) != e["sha256"]]
    current = repo_state()
    assert not changed and current == provenance["repository"], (changed, current["commit"])
    return dict(frame_count=30, raw_copies_verified=30, masks_in_original_shape=coord["mask_count"],
                historical_source_hashes_rechecked=provenance["count"], historical_changed_count=len(changed),
                original_repo_status_equal=True, guides=3, completed_manual_annotations=0,
                phase_B_started=False, labelme=smoke, output_status="awaiting_user_annotation_and_confirmation")


def write_report(root, facts):
    name = "CARTON-03_人工标注准备报告.md"
    report = f"""# CARTON-03 人工标注准备报告

**阶段 A 已完成，等待 30 帧人工标注和用户确认。** 阶段 B 尚未开始。当前标注状态 0/30，正式标注目录为空。

## 图像与预测域核验

A、repeat、B 每组各 10 帧，源为单场景的三个独立短片段。30 张图从历史原始矫正 RGB 无损逐字节复制，留有原图、冻结推理输入、CARTON-02 复核原图和本任务副本的 SHA256 关联。原图解码 BGR 与历史 rgb.npy 的数据哈希也一一核对。原生 640×480 域保留在历史数据中，标注底板只使用 **653×489 矫正 RGB**。

30 帧使用同一记录 K，fx 395.7683、fy 395.6028、cx 324.9961、cy 250.8340 px。时间戳、相机序列和图像域详见 results/annotation_coordinate_audit.csv。保存时间戳对应离线采集记录，独立曝光时钟仍缺标定。

冻结模型配置为 imgsz 640、conf 0.50、IoU 0.45、CPU、类别 0 carton。原始 653×489 输入内缩放为 640×479，底部填充 1 行至 640×480。源代码与合成样例复核了裁撤该行以及历史最近邻还原。19 张已存布尔掩码均为 489×653，面积、质心和 SHA256 与历史记录一致。11 帧保留历史无预测结果。原模型网格的实际逐帧张量没有归档，检查只确认画布、裁撤和历史舍入规则。没有重新推理，也没有生成任何真实分割准确率、Recall、IoU 或 Boundary F-score。

## 标注工程和启动

在 Ubuntu 图形终端运行以下命令。

```bash
cd '{root}'
bash scripts/launch_labelme.sh
```

| 项目 | 位置 |
|---|---|
| 标注图 | annotation_task/images/ |
| LabelMe 保存目录 | annotations/round_01/ |
| 帧索引和预期 JSON | annotation_task/annotation_index.csv |
| 可编辑的人工状态表 | annotation_task/annotation_status.csv |
| 标注规范、操作指南和自查指南 | annotation_task/instructions/ |
| 隔离安装与复现 | environment/安装与启动说明.md |

依次完成 **A_000000–A_000009 → repeat_000000–repeat_000009 → B_000000–B_000009**。文件列表按字母排序时，从 A 切换到 repeat 后再回到 B。每帧手绘 carton_visible 与必要的 ignore_region，不能确认物理对应的可选角点留空。完成核对及保存 JSON 后，在状态表把 annotation_completed 改为 true。模糊边缘、无可见形状和不确定帧的处理见指南。

Ubuntu 现有 Python 3.8 上建了本版本的 LabelMe 5.5.0 独立虚拟环境，复用系统 PyQt5。X11 图形会话实际启动核验通过。另用合成测试图验证了普通多边形和无形状的复核 JSON、相对 imagePath 解析以及工作目录隔离，测试文件位于独立验证区。用户图像区域只有未叠加的 RGB 文件，正式 JSON 目录保持空白。

## 来源完整性与下一阶段门槛

- 原机器人仓库状态和历史冻结输入 {facts["historical_source_hashes_rechecked"]} 项复核无变化。CARTON-01、CARTON-02、P3-R、P0–P3 及原始 D405 不受本次准备影响。
- carton03_annotation_manifest.json 固定本阶段输入台账。carton03_data_lineage.csv 保留 30 帧来源和冻结预测的反向链接。两份评价与图表清单记录等候人工数据的状态。
- evaluation_config.yaml 预注册主边界容差 2 px 及 1/3 px 敏感性。阶段 B 先审计原始标注合法性、跨文件重复和空形状依据，然后才生成 GT 和评价结果。后续复标会独立抽取每段两帧并隐藏第一次标注。
- SHA256SUMS 为阶段 A 封存时的快照。状态表填写后会变化，对照 source_snapshot/annotation_status_initial.csv 可复核初始值。阶段 B 会对人工 JSON 和提交的状态表另行登记哈希。
"""
    with (root/"reports"/name).open("x",encoding="utf-8") as stream:
        stream.write(report.rstrip()+"\n")


def finish(root):
    require_root(root)
    validation = checks(root)
    write_json(root/"results/stage_a_validation.json",validation)
    write_report(root,validation)
    manifest = root/"SHA256SUMS"
    with manifest.open("x",encoding="utf-8") as stream:
        for p in sorted(root.rglob("*")):
            if p == manifest or not p.is_file():
                continue
            relative = p.relative_to(root)
            stream.write(f"{hash_file(p)}  {relative}\n")
    print(json.dumps({k:v for k,v in validation.items() if k!="labelme"},ensure_ascii=False))


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    finish(p.parse_args().root.resolve(strict=True))
