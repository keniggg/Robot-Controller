"""Freeze protocol, split, code and verified data receipts before any model fit."""
import argparse
import importlib.metadata as metadata
import os
from pathlib import Path
import platform
import shutil
import sys

from study import check_root, load, now, require, save, sha


def prepare(root,staged):
    check_root(root)
    for p in (staged/"experiment_protocol.json",
              Path("/tmp/e03a_train/training_protocol.json"),Path("/tmp/e03a_eval/event_evaluation.json")):
        with (root/"configs"/p.name).open("xb") as out:
            out.write(p.read_bytes())
    packages={}
    for name in ("numpy","torch","matplotlib","scipy","Pillow"):
        try:
            packages[name]=metadata.version(name)
        except metadata.PackageNotFoundError:
            packages[name]=None
    save(root/"environment/runtime.json",dict(python=sys.version,interpreter=sys.executable,platform=platform.platform(),
          packages=packages,requested_device="cpu",cpu_total=os.cpu_count(),
          cpu_affinity=len(os.sched_getaffinity(0)),ssd_free_bytes=shutil.disk_usage(root).free, 
          deterministic_training_threads=1,caches_scope="inside version or disabled"))
    save(root/"audit/protocol_preparation.json",dict(utc=now().isoformat(),before_data_train_fit=True,
         configs={p.name:sha(p) for p in sorted((root/"configs").glob("*.json"))}))


def protocol_markdown(root):
    split=load(root/"configs/split_manifest.json")
    train=load(root/"configs/training_protocol.json")
    rules=load(root/"configs/event_evaluation.json")
    contents=["# SIM-E03-A 实验协议与分组划分","",
        "本协议在拟合前冻结。物理来源是 SIM-E02-B 的 11 条完整轨迹，全部使用 CARTON_REAL_001 单一物理代理。"
        "两条历史确定性重复只在来源清单中登记。类别顺序为无接触、仅左、仅右、双侧。双侧保持、稳定性和滑移独立登记。",
        "", "## 输入和模型","",
        "模型使用每 10 ms 的二维无量纲抽象触觉。特征仅含左右响应、有效性、缺测与过期和相对采样年龄。"
        "有效性继承原始共同采样包，采样与交付均采用保存的 2 ms 物理时钟。"
        "已交付的最近样本可被使用，到期后的输出拒识。机器人开口、指令开口和后向差分只用于另设诊断。",
        "", "R0 含即时阈值和带质量检查的迟滞规则。M0-prototype 为因果统计特征加线性分类器。"
        "M1-prototype 为单层、16 维隐藏状态的单向 GRU，使用约 0.5 s 历史。"
        "训练和所有阈值、归一化、权重及早停采用名义训练／验证源组。搭配 CPU 固定随机种子与每组最多 30 epoch。"
        f"实验随机种子起点 {train['training']['seed']}。三类回放条件为 nominal、delay30 和 drop_burst。",
        "", "## 整源分组","",
        "| 折 | 集合 | 试次 | 100 Hz 支持量（无／左／右／双） |",
        "| --- | --- | --- | --- |"]
    seen=set()
    for f in split["folds"]:
        sets=[set(f["source_groups"][s]) for s in ("train","validation","test")]
        require(all(not a.intersection(b) for i,a in enumerate(sets) for b in sets[i+1:]),"Split role overlap")
        require(not sets[2].intersection(seen),"Two test partitions share a source")
        seen.update(sets[2])
        for s in ("train","validation","test"):
            ticks=[f["support"][s][key] for key in split["class_order"]]
            require(min(ticks)>0,"A frozen role lacks one of the four classes")
            contents.append(f"| {f['fold_id']} | {s} | "+", ".join(f[s])+" | "+"/".join(map(str,ticks))+" |")
    require(len(seen)==11,"Outer test partition is incomplete")
    contents += ["","原始触觉、所有退化和诊断分支继承同一个物理 source_group_id。"
                 "跨折训练可使用其他折作为留源测试的轨迹。每折的测试轨迹从本折拟合和选参中完整排除。",
        "", "## 评价与结论范围","",
        "分类按试次、折和条件评价。宏平均 F1 采用有支持真实类别，拒识列单独保存。"
        "全部决策上的正确且有效比例与接受输出准确率同时报告。"
        f"事件预登记 {rules['fixed_event_horizon_s']*1000:.0f} ms 上限，并受下一物理状态边界约束。"
        f"需 {rules['consecutive_valid_decisions_required']} 条连续有效判断，另查物理采样、可用交付与确认机会。",
        "", "真实标定 P0 保持 BLOCKED，正式融合对照保持 HOLD。结果限同一仿真代理的受控抽象观测。"]
    with (root/"reports/SIM-E03-A_实验协议与分组划分.md").open("x",encoding="utf-8") as f:
        f.write("\n".join(contents)+"\n")


def freeze(root,train_program,input_receipt):
    check_root(root)
    required=[root/"configs"/p for p in ("experiment_protocol.json","training_protocol.json",
              "event_evaluation.json","split_manifest.json","label_schema.json")]
    required += [root/train_program, root/input_receipt]
    require(all(p.is_file() for p in required),"Cannot freeze with a missing split, schema, verified input or trainer")
    require(not any((root/"models").iterdir()) and not any((root/"predictions").iterdir()),"Unexpected fit or replay outputs present")
    protocol_markdown(root)
    files=set(required)
    files.add(root/"reports/SIM-E03-A_实验协议与分组划分.md")
    for d in ("configs","scripts"):
        files.update(p for p in (root/d).iterdir() if p.is_file())
    files.update((root/"audit/ssd_binding.json",root/"audit/protected_inputs_start.json",
                  root/"audit/protocol_preparation.json",root/"environment/runtime.json"))
    save(root/"audit/design_freeze.json",dict(
         freeze_timestamp_utc=now().isoformat(),before_training=True,
         files={str(p.relative_to(root)):sha(p) for p in sorted(files)},
         method_selection_uses_test=False,test_variant_scope="replay only"))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    p.add_argument("--prepare",type=Path)
    p.add_argument("--train-program")
    p.add_argument("--input-receipt")
    x=p.parse_args()
    root=x.root.resolve(strict=True)
    if x.prepare:
        prepare(root,x.prepare)
    else:
        require(bool(x.train_program and x.input_receipt),"Freeze needs explicit training program and verified input receipt")
        freeze(root,x.train_program,x.input_receipt)
