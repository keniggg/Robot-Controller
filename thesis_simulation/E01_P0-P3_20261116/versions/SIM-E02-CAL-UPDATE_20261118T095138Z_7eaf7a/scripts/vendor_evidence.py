"""Record the current manufacturer statements and their evidence boundaries."""
import argparse
from datetime import datetime, timezone
from pathlib import Path

from skin_study import P0, check_root, require, save, sha

CLAIMS=(
("V01","样品 1 对应左侧电子皮肤","厂家样品编号。现仓库历史左侧地址 2 是另有资料的工程绑定，仍需核对本次序列号。"),
("V02","样品 2 对应右侧电子皮肤","厂家样品编号。现仓库历史右侧地址 1 是另有资料的工程绑定，仍需核对本次序列号。"),
("V03","整面力值为同一块电子皮肤 60 通道求和","已核对历史同侧 60 数值的数组求和。力的单位要按模式及记录识别。"),
("V04","厂家整面标定输出为 N","本地设备可返回 ADC 或设备报告的 mN。厂家试验页面的数据转换未随反馈提供。"),
("V05","厂家声明无外部压力时输出为 0","通过零载、原始与归零后稳态、重复加载回零和漂移独立验证。"),
("V06","厂家用 10 g 标准砝码做最小触发测试","10 g 对应用约定重力换算的 0.0980665 N 名义重力。实际触发判据、位置、测量数据、成功率及独立阈值仍未知。"),
("V07","±15% 声明适用于 0.5–20 N 整面测试","0–0.5 N 区间尚未经验证，局部点按也缺少该准确度声明。"),
)


def write(root):
    check_root(root)
    source=root/"source_snapshot/厂家反馈_用户转述原文.txt"
    old=P0/"results/SIM_E02/p0_acceptance.json"
    receipt=dict(schema_version=1,archived_utc=datetime.now(timezone.utc).isoformat(),
        accepted_evidence_type="manufacturer statements as relayed verbatim by user",
        independent_physical_load_tests_since_update=0,
        historical_P0_status_preserved="BLOCKED",original_historical_gate=str(old),
        original_historical_gate_sha256=sha(old),
        source=str(source.relative_to(root)),source_sha256=sha(source),
        explicit_boundary="none of the new device-load claims are independent measurements",
        items=[dict(id=k,claim=c,classification="manufacturer_confirmed",independent_scope=d) for k,c,d in CLAIMS],
        whole_surface_claim=dict(range_N=[.5,20.],manufacturer_relative_error_limit=.15,
             applicability="whole surface only, below 0.5 N not validated"),
        trigger_test_standard_mass_kg=.01,
        fixture_and_low_load_actual_data="unknown")
    save(root/"audit/vendor_evidence.json",receipt)
    doc=["# 厂家证据更新报告","",
         "本报告归档用户转述的厂家反馈，补齐了样品左右归属、整面求和与单位说明。"
         "厂家原始试验日志、回传的每通道标定表和当次硬件序列号未纳入本次材料。"
         "历史标定 P0 仍为 BLOCKED，本轮没有实际加载。","",
         "| 证据 ID | 已由厂家确认 | 可验证范围与缺项 |","| --- | --- | --- |"]
    doc.extend(f"| {k} | {c} | {d} |" for k,c,d in CLAIMS)
    doc.extend(["","## 单位和低载边界","",
        "设备报告 mN 模式且 60 通道完整有效时，同侧总和除以 1000 才表示 N。"
        "ADC 数值求和应保留 ADC 总量。厂家整面 N、SDK 接口的模式条件和本地上位机输出量纲分别留证。",
        "",
        "0.5 N 和 1 N 是本轮独立整面方案的明示参考点。10、20、30、50 g 属于低载检查。"
        "低载优先评价信号可检测性、零载漂移、重复性、迟滞和绝对误差。用 10 g 做测试的陈述不提供真实检测下限。"
        "逐通道参数、有效量程、安装坐标、各位置响应和实际单件零点仍待独立证据。",
        "", "## 证据分类","",
        "- 已由厂家确认的七条声明见上表。", 
        "- 已由源码验证的帧解析、ADC 和 mN 模式、主机可能的扣零与滤波、同侧求和、历史地址及导出路径见《SDK 与上位机处理链只读分析》。",
        "- 需要实际加载验证的部分包括零载稳定性、10 g 触发、低载分级响应、整面误差、卸载回程和位置相关性。",
        "- 仍未知的设备项见《仍缺参数清单》。完整逐点转换、厂样与实际设备唯一绑定，以及真实标定后的仿真参数继续待证。",
        "", "原始图片、生产仓库和历史 SIM-E02-P0P1 成果经只读保护记录核验。"])
    with (root/"reports/厂家证据更新报告.md").open("x",encoding="utf-8") as f:
        f.write("\n".join(doc)+"\n")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    write(p.parse_args().root.resolve(strict=True))
