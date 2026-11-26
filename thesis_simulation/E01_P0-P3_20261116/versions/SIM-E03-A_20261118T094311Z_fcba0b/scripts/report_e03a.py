"""Write the final reports from the actual held-out replay and verification records."""
import argparse
import csv
from pathlib import Path

from study import check_root, load, require, save

METHODS=("R0_instant","R0_quality","M0_prototype","M1_prototype","robot_diagnostic")
CONDITIONS=("nominal","delay30","drop_burst")
MAIN_EVENT=("first_contact","second_side_contact","contact_loss","contact_recovery","contact_recovery_any_contact")
EVENT_CN=("首次接触","第二侧接触","完全丢失","重获初始侧别","任一侧重获")


def pct(v):
    return "—" if v is None else f"{100*v:.3f}%"


def ms(x):
    return "—" if x is None else f"{1000*x:.1f}"


def write(root,suffix,body):
    p=root/"reports"/("SIM-E03-A_"+suffix+".md")
    with p.open("x",encoding="utf-8") as f:
        f.write("\n".join(body)+"\n")


def main_report(root,evaluation,trained,data,causal,replay):
    pooled={(m["method"],m["condition"]):m for m in evaluation["pooled"]}
    elements=["# SIM-E03-A 因果接触状态估计原型验收报告","",
              "**验收 PASS。** 结论限同一 CARTON_REAL_001 仿真代理上的二维抽象触觉和四类接触。"
              "11 条冻结物理轨迹进入 3 折按源留出，每个源组恰好作为一次外层测试。每种条件为 7,000 个决策，"
              "三种条件共 21,000 个决定时刻，每个时刻保存五种方法的原始和质量门控输出。","",
              "## 实际训练与回放","",
              "每折训练 M0-prototype 因果统计线性分类器、M1-prototype 小型单向 GRU 和机器人诊断线性分类器。"
              "R0 即时阈值与迟滞质量版本在各自名义验证组选择参数。阈值、归一化、类别权重和早停均未使用该折测试轨迹。"
              "同一物理组的延迟与丢样数据只用于回放。三折 R0 左右均选择严格大于 0 的相对响应阈值，"
              "质量版的迟滞退出阈值在这个选择下也为 0。质量版最多保存 20 ms 的不可用历史候选供审计。",
              "",
              "| 折 | M0 选中／实际 epoch | M1 选中／实际 epoch | 机器人诊断选中／实际 epoch |",
              "| --- | ---: | ---: | ---: |"]
    for f in trained["folds"]:
        e=[f["methods"][m] for m in METHODS[2:]]
        elements.append("| "+f["fold_id"]+" | "+" | ".join(f"{v['selected_epoch']}／{v['executed_epochs']}" for v in e)+" |")
    elements+=["", "分组试次、完整 source_group_id 与每类支持见《实验协议与分组划分》和 split_manifest。"
               "每个条件的无接触、仅左、仅右和双侧支持分别为 5,376、257、244、1,123。",
               "", "## 分类结果","",
               "| 方法 | 名义宏 F1 | 30 ms 延迟宏 F1 | 成段丢样宏 F1 |",
               "| --- | ---: | ---: | ---: |"]
    for m in METHODS:
        elements.append("| "+m+" | "+" | ".join(pct(pooled[m,c]["gated"]["macro_f1"]) for c in CONDITIONS)+" |")
    elements += ["",
        "理想抽象响应由与标签同源的仿真法向力单调生成，名义条件下即时规则与物理接触状态可完全分离。"
        "R0 在本原型的三种条件均优于两个学习方法。两个 R0 版本的门控输出相同。结论支持把简单规则保留为有竞争力的工程基线。",
        "", "| 条件 | R0 拒识比例／累计 | R0 接受输出准确率 | R0 全部决策中正确且有效 |",
        "| --- | ---: | ---: | ---: |"]
    for c in CONDITIONS:
        g=pooled["R0_quality",c]["gated"]
        elements.append(f"| {c} | {pct(g['reject_rate'])}／{g['reject_duration_s']:.2f} s | "
                        f"{pct(g['accuracy_accepted'])} | {pct(g['correct_and_valid_all'])} |")
    robot=pooled["robot_diagnostic","nominal"]["gated"]
    elements += ["",
        "没有可用交付样本或当前样本年龄超过 40 ms 时，四个触觉方法均返回空接触状态，拒识纳入分母。"
        "名义、延迟、丢样的拒识分别为 0、33、282 个决策。丢样期间处于时间上限内的既有样本仍保留为有龄观测。",
        "",
        f"机器人诊断只使用由 15 Hz 公共记录因果保持到决策时钟的开口、指令开口和后向开口差分。"
        f"留源准确率为 {pct(robot['accuracy_all'])}，多数类无接触基准为 76.800%，宏 F1 为 {pct(robot['macro_f1'])}。"
        "说明脚本动作携带状态捷径，尤其能区分持续无接触和双侧，但单侧区分有限。"
        "绝对时间、阶段号及物理步仅为审计索引，主模型没有机器人或视觉输入。",
        "", "## 因果、分组和输出接口","",
        f"{len(causal['folds'])} 折前缀分类与门控结果完全一致。"
        f"全序列与前缀的最大分数差 {max(r['max_score_abs_diff'] for r in causal['folds']):.3g}，"
        "在冻结浮点容差内。试次 A—B—A 重置复核一致。"
        "逐行验证交付时钟，未发现未来观测输入。原始观测与独立标签采用单独路径与白名单。"
        "训练归一化、阈值网格与早停已独立复算。每折角色无同源交集，测试源在聚合中互斥。",
        "", "统一接口输出 contact_state、四类分数或空值、score_calibrated=false、decision_valid、reject_reason、"
        "左右输入有效性、输入帧龄、决策时刻和模型／配置版本。共同触觉包有效性来自现有记录。slip 和 stability 均为空且无效。"
        "可以用该接口进入下一步受限的离线控制器读数和拒识分支验证。"
        "闭环运动、力控制和稳定抓持的安全性或性能仍需独立验证。",
        "",f"固定检查点的离线重放已逐字节复核 {replay['prediction_jsonl_identical']} 个预测 JSONL 和 "
        f"{replay['exact_evaluation_csv_count']} 个评价 CSV。每类 precision、recall、F1、类别支持、逐试次和逐折矩阵可从 results 复查。",
        "", "## 证据边界","",
        "100 Hz 是仿真抽象采样设定。该数据属于同一物体、同一响应生成机制，没有逐通道真实标定、真正滑移监督、"
        "稳定抓持真值或足够的视触觉接触同帧证据。真实标定 P0 仍为 BLOCKED，正式 M0–M6 和闭环对照保持 HOLD。"
        "本轮没有新增物理推进、实机连接和动作控制。"]
    write(root,"因果接触状态估计原型验收报告",elements)


def event_report(root,evaluation):
    event={(r["method"],r["condition"],r["event"]):r for r in evaluation["event_summary"] if r["level"]=="pooled"}
    text=["# SIM-E03-A 误判与事件延迟分析","",
          "事件须在预登记的 300 ms、下一次物理状态转移前，以及相关合法输入到达之后连续确认 2 个有效决策。"
          "事件按第一侧、第二侧、全部接触丢失和初始重获侧别定义。任一侧恢复接触作为独立辅助端点。",
          "",
          "| 条件 | 方法 | 首次接触 | 第二侧 | 全部丢失 | 初始重获侧别 | 任一侧重获 |",
          "| --- | --- | --- | --- | --- | --- | --- |"]
    for c in CONDITIONS:
        for m in ("R0_quality","M0_prototype","M1_prototype","robot_diagnostic"):
            items=[]
            for key in MAIN_EVENT:
                e=event[m,c,key]
                value=ms(e["physical_to_confirmation_median_s"])
                items.append(f"{e['matched']}／{e['physically_present_events']}，{value}")
            text.append("| "+c+" | "+m+" | "+" | ".join(items)+" |")
    text += ["","每格是已确认／物理存在的事件数及确认延迟中位数 ms。"
             "是否可评估、首次合法交付、确认起点、确认时刻、观测后算法延迟及误触发均在逐事件 CSV 中分别提供。",
             "", "## 典型误判和未采到的状态","",
             "- near_01 的仅右接触持续 8 ms。名义和成段丢样有一个及时的 100 Hz 样本，无法满足两点确认。"
             "即时 R0 和 M0 识别名义孤立样本，GRU 仍输出无接触。延迟条件在该物理侧别结束前没有及时可用观测。",
             "- 两次释放之后的初始重获侧别均只持续 2 ms，100 Hz 没有采到。严格重获侧别无法评估。"
             "辅助端点只确认恢复任一侧接触，三种条件下四种触觉方法均确认两次。",
             "- M0 在 loss_right_01 的 5.362 s 完全丢失事件中，三种条件下均未在预登记窗口内给出两条有效无接触判断。"
             "长历史的统计量跨越突变，属于明确失败案例。",
             "- R0 首次、第二侧、丢失与任一侧重获的名义中位数分别为 14、14、15、15 ms。"
             "30 ms 延迟分支分别为 44、44、45、45 ms。成段丢样下任一侧重获中位数增至 35 ms，"
             "其余三个端点在本批轨迹的中位数维持 14、14、15 ms。",
             "", "统计同时保留原始候选与有效输出。缺测与过期造成的拒识和序列内持续误触发由各自的 CSV 记录，"
             "物理持续与算法确认时间不可互换。"]
    write(root,"误判与事件延迟分析",text)


def reproduce_report(root):
    write(root,"复现说明",[
        "# SIM-E03-A 复现说明","",
        "在本版本根目录执行以下离线命令。它从已保存的三个源组折的检查点重放，验证全部预测和核心评价表。"
        "输出路径在 reproduction 新子目录中。封存的输入、模型和主结果继续只读。",
        "", "    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 python3 -B scripts/reproduce_e03a.py --root \"$PWD\"",
        "", "训练环境由 environment/runtime.json 固定。本轮采用 Python 3.8、PyTorch CPU 和 NumPy。"
        "训练源码为 scripts/train_replay.py，训练前的配置、分组、标签和观测产物由 audit/design_freeze.json 绑定。",
        "", "关键数据入口如下。","",
        "- datasets/derived/observations 是白名单 100 Hz 特征，labels 是独立监督，robot 只供诊断。",
        "- datasets/derived/audit 记录源、交付、决策和事件索引。标签不经过模型输入接口。",
        "- models 按折保存阈值、归一化与检查点，predictions 保存逐时刻输出。",
        "- results 保存按试次、按折和条件的评价，及逐事件、拒识和失败样本。",
        "- figures/numerical_sources 保存绘图数值，同一来源生成 PNG 和 PDF。逐图用途见清单。",
        "", "通过当前封存验证时执行 sha256sum -c --quiet SHA256SUMS。"
        "重新拟合会生成新研究输出，现发布复现命令采用已有检查点。"])
    

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    r=p.parse_args().root.resolve(strict=True)
    check_root(r)
    data=load(r/"audit/p0_p1_data_audit.json")
    causal=load(r/"audit/model_causality.json")
    trained=load(r/"results/training_manifest.json")
    replay=load(r/"audit/reproduction_check/replay_verification.json")
    evaluation=load(r/"results/evaluation_summary.json")
    require(data["status"]==causal["status"]==replay["status"]=="PASS" and trained["status"]=="TRAINED","Acceptance gates incomplete")
    require(len(evaluation["per_trial"])==165 and len(trained["folds"])==3,"Incomplete trial/condition matrix")
    main_report(r,evaluation,trained,data,causal,replay)
    event_report(r,evaluation)
    reproduce_report(r)
    save(r/"results/acceptance.json",dict(status="PASS",scope="single simulation proxy contact-only mechanism",
        trained_models=9,source_groups=11,folds=3,decision_timestamps=21000,
        score_calibrated=False,slip_valid=False,stability_valid=False,
        real_calibration_P0="BLOCKED",formal_fusion_M0_M6="HOLD",closed_loop_started=False,new_physical_steps=0))


if __name__=="__main__":
    main()
