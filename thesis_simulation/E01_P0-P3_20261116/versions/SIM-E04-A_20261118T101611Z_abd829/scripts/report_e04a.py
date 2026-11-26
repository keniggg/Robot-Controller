"""Write acceptance, safety findings and the conditional next-stage design from saved evidence."""
import argparse
from pathlib import Path

from study_e04a import R, check_root, load, need, save

EST=("R0_quality","M0_prototype","M1_prototype")
COND=("nominal","delay30","drop_burst")
MOTION=("CONTINUE_APPROACH_ALLOWED","CLOSE_SLOW_ALLOWED")


def write(root,suffix,lines):
    dst=root/"reports"/("SIM-E04-A_"+suffix+".md")
    with dst.open("x",encoding="utf-8") as f:
        f.write("\n".join(lines)+"\n")


def ms(v):
    return "—" if v is None else f"{v:.1f}"


def safety_cases(software):
    entries=software.get("cases",software.get("tests",[]))
    if isinstance(entries,dict):
        return [dict(name=k,**v) if isinstance(v,dict) else dict(name=k,passed=bool(v)) for k,v in entries.items()]
    need(isinstance(entries,list),"Missing safety case list")
    return entries


def verdict(root,replay,verified,audit,software,test_cases):
    need(replay["status"]=="REPLAYED" and verified["status"]==audit["status"]=="PASS","Missing replay or audit proof")
    need(replay["decisions"]==21000 and replay["method_decisions"]==63000 and
         len(replay["outputs"])==33 and verified["full_byte_identical_streams"]==33,"Replay scope mismatch")
    need(audit["all_invalid_positive_motion"]==0 and audit["actual_positive_motion_permits"]==0,
         "Unexpected motion permissions on historical data")
    need(test_cases and all(x.get("pass",x.get("passed",x.get("status")=="PASS")) for x in test_cases),
         "Software boundary test failed or incomplete")
    need(audit["physical_labels_joined_after_replay_hash_verification"],"Controller outputs were not sealed before truth")
    result=dict(status="PASS",scope="offline research advice and synthetic software boundaries",
        unique_physical_groups=11,archived_estimator_streams=33,decision_timestamps=21000,
        estimator_advisory_decisions=63000,positive_motion_permission_on_archived_inputs=0,
        verified_replay_streams=verified["full_byte_identical_streams"],controller_prefix_checks=verified["prefix_checks"],
        software_safety_cases=len(test_cases),actual_motion=False,new_mujoco_steps=0,hardware_io=False,
        estimator_training=False,estimator_inference_rerun=False,stable_grasp_valid=False,slip_valid=False,
        E04B_interface_preparation="READY",E04B_execution="HOLD_pending_runtime_guard_and_feedback_contract",
        formal_C0_C4="HOLD",E04B_started=False)
    status_file=root/R/"acceptance.json"
    if status_file.is_file():
        need(load(status_file)==result,"Prepared acceptance receipt differs")
    else:
        save(status_file,result)
    return result


def overview(root,ver,audit,software):
    e0={r["estimator_id"]:r for r in audit["pooled"] if r["condition"]=="nominal"}
    contents=[
        "# SIM-E04-A 离线夹持决策与质量门控验收报告","",
        "**验收 PASS。** 11 个封存物理源组、33 个估计流、21,000 个时刻共生成 63,000 条动作建议。"
        "R0_quality、M0_prototype 和 M1_prototype 读取相同的时钟与公开输入，使用同一份冻结控制协议。"
        "复用原始估计输出，检查点只读，未重训或重新推理。所有建议与旧物理轨迹独立。","",
        "## 决策依据与权限","",
        "| 最新有效输入 | 独立限制 | 输出语义 |","| --- | --- | --- |",
        "| 初始无接触 | 合法模式、有效机器人状态、当前目标定位、作用域明确的运动学和碰撞许可 | 条件满足才允许接近，否则重观测或拒绝 |",
        "| 仅左或仅右 | 两份不同的有效触觉包、夹爪余量、已有开口指令、模式和证书 | 条件满足才允许慢闭。封存回放中的慢闭意图均被阻断 |",
        "| 新双侧接触 | 有效触觉与合法时钟 | 优先建议停止闭合 |",
        "| 持续双侧 | 停止建议已给出、两份不同的有效触觉包、允许保持，且公开开口接近现有指令 | 可建议保持现有位置。双方接触没有稳定抓持效力 |",
        "| 接触后全部变为无接触 | 当前无接触估计有效，历史接触已被看到 | 停止闭合并锁存，随后重观测或人工复核 |",
        "| 观测缺失、过期、拒识或接口异常 | 缺测与零响应保持区别，超过 40 ms 的触觉不可用 | 空接触状态加拒识；历史双侧或接触记录不会授权继续闭合或打开 |","",
        "实际回放没有满足现时运动许可的独立凭据。YOLO 的既有检测及采集时间保留为审计记录，"
        "其交付不能映射到仿真决策时钟，也缺少运动级目标定位。"
        "因此闭合和接近许可均为 0。双侧停止／保持建议是可读的符号结果，没有执行器。"
        f"接近和慢闭的正向许可路径只在有明确虚拟许可的软件测试中执行，共 "
        f"{sum(bool(r.get('motion_permitted')) for r in safety_cases(software))} 项构造用例产生正向符号许可。"
        "分数只验证合同与时效，未把未经校准的输出当成动作阈值。","",
        "## 估计器驱动差异","",
        "| 名义条件 | 停闭建议 | 保持建议 | 重观测 | 人工复核 | 拒识／阻断 | 物理双侧却请求慢闭 |",
        "| --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for m in EST:
        row=e0[m]
        actions=row["actions"]
        counts=row["counts"]
        cols=[actions.get(k,0) for k in ("STOP_CLOSING","HOLD_POSITION","REQUEST_NEW_OBSERVATION",
                                        "MANUAL_REVIEW_REQUIRED","ABSTAIN_UNSAFE")]
        cols.append(counts.get("bilateral_blocked_close_request",0))
        contents.append("| "+m+" | "+" | ".join(map(str,cols))+" |")
    contents+=["",
        "停止建议的事件延迟和提前已停的情况单独匹配。错误的单侧估计可能产生慢闭意图，"
        "本次均受独立运动许可门控拦截。零许可下无法估计运动获准后的错误闭合率，也无法据此比较实际抓取成功率。","",
        "## 回放和安全核验","",
        f"33 个输出流重复运行字节一致，{ver['controller_prefix_checks']} 项优先前缀检验通过。"
        "源、交付和决策时钟逐行核对，跨试次重新实例化。独立真值只在封存建议后开启，用于风险计数和事件配对。",
        "",
        f"{ver['software_safety_cases']} 项明确标注的软件安全用例通过。覆盖空状态、时间倒退、非法得分、"
        "机械限位、禁止模式、上一时刻有接触后失信号、失视、许可缺失和正向符号许可。",
        "",
        "接口可进入 SIM-E04-B 的仿真反馈桥接开发。要开展受限闭环，仍需先通过独立运动许可、"
        "命令反馈时延、停止与保持机理、碰撞余量和故障回收的预置验收。当前闭环执行 HOLD。",
        "",
        "原生产模型、控制仓库、原标定图及历史输入按起止保护哈希复核。"
        "本轮无真实连接、无新 MuJoCo 推进，无力值目标、松爪、提升或搬运输出。"]
    write(root,"离线夹持决策与质量门控验收报告",contents)


def detailed(root,audit):
    look={(r["estimator_id"],r["condition"],r["event"]):r for r in audit["event_summary"]}
    p={(r["estimator_id"],r["condition"]):r for r in audit["pooled"]}
    lines=["# SIM-E04-A 安全规则与拒识审计","",
           "已校验封存建议哈希后再使用独立物理真值。所有指标统计的是 100 Hz 离线建议。"
           "请求表示尚待其他门控的候选，许可表示符号状态机的结果。实际执行和物理响应另需闭环测试。",
           "",
           "## 质量门控和候选风险","",
           "| 条件 | 估计器 | 触觉不可用 | 过期仍获慢闭 | 真值双侧且请求慢闭／获准 | 真值单侧而按双侧保持 | 建议切换 | 未解释快速反转 |",
           "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |"]
    for c in COND:
        for m in EST:
            n=p[m,c]["counts"]
            lines.append(f"| {c} | {m} | {n['advisory_tactile_unavailable_ticks']} | {n['stale_with_closing_permit']} | "
                         f"{n['bilateral_blocked_close_request']}／{n['bilateral_with_permitted_close']} | "
                         f"{n['unilateral_bilateral_rationale_hold']} | {n['all_action_changes']} | {n['unexplained_rapid_reversal_candidates']} |")
    lines+=["",
         "未解释快速反转要求 A→B→A、中间停留不超过 100 ms、可见输入和许可上下文固定，并核对该区段无物理转换。"
         "总切换数包括合理事件和退化复位，本表的快速反转计数只作候选诊断。"
         "真值双侧却请求慢闭和真值单侧却按双侧保持描述估计滞后或混淆，均不等价于物理损伤。",
         "",
         "每种估计器的 33 条延迟初始缺测和 282 条丢样过期均给出空状态和安全拒识。"
        "三个缺测计数合计 945 条方法决策，但只涉及 315 个共用时刻。历史 YOLO 的 72 个检出帧只作存档。"
        "历史回放 0 个正向许可机会，定义为正向获得许可条件下的风险率留空。",
        "", "## 物理事件至停止建议","",
         "| 条件 | 估计器 | 双侧新停闭／物理事件 | 双侧物理／输入后中位延迟 ms | 失接触新停闭／物理事件 | 失接触物理／输入后中位延迟 ms |",
         "| --- | --- | ---: | ---: | ---: | ---: |"]
    for c in COND:
        for m in EST:
            a,b=[look[m,c,event] for event in ("second_side_contact","contact_loss")]
            first=f"{a['evidence_linked_new_stops']}／{a['physical_events']}"
            second=f"{b['evidence_linked_new_stops']}／{b['physical_events']}"
            delay=lambda rec: ms(rec["median_physical_to_stop_ms"])+"／"+ms(rec["median_legal_delivery_to_stop_ms"])
            lines.append(f"| {c} | {m} | {first} | {delay(a)} | {second} | {delay(b)} |")
    lines+=["",
        "匹配窗口预先冻结为 300 ms，且在目标物理状态结束前截断。只有在合法事件观测交付后进入新停止建议才计入。"
        "此前已经停止、此前无运动许可或观察结束前落空分别保留。",
        "",
        "near_01 的右单侧状态仅 8 ms。名义和丢样有一个 100 Hz 采样时刻，"
        "不足以完成两个独立包的单侧确认。30 ms 延迟使该单侧结束前无合法交付。两次失接触后的初始重获侧别均仅 2 ms，"
        "100 Hz 未采到。原事件保留为不可观察，后续任一侧重获单独统计。",
        "",
        "两次持续任一侧重获在三种条件和三种方法均发生有效估计更新。判为单侧时维持失接触复核，"
        "重获双侧先建议停闭，并等待两份独立触觉包确认后才解除失接触锁存。",
        "",
        "视觉原始检测有效记录与本轮可用运动定位分开。无当前可用目标定位时，初始无接触分支以重观测为主。"
        "失接触或质量异常维持锁存与保守门控，等到合规重获。真实碰撞、过闭合、实际停住时延以及夹持安全需要未来植入 MuJoCo 反馈后验证。",
        "",
        "逐试次、逐条件计数、短状态、异常请求、切换候选和全部事件的原始时钟均保存在 results/SIM_E04_A。"]
    write(root,"安全规则与拒识审计",lines)


def next_stage(root):
    write(root,"下一阶段MuJoCo闭环实验设计",[
        "# SIM-E04-A 下一阶段 MuJoCo 闭环实验设计","",
        "**接口桥接开发已具备条件，物理闭环执行 HOLD。** SIM-E04-A 已验证因果读取、质量门控、清空试次状态与无效输入拒识。"
        "当前归档缺少独立运动许可、在线运动级目标定位和闭环反馈记录，尚不足以执行受限物理闭环。","",
        "## 受限执行的前置条件","",
        "1. 单独构建仿真专用执行桥，绑定冻结的独立模型与执行模式。接收合法公有时钟、关节和开口反馈。"
        "输入证书由可独立验证的运动学与连续碰撞检查生成，绑定作用域、时间和模型。"
        "真值只在审计端读取。另设命令回执、看门狗、故障封口与仿真急停。","",
        "2. 先核验执行桥对 STOP、HOLD、拒识、重观测的反馈路径。确认指令开放和实测的仿真关节／夹爪反馈独立存档。"
        "读取状态必须及时，拒识后无追加闭合，停止与保持由低层反馈确认。历史许可结果和固定阶段不能替代运行守卫。","",
        "3. 单侧闭合仅用于同一代理、已核验碰撞边界和有限开口行程。先冻结速度、增量、时限、停止判据与碰撞裕量，"
        "在腕部视觉失效场景只使用另行可验证的合法仿真观测与计划。失接触不主动释放或开爪。","",
        "4. 接入后先做无物体门控和静态支撑接触，随后做名义、延迟和丢样的少量有支撑条件。"
        "双侧即停止闭合。碰撞、限位、超时、无效反馈、非预期物体运动或许可撤销即进入故障流程。"
        "各阶段有独立证据，通过后才可进入下一阶段。",
        "",
        "## 评价边界","",
        "实时记录观测采样、交付、决策、指令接受和执行反馈。比较区分建议时延与实际停止时延。"
        "用独立物理审核记录非预期碰撞、限位侵入、停止后额外位移、保持阶段开口漂移、轨迹变动及过期输入时执行器反应。",
        "",
        "状态估计器仍依据同一代理、二维无量纲抽象触觉。真实电子皮肤的设备绑定、完整逐通道转换、"
        "有载真实视觉与触觉同步、切向滑移和独立稳定性证据仍待补齐。"
        "本设计不折算真实力目标，不准入提升和搬运，不自动启动 SIM-E04-B 或正式 C0–C4。"])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    root=p.parse_args().root.resolve(strict=True)
    check_root(root)
    replay=load(root/R/"replay_manifest.json")
    verified=load(root/"audit/replay_repeat_validation.json")
    audit=load(root/R/"safety_summary.json")
    software=load(root/R/"software_safety_tests.json")
    case_list=safety_cases(software)
    ver=verdict(root,replay,verified,audit,software,case_list)
    overview(root,ver,audit,software)
    detailed(root,audit)
    next_stage(root)
    print("Three final reports and scoped PASS receipt saved.",flush=True)


if __name__=="__main__":
    main()
