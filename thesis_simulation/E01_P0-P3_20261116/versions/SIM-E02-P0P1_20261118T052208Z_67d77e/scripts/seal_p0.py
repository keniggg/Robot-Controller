"""Finalize a P0-only SIM-E02 evidence package."""
import argparse
from collections import Counter
import json
from pathlib import Path

from p0_inputs import CAL, E01, REPO, TABLE_SHA, TRANSCRIPT, REFERENCES, read, save, sha, verify, repo_state


def md(path,text):
    with path.open("x",encoding="utf-8") as f:
        f.write(text.strip()+"\n")


def forces(root):
    out={}
    for trial in ("nominal_01","nominal_02"):
        path=E01/"datasets/SIM_E01/physics_truth"/trial/"steps.jsonl"
        with path.open() as f:
            rows=[json.loads(line) for line in f]
        sides={}
        for name in ("left","right"):
            values=[r[name+"_contact_force_gt"] for r in rows if r[name+"_contact_force_gt"]>0]
            sides[name]={"positive_steps":len(values),"min_N":min(values),"max_N":max(values),
                         "within_reference_node_span":sum(.5<=n<=20 for n in values)}
        out[trial]=dict(source_path=str(path),source_sha256=sha(path),dense_rows=len(rows),
            contact_truth=dict(Counter(r["contact_state_gt"] for r in rows)),sides=sides,
            combined_peak_N=max(r["left_contact_force_gt"]+r["right_contact_force_gt"] for r in rows))
    save(root/"results/SIM_E02/calibration/contact_force_reference_coverage.json",dict(
        status="descriptive_existing_MuJoCo_truth",trials=out,lowest_printed_reference_N=.5,
        measured_whole_surface_conditions_bound_to_gripper=False,combined_force_substitution_allowed=False))
    return out


def historical(root):
    old=REPO/".worktrees/protocol-v3-upgrade"
    names=["src/alicia_flexible_grasp_supervisor/config/tactile.yaml",
           "src/alicia_flexible_grasp_supervisor/gui/widgets/tactile_array_view.py",
           "src/alicia_flexible_grasp_supervisor/scripts/tactile_skin_node.py",
           "src/Electronic-Skin-ML/tactile_sdk/protocol/modbus_rtu.py",
           "src/Electronic-Skin-ML/tactile_sdk/api/pressure_api.py",
           "docs/operations/2026-11-05-tactile-calibration.md"]
    prev=E01/"results/SIM_E01/statistics/tactile_layout_provenance.json"
    sources={str(p):sha(p) for p in [*[old/n for n in names],prev] if p.is_file()}
    save(root/"results/SIM_E02/calibration/historical_evidence_only.json",dict(
        source_hashes=sources,left_address=2,right_address=1,channels_per_side=60,
        old_sdk_order="payload sequence 0..59; GUI label = SDK index plus 1",
        old_12x5="software index grid; physical interpretations conflict with later nonrectangular display diagrams",
        old_gui_ambiguity="59 and 60 differ by one row, no physical metric coordinates",
        historically_configured_hz=120,old_calibration_excerpt_measured_hz=19.93,
        legacy_50g_93p95mN="invalid_fixture",applied_as_current_calibration=False))
    return sources


def write_docs(root,inputs,contacts,sources):
    first=contacts["nominal_01"]
    left=first["sides"]["left"]["max_N"]
    right=first["sides"]["right"]["max_N"]
    tab="|样品|"+"|".join(h+" N" for h in REFERENCES)+"|\n|---|"+"|".join(["---:"]*10)+"|\n"
    tab+="\n".join("|"+sample+"|"+"|".join(seq)+"|" for sample,seq in TRANSCRIPT.items())
    provenance="\n".join(f"- {p}，SHA256 {d}" for p,d in sources.items())
    md(root/"reports/SIM-E02_电子皮肤最新标定解析报告.md",f"""
# SIM-E02 最新电子皮肤标定解析

**P0 BLOCKED。资料支持匿名样品整面测试的离散查表。当前设备和通道的标定转换仍不可用。**

## 输入实物证据

Ubuntu 的 Desktop 目录为空，在家目录根找到唯一同名候选 {CAL}。以该 PNG 作为用户所述标定结果分析。文件 19,769 字节，1345×225 RGB，mtime 为 2026-11-17 01:58:41.968094（UTC−08:00）。mtime 不证明测试日期。原件与 SSD 副本 SHA256 均为 {TABLE_SHA}。图像解码器、只读复制位置与复核见 inputs/tactile_calibration_original。

## 实际可读关系

图片题头「力校准压力点」，行组「整面测试」。N 标签出现在参考载荷列。两个样品行的响应值逐格照录，行值没有独立单位和具体被测量名称。表中没有设备原始信号。

{tab}

精确查表只接受「样品名 + 表中已有参考点」。20 个单元均复验，样品2在 16 N 对应 16.6。没有据此转换 N、mN、ADC 或压力。未列出的参考点和左右别名均被拒绝，任何采集、插值、外推和运行域仍缺设备标定依据。可由 CSV 对应像素框回看原图，0.5–20 N 是已列参考点的跨度，非连续测量量程。

## 新旧证据对照

|参数|历史证据|最新 PNG|最终采用|
|---|---|---|---|
|左右通道数|旧设备配置各60路、两块独立|无数量或侧别|unknown|
|地址及编号|旧配置左2右1。SDK 保持载荷包顺序，索引0–59。旧 GUI 显示点号为索引加1|仅样品名，无法绑定设备|unknown|
|空间、安装和法向|旧 12×5 是软件展开。两套非矩形 GUI 示意在59/60点相差一行。实际毫米坐标、左右方向、镜像和法向未独立验证|无坐标或安装资料|unknown|
|输入输出及单位|旧 SDK 按索引可扣零。历史 mN 口径中的 50 g／93.95 mN 已标记无效夹具|只有参考载荷 N，行值单位无|设备原始值、响应单位与 tactile_value_si 均 unknown|
|逐通道、逐侧和全局公式|本轮只保留旧源码证据|任务样品整体匿名，未提供系数或端到端公式|三种操作模型均 unavailable|
|滞回、饱和、坏点、漂移、零点噪声|当前未与旧会话绑定|无加载/卸载或序列和通道信息|unavailable|
|采样率和时间戳|120 Hz 是旧读数配置，19.93 Hz 是旧标定会话局部实测|无时间戳或读数配置|当前 configured_rate_hz 和 measured_rate_hz 均 unknown|

旧证据只列于历史比较文件。最新 tactile_channel_map.json 为空映射，没有为左右或任何物理坐标填入旧值。历史证据来源如下。

{provenance}

## 现有抓取力的覆盖范围

只读核对 SIM-E01 的 {inputs['sealed_files_verified']:,} 份封存文件。两次试次均有 10,247 条稠密物理记录和 317 帧。每次单侧峰值左 **{left:.6f} N**、右 **{right:.6f} N**。所保存的单侧正力均低于 PNG 的最低参考点 **0.5 N**。两侧相加的峰值 {first['combined_peak_N']:.6f} N 没有对应到单片整面标定载荷。继续接入需要零载和当前单侧低载段的参考记录，以及与实际受力面积有关的标定条件。
""")
    md(root/"reports/SIM-E02_P0_BLOCKED.md",f"""
# SIM-E02 P0 BLOCKED

|门槛|判定|证据|
|---|---|---|
|P0-A 最新同名证据找到并固化|PASS|PNG 在用户主目录，原图和 SSD 副本哈希一致|
|P0-B 数量|BLOCKED|整面载荷表无左右数量或装机样品绑定|
|P0-C 通道编号与左右|BLOCKED|无板号、侧别、地址、通道编号和有效点记录|
|P0-D 单位|BLOCKED|参考载荷明示 N，响应行未标单位|
|P0-E 转换关系|BLOCKED|只能复现 20 个表格节点。缺实测信号、转换关系及零载和低载覆盖|
|P0-F 不明项显式登记|PASS|标定模型、映射及时序按 unknown/unavailable 保存|
|P0-G 旧参数使用边界|PASS|旧参数仅单独列证|
|P0-H 保护历史|PASS|原图和历史锚点不变。SIM-E01 {inputs['sealed_files_verified']:,} 个封存文件匹配|

解除阻断需要三组资料。第一组是样品1/2与左右设备对应、每侧通道数量、设备编号、通道读出顺序和有效点表。第二组是实际读取量、响应量与各自单位，以及可复现的原始值到参考力或输出的表/公式。第三组是覆盖零载与实际小于 0.34 N 的单侧工作区低载记录。若要计算空间分布，另需物理点位与左右安装方向。

本轮完成原表归档、数字复现和旧真值只读分析。P1 虚拟触觉与 P2 输出均未启动。没有触觉阵列、热图或叠加视频。未启动 SIM-E03。
""")
    md(root/"reports/SIM-E02_电子皮肤标定虚拟触觉仿真阶段报告.md",f"""
# SIM-E02 电子皮肤标定与虚拟触觉阶段报告

**最终状态 SIM-E02 BLOCKED，停止于 P0。**

|验收问题|结果|
|---|---|
|Q1 最新标定接入|同名 PNG 证据固化，20 个样品整面参考点可查。设备级接入未通过|
|Q2 左右各60对应|最新 PNG 无定义。历史仅支持旧软件配置|
|Q3 空间布局|实际毫米位置、法向和安装方向 unknown|
|Q4 通道参数|未给出|
|Q5 单位|列参考载荷明确 N，行响应无独立单位|
|Q6 关系重现|20 个表格单元、源像素和哈希可复验。传感器转换 unavailable|
|Q7 虚拟触觉转换|未生成|
|Q8 三个接触状态|原 MuJoCo 真值两次均为无接触9,541、左侧55、双侧651步。触觉区分未验证|
|Q9 触觉与真值的对应|未验证，当前缺映射、单位、转换和工作域|
|Q10 主键追溯|原 SIM-E01 的 run_id、trial_id、frame_id、physics_step、timestamp_sim 逐帧回验|
|Q11 原 Robot-Controller 是否修改|NO，当前仓库和活动历史工作树状态前后一致|
|Q12 SIM-E01-01 是否修改|NO，{inputs['sealed_files_verified']:,} 份封存文件复核通过|

**已验证**　原图、查表、原冻结工程的模型/控制配置、RGB-D 和接触真值。  
**simulation-derived**　报告中的法向力和接触状态来自既有 MuJoCo 输出。未重新推进物理。  
**assumption**　既有碰撞代理的厚度、质量和摩擦。  
**unavailable**　当前传感器通道级转换、时序和实物验证。  
**unknown**　滑移及真实安装相关参数。

复现单元格，可从本版本 logs 目录运行 python3 -B ../scripts/lookup_tactile_table.py --root .. --sample 样品2 --reference-load-N 16。加 --self-test 检查全部节点和无依据查询的拒绝。详细来源和最小补件见本版本的标定解析报告及 P0 BLOCKED 记录。

本次没有连接真实机械臂、夹爪或电子皮肤，也没有启动 SIM-E03。
""")


def finish(root):
    verify(root)
    assert sha(CAL)==sha(root/"inputs/tactile_calibration_original/电子皮肤标定数据.png")==TABLE_SHA
    anchors=read(root/"source_snapshot/protected_anchors.json")
    now=repo_state()
    assert now==anchors["current_repositories"]
    assert all(sha(path)==info["sha256"] for path,info in anchors["files"].items())
    inputs=read(root/"results/SIM_E02/e01_baseline_readback.json")
    assert inputs["mj_step_calls"]==0 and inputs["status"]=="verified_readonly"
    tests=read(root/"results/SIM_E02/calibration/exact_lookup_validation.json")
    assert tests["passed"] and tests["exact_reference_cells_passed"]==20
    contacts=forces(root)
    sources=historical(root)
    gate=dict(status="BLOCKED",stop_stage="P0", P1_started=False,P2_started=False,SIM_E03_started=False,
         virtual_tactile_generated=False,
         checks=dict(P0_A="PASS",P0_B="BLOCKED",P0_C="BLOCKED",P0_D="BLOCKED",
                     P0_E="BLOCKED",P0_F="PASS",P0_G="PASS",P0_H="PASS"),
         protected_anchors=anchors["count"],source_files_checked=inputs["sealed_files_verified"],calibration_sha256=TABLE_SHA)
    save(root/"results/SIM_E02/p0_acceptance.json",gate)
    write_docs(root,inputs,contacts,sources)
    files={str(p.relative_to(root)):sha(p) for p in sorted(root.rglob("*")) if p.is_file()}
    entry=root/"sim_e02_experiment_manifest.json"
    baseline=inputs["model_and_control"]
    save(entry,dict(experiment_id="SIM-E02",version_id=root.name,status="BLOCKED_P0",
         source_snapshot="source_snapshot/protected_anchors.json",source_commit={k:val[0].strip() for k,val in now.items()},
         calibration_source=str(CAL),calibration_sha256=TABLE_SHA,calibration_version="SHA256 identity; supplier version unavailable",
         calibration_source_manifest="inputs/tactile_calibration_original/calibration_source_manifest.json",
         object_id="CARTON_REAL_001",trial_id=None,source_trial_ids=list(contacts),
         camera_config=inputs["camera_xml_attributes"],
         robot_config=dict(source_model=str(E01/baseline["model_path"]),model_sha256=baseline["model_sha256"]),
         gripper_config=dict(source_model=str(E01/baseline["model_path"]),changed=False),
         physics_dt=baseline["dt_s"],sampling_config=dict(frozen_sim_camera_nominal_hz=baseline["nominal_camera_fps"],
                    tactile_configured_hz=None,tactile_measured_hz=None),
         random_seed=None,predecessor_random_seed=baseline["random_seed"],
         data_paths=dict(parsed_calibration="results/SIM_E02/calibration",verified_e01=str(E01),virtual_tactile=None),
         figure_paths=[],video_paths=[],hardware_connected=False,actual_new_mj_step_calls=0,files=files))
    files[entry.name]=sha(entry)
    with (root/"SHA256SUMS").open("x",encoding="utf-8") as f:
        for name,digest in sorted(files.items()):
            f.write(f"{digest}  {name}\n")
    print(json.dumps(gate,ensure_ascii=False))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",type=Path,required=True)
    finish(p.parse_args().root.resolve(strict=True))
