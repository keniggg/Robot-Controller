"""Compute historical denominators from sealed acceptance and exposure-level summary files."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"audit"))
from io06c import ROOT,NAMES,verified,get,sha,dump,csv_write,records
rows=[]
def claim(chapter,kind,k,name,field,value,scope):
    p=verified(k,name)
    rows.append(dict(chapter=chapter,evidence_type=kind,version=NAMES[k],archived_file=str(p),
                     field=field,value=value,scope=scope,sha256=sha(p)))
diag="results/diagnostic_readback.json";d=get(verified("DIAG",diag))
claim(2,"冻结检测器离线诊断","DIAG",diag,"low_confidence_frames / exposure_forwards",
      f'{d["low_confidence_frames"]}/{d["exposure_forwards"]}',"一条物理来源，评测预选帧。")
region="results/acceptance.json";reg=get(verified("REGION",region))["primary_M3"]["V1"]
claim(2,"因果回放算法对照","REGION",region,"primary_M3.V1.base_good_retained/base_bad_fixed",
      f'{reg["base_good_retained"]} / {reg["base_bad_fixed"]}',"1013 个相关曝光；已有开发帧。")
claim(2,"离线接触掩码评价","REGION",region,"primary_M3.V1.contact.good/n/mean_iou",
      f'{reg["contact"]["good"]}/{reg["contact"]["n"]}, {reg["contact"]["mean_iou"]:.6f}',"13 个接触曝光，同一源组。")
coobs=[]
parent_rows=records(verified("06B","thesis_summary/历史接触共观测.csv"))
for k,ref in zip(["ONLINE","INDEP","REAPPEAR"],parent_rows):
    p="results/coobs/coobservation_summary.json";data=get(verified(k,p));q=data["per_method"]["V1"]["M3"]["qualified_coobs"]
    assert sha(verified(k,p))==ref["coobs_sha"] and sha(verified(k,"results/acceptance.json"))==ref["acceptance_sha"]
    item=dict(version=k,source_group=ref["source_group"],formal_exposures=data["formal_exposures"],
          contact_exposures=data["contact_sampled_exposures"],usable_contact=q["unique_contact_sampled_exposures"],
          paired_tactile=q["unique_tactile_samples"],longest_sim_s=q["longest_continuous_s"],file_sha256=sha(verified(k,p)))
    assert item["usable_contact"]==int(ref["qualified_contact_exposures"])
    coobs.append(item)
    claim(3,"封存在线仿真物理试次",k,p,"per_method.V1.M3.qualified_coobs",f'{item["usable_contact"]}/{item["contact_exposures"]}, {item["longest_sim_s"]:.3f} s',ref["source_group"])
re="results/reappearance/summary.json";x=get(verified("REAPPEAR",re))
claim(3,"同一试次的重显事件","REAPPEAR",re,"full_out_wrong_available_exposures/full_out_exposures",
      f'{x["full_out_wrong_available_exposures"]}/{x["full_out_exposures"]}',"一个连续完全出画事件。")
claim(3,"重新入画、合法检测及首次合格恢复","REAPPEAR",re,"first_reentry/first_new_anchor_after_reentry/first_qualified_m3_after_first_new_anchor",
      "/".join(str(x[key]["frame_id"]) for key in ("first_reentry","first_new_anchor_after_reentry","first_qualified_m3_after_first_new_anchor")),"同一源组三个不同事件。")
r=get(verified("02","results/decision.json"))
claim(4,"连续几何证明","02","results/decision.json","methods.B.whole_box_lower_m",r["methods"]["B"]["whole_box_lower_m"],"方法B原路径、六轴误差盒、固定名义双指。")
s=get(verified("04A","results/decision.json"));claim(4,"零运动原生核验","04A","results/decision.json","zero_motion_result",s["zero_motion_result"],str(s["dynamic_motion_admission"]))
s=get(verified("05","raw_index/history_summary.json"));claim(4,"历史误差回查","05","raw_index/history_summary.json","records/source_lineages/archived_integrated_rows",
    f'{s["records"]}/{s["source_lineages"]}/{s["archived_integrated_rows"]}',"按谱系计数，历史积分。")
s=get(verified("06B","local_geometry_binding/binding.json"));claim(4,"台架静态连续几何证明","06B","local_geometry_binding/binding.json","lower_m",s["lower_m"],"85对，旧台架域，新参考另行计算。")
s=get(verified("06B","tests/result.json"));claim(4,"STOP/HOLD软件证据","06B","tests/result.json","passed/parent_unique_cases/parent_supplementary_protocols",
      f'{s["passed"]}/{s["parent_unique_cases"]}/{s["parent_supplementary_protocols"]}',"新增软件检查、06A继承用例、两项协议分列。")
s=get(verified("06B","stop_reachable_sets/combined_certificate.json"));claim(4,"旧初态离散证据","06B","stop_reachable_sets/combined_certificate.json","native_common_edges/complete_prefixes",
      f'{s["native_common_edges"]}/{s["complete_prefixes"]}',"起点至首个边界；完整停稳前缀数为零。")
csv_write("thesis_summary/历史来源与论点.csv",rows);csv_write("thesis_summary/联合观测分母.csv",coobs)
print("Historical evidence",len(rows),"traced; qualifying exposures:",[x["usable_contact"] for x in coobs])
