"""Bind inherited evidence before the equilibrium and proof design."""
import os, shutil, subprocess
from io06c import *
b=VERS/NAMES["06B"]
assert all(sha(b/name)==h for name,h in index("06B").items())
sources={
    "06B": ["experiment_manifest.json","initial_state_identity/readback/receipt.json",
        "interval_transition/first_boundary.json","interval_transition/interval_coverage.json","stop_reachable_sets/combined_certificate.json",
        "admission/decision.json","settling_bounds/static_equilibrium.json","settling_bounds/settling_times.json","local_geometry_binding/binding.json",
        "soft_constraint_energy/whole_domain_storage.json","discrete_energy_defect/route_A_final.json","tests/result.json","thesis_summary/context.json"],
    "06A":["bench_trajectory/bench_path.npz","admission/first_integration.json","local_safe_domain/local_safe_domain.json",
           "local_safe_domain/local_safe_domain_certificate.json","tests/current_local_cases/summary.json","tests/legacy_replay/result.json",
           "tests/hold_protocol.json","tests/step0_capability.json","controller_integration/native_port.py","controller_integration/boundary.py"],
    "PREP":["models/stop_bench/model.xml","models/stop_bench/scene_contract.json","source/stop_owner.py","source/stop_owner_adapter.py",
            "geometry/pair_roster.csv","geometry/joint_limits.csv"],
    "05":["raw_index/history_summary.json"],"04A":["results/decision.json"]}
rows=[]
for key,names in sources.items():
    for name in names:
        p=verified(key,name)
        rows.append(dict(version=NAMES[key],file=name,path=str(p),sha256=sha(p),parent_manifest_sha256=sha(p.parents[len(Path(name).parts)-1]/"SHA256SUMS")))
csv_write("audit/frozen_sources.csv",rows)
box=get(verified("06A","local_safe_domain/local_safe_domain.json"))
assert box["half_width_design"][:6]==[.015,.018,.020,.015,.016,.016]
parent_state=get(verified("06B","initial_state_identity/readback/receipt.json"))
assert parent_state["local_108_matched"]==108 and parent_state["historical_146_matched"]==146
prior=get(verified("06B","interval_transition/interval_coverage.json"))
assert prior["native_covered_edges"]==1 and prior["full_native_stop_covered_prefix_count"]==0
attach=Path("/home/zhuyupei/.codex/attachments/f89d20f2-ab2f-4365-94e9-430af9946b71/已粘贴的文本.txt")
shutil.copyfile(attach,ROOT/"audit/任务原文.txt")
disk=shutil.disk_usage(ROOT)
dump("audit/opening.json",dict(version=ROOT.name,storage=subprocess.check_output(["findmnt","-n","-T",str(ROOT),"-o","TARGET,SOURCE,FSTYPE"]).decode().strip(),
    available_bytes=disk.free,cpu_affinity=len(os.sched_getaffinity(0)),load_average=os.getloadavg(),
    parent_06b_files_verified=len(index("06B")),parents={k:sha(VERS/NAMES[k]/"SHA256SUMS") for k in sources},attachment_sha256=sha(attach),
    geometry_half_widths_rad_m=box["half_width_design"],parent_prefixes=247,parent_timing_branches=493,baseline_full_prefix_certificates=0,
    external_motion_permission=False))
print("06B",len(index("06B")),"all files verified;",len(rows),"named parent inputs")
