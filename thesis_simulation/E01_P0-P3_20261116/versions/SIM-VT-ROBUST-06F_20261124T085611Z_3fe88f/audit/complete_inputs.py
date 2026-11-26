"""Preserve exact backend and supporting source files explicitly used by 06F."""
import shutil
from common import *
from pathlib import Path
def checked(root,rel):
    inventory={r.split('  ',1)[1].lstrip('./'):r.split('  ',1)[0] for r in (root/'SHA256SUMS').read_text().splitlines()}
    p=root/rel;assert digest(p)==inventory[rel]
    return p
prep=VERS/'SIM-VT-ROBUST-06-PREP_20261124T033231Z_7b6315'
explicit={prep:['geometry/fcl_bench_static','geometry/fcl_static.cpp','geometry/pair_roster.csv','models/stop_bench/scene_contract.json','source/stop_owner.py','source/stop_owner_adapter.py'],PARENTS['D']:['admission/equality_submap_certificate.json','nonlinear_invariance/quiet_parameters.npz','nonlinear_invariance/schur_certificates.json'],PARENTS['C']:['geometry_binding/common.py','geometry_binding/domain_config.json','geometry_binding/pair_interval_separators.csv','geometry_binding/prove_domain.py']}
r=[]
for base,names in explicit.items():
    for name in names:
        p=checked(base,name);rel=p.relative_to(VERS);target=ROOT/'audit/originals'/rel
        already=target.exists()
        if not already:
            target.parent.mkdir(parents=True,exist_ok=True)
            with target.open('xb') as g,p.open('rb') as f:shutil.copyfileobj(f,g)
        h=digest(target);assert h==digest(p)
        r.append(dict(original=str(rel),copy=target.relative_to(ROOT).as_posix(),sha256=h,bytes=target.stat().st_size,already_in_original_index=already))
table('audit/supplementary_runtime_inputs.csv',r)
