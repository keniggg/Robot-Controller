"""Include source-matched files as review material, not as an executable controller."""
import shutil
from io06c import *

rows=[]
def copy(key,name,out):
    p=verified(key,name);dest=ROOT/out
    dest.parent.mkdir(parents=True,exist_ok=True)
    with dest.open("xb") as f, p.open("rb") as stream:
        shutil.copyfileobj(stream,f)
    assert sha(dest)==sha(p)
    rows.append(dict(origin=str(p),relative=out,sha256=sha(p),source_version=NAMES[key]))
for name in index("06B"):
    if name.startswith(("audit/frozen_inputs/", "native_discrete_model/upstream_3.2.3/")):
        rel=name.removeprefix("audit/frozen_inputs/") if hasattr(str,"removeprefix") else (name[19:] if name.startswith("audit/frozen_inputs/") else name)
        copy("06B",name,"audit/portable_inputs/"+rel)
for name in ("native_discrete_model/upstream_identity.json","initial_state_identity/readback/full_states.npz",
             "initial_state_identity/readback/receipt.json","interval_transition/first_boundary.json","interval_transition/first_boundary.py",
             "soft_constraint_energy/whole_domain_storage.json","soft_constraint_energy/bound_storage.py",
             "settling_bounds/static_equilibrium.json","stop_reachable_sets/combined_certificate.json","tests/result.json"):
    copy("06B",name,"audit/portable_inputs/06B/"+name)
copy("06B","audit/verify_package.py","audit/verify_package.py")
csv_write("audit/可移交的冻结输入.csv",rows)
print(len(rows),"verified inputs copied")
