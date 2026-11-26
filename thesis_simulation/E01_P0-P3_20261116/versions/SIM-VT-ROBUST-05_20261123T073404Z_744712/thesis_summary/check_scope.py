"""Check research calculation entry points and validate internal artifact references."""
import ast,csv,hashlib,json,re
from pathlib import Path
root=Path(__file__).resolve().parents[1]
files=['safety_supervisor/supervisor.py','safety_supervisor/replay.py','stop_response/worktop_geometry.py','path_clearance/native_readback.py','path_clearance/historical_margin.py','path_clearance/verify_margin.py']
bad={'mj_step','mj_step1','mj_step2','mj_RungeKutta','mj_Euler','mj_implicit','mj_forwardSkip','send_goal','publish_joint_command'}
out=[]
for name in files:
    p=root/name;t=ast.parse(p.read_bytes())
    calls=sorted({n.func.attr for n in ast.walk(t) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)})
    assert not bad.intersection(calls),(name,calls)
    imports=sorted({a.name for n in ast.walk(t) if isinstance(n,ast.Import) for a in n.names}|{n.module for n in ast.walk(t) if isinstance(n,ast.ImportFrom) and n.module})
    if name=='safety_supervisor/supervisor.py':assert set(imports)=={'dataclasses','math','numbers'}
    out.append(dict(file=name,source_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),checked_calls_absent=sorted(bad),imports=imports,
        mujoco_calls=[s for s in calls if s.startswith('mj_')],scope='static check of named entry points; combined with isolated native execution receipts'))
report_links=[]
for p in sorted((root/'reports').glob('*.md')):
    for u in re.findall(r'\]\(([^)]+)\)',p.read_text(encoding='utf-8')):
        if '://' in u:continue
        assert (p.parent/u).exists(),(p.name,u)
        report_links.append([p.name,u])
outdir=root/'results';outdir.mkdir(exist_ok=True)
(outdir/'运行边界与报告链接核验.json').write_text(json.dumps({'entries':out,'links_checked':report_links},indent=2,ensure_ascii=False),encoding='utf-8')
print(len(out),'entry points;',len(report_links),'links')
