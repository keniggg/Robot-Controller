"""Compare immutable upstream C sources with installed headers, archived ABI hashes and native symbols; no simulation import."""
import csv,hashlib,json,subprocess,xml.etree.ElementTree as ET
from pathlib import Path
D=Path(__file__).resolve().parent;root=D.parent;versions=root.parent
r3=versions/'SIM-VT-ROBUST-03_20261123T054621Z_30d457'
obs=versions/'SIM-VT-OBSPOSE-03_20261122T093211Z_dc1228'
rep=versions/'SIM-VT-M3-REAPPEAR-01_20261122T055733Z_d27877'
up=D/'upstream_3.2.3'
def h(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def rd(p):return json.loads(p.read_text())
def save(p,obj):
    with p.open('x',encoding='utf-8') as f: json.dump(obj,f,indent=2,ensure_ascii=False);f.write('\n')
def sealed(v,n):
    p=v/n; reg={i.split('  ',1)[1]:i[:64] for i in (v/'SHA256SUMS').read_text().splitlines() if '  ' in i}
    if h(p)!=reg[n]: raise ValueError(str(p))
    return p
rec=rd(sealed(r3,'audit/zero_motion.json')); orig=rd(D/'upstream_origin.json')
hashes=[]
for s in orig['files']:
    p=up/s['relative_path'];data=p.read_bytes()
    assert h(p)==s['sha256'] and hashlib.sha1(b'blob '+str(len(data)).encode()+b'\0'+data).hexdigest()==s['git_blob_sha1']
for path,old in rec['abi_sources'].items():
    p=Path(path); assert h(p)==old
    hashes.append(dict(path=path,hash=old,type='ROBUST03 local ABI or source'))
lib=next(Path(i['path']) for i in hashes if i['path'].endswith('libmujoco.so.3.2.3'))
for k in ('mjmodel.h','mjdata.h','mujoco.h'):
    p=lib.parent/'include/mujoco'/k;q=up/'include/mujoco'/k
    assert p.read_bytes()==q.read_bytes()
    hashes.append(dict(path=str(p),hash=h(p),type='installed header byte-identical to official tag '+k))
symbols=subprocess.check_output(['nm','-D','--defined-only',str(lib)],text=True).splitlines()
retained={l.split()[-1]:l for l in symbols if l.split()[-1] in ('mj_stateSize','mj_getState','mj_setState','mj_forward','mj_forwardSkip','mj_fwdActuation','mj_fwdConstraint','mj_step','mj_implicit','mjcb_control')}
assert len(retained)==10
dis=subprocess.check_output(['objdump','-d','--disassemble=mj_setState',str(lib)],text=True)
assert '<mj_setState>:' in dis
(D/'installed_mj_setState.asm').write_text(dis)
worker=sealed(obs,'source_snapshot/obspose_worker.py')
probe=sealed(r3,'source_snapshot/restore_readonly.py')
model=sealed(rep,'models/frozen_scene/model.xml')
for p in (worker,probe,model):hashes.append(dict(path=str(p),hash=h(p),type='local worker/probe/model'))
xml=ET.parse(model).getroot()
servos=[dict(element=n.tag,**n.attrib) for n in xml.find('actuator')]
assert len(servos)==8 and all(x['element']=='position' and 'timeconst' not in x for x in servos)
assert xml.find('option').get('integrator')=='implicitfast'
# Record the actual line numbers of the downloaded commit and of local frozen sources.
entries=[]
def mark(p,symbol,anchor,explanation):
    lines=p.read_text().splitlines();match=[i+1 for i,l in enumerate(lines) if anchor in l];assert match,(p,anchor)
    entries.append(dict(symbol=symbol,line=match[0],file=str(p.relative_to(root)) if root in p.parents else str(p),
      sha256=h(p),meaning=explanation))
head=up/'include/mujoco/mjdata.h';sup=up/'src/engine/engine_support.c';fw=up/'src/engine/engine_forward.c'
marks=[
(head,'mjtState / mjSTATE_CTRL','mjSTATE_CTRL          =','控制位为32。'),
(head,'mjSTATE_INTEGRATION','mjSTATE_INTEGRATION   =','组合了 FULLPHYSICS、USER 和 WARMSTART。'),
(head,'mjData.ctrl','mjtNum* ctrl;','nu个用户控制值，与act及actuator_force分处不同字段。'),
(sup,'mj_stateElemSize','case mjSTATE_CTRL:          return m->nu;','每个执行器占一个序列槽。'),
(sup,'mj_stateElemPtr','case mjSTATE_CTRL:          return d->ctrl;','指针确实指向 d->ctrl。'),
(sup,'mj_stateSize','int mj_stateSize(','按位从低至高累加长度。'),
(sup,'mj_getState','void mj_getState(','读出选定字段，一字节 eq_active 转为 mjtNum。'),
(sup,'mj_setState','void mj_setState(','写回选定字段；不调控制回调、执行器或积分器。'),
(sup,'mj_setState copy','mju_copy(ptr, state + adr, size);','常规字段从扁平数组复制到相应 mjData 指针。'),
(up/'src/engine/engine_io.c','mj_makeData','mjData* mj_makeData(','创建实例并调用 reset；新实例初始化与载入历史参考分别计数。'),
(up/'src/engine/engine_io.c','_resetData','mju_zero(d->ctrl, m->nu);','原生分配后八槽默认零。'),
(up/'src/xml/xml_native_reader.cc','mjXReader::OneActuator','else if (type=="position" || type=="intvelocity")','position 解析 kp、kv 和 affine bias。'),
(fw,'mj_fwdActuation','mju_copy(ctrl, d->ctrl, nu);','读到局部缓冲，合法范围检查和限幅。'),
(fw,'actuator force','force[i] = gain * ctrl[i];','无激活动力学时直接使用 ctrl，再加偏置和限幅。'),
(fw,'mj_fwdPosition','void mj_fwdPosition(','根据位置计算几何接触和约束。'),
(fw,'mj_fwdConstraint','mju_copy(d->qacc_warmstart, d->qacc, nv);','约束求解会刷新 warmstart；接触反力也可随控制输入而变。'),
(up/'src/engine/engine_callback.c','default control callback','mjfGeneric mjcb_control  = 0;','库的默认控制回调为空，实际前向之前仍需核对。'),
(fw,'mj_forwardSkip','if (mjcb_control && !mjDISABLED(mjDSBL_ACTUATION))','注册且启用时调用控制回调，随后计算执行器、加速度与约束。'),
(fw,'mj_forward','void mj_forward(const','调用 forwardSkip，不进入积分器。'),
(fw,'mj_step','void mj_step(const','先前向后分派积分器，本模型为 implicitfast。'),
(fw,'mj_advance','d->time += m->opt.timestep;','积分推进位置、速度与仿真时间。'),
(worker,'OBSPOSE03 full import','mj.mj_setState(model, data, source_vector, spec)','原 worker 先整包恢复并逐位比对。'),
(worker,'OBSPOSE03 forward','mj.mj_forward(model, data)','历史诊断 forward。'),
(worker,'OBSPOSE03 restore warmstart','mj.mj_setState(model,data,warmstart,warmstart_spec)','只重施原 warmstart 后复查。'),
(probe,'ROBUST03 masked restore','mj.mj_setState(model,data,partial,safe_spec)','历史8159选择性恢复，跳过CTRL。')]
for args in marks:mark(*args)
with (D/'source_evidence.csv').open('x',newline='',encoding='utf-8-sig') as f:
    w=csv.DictWriter(f,fieldnames=entries[0]);w.writeheader();w.writerows(entries)
save(D/'api_receipt.json',dict(version='3.2.3',upstream_commit=orig['commit'],upstream_files=len(orig['files']),
       local_evidence=hashes,matching_release_headers=3,installed_symbols=retained,servos=servos,integrator='implicitfast',
       simulation_library_loaded_by_this_audit=False,scope='source-tag, matching installed ABI headers, library digest and exported symbols; no bit-reproducible build claim'))
