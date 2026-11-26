"""Derive each numerical source and its provenance from the packaged technical evidence."""
import csv
import hashlib
import json
import re
import subprocess
from pathlib import Path
from collections import Counter
ROOT=Path(__file__).resolve().parents[1]
def filehash(path): return hashlib.sha256((ROOT/path).read_bytes()).hexdigest()
def j(path): return json.loads((ROOT/path).read_bytes())
def rows(path):
    with (ROOT/path).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def wr(path,obj): (ROOT/path).write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def source(name, paths, **plot):
    plot['input_file_sha256']={p:filehash(p) for p in paths}
    wr('figures/numerical_sources/'+name+'.json',plot)
def main():
    s='mjb_recovery/resumed/scan_receipt.json'; p='mjb_provenance/evidence.json'; f='mjb_recovery/final_receipt.json'
    c=j(s)['counters']
    source('01_mjb_provenance',[s,p,f],kind='matrix',title='Tracing the frozen binary model',subtitle='Separate records of a digest from a recoverable file with that digest.',
      columns=['Evidence','Verified count'],labels=['06A in-memory serialization','06A result files','Loose regular files screened','Distinct ZIP / NPZ containers','ZIP central-directory entries','Exact binary matches'],
      cell_text=[['Hash returned','1 code path'],['SHA-256 recorded',str(j(p)['sha_only_records'])],['SSD inventory',f"{c['loose_files']:,}"],['Container SHA-256 deduplication',f"{c['unique_ZIP']:,}"],['Includes nested containers',f"{c['zip_members']:,}"],['Required historical bytes','0']],
      values=[[2,2],[2,2],[3,3],[3,3],[3,3],[1,1]],footnote='Search coverage is limited to the archived locations in the final receipt. Container members and loose files are different denominators.')
    ds='runtime_dependencies/dependency_matrix.csv'; di='final_elf_preflight/file_identity.json'
    deps=rows(ds); elf=j(di)['final_elf']
    values=[];cell=[];labels=[]
    for i in deps:
        path=i['path'];labels.append(Path(path).name)
        observed=[str(i[k]).lower()=='true' for k in ('zero_preinit_maps','one_preinit_maps')]
        values.append([3 if i['sha256']==i['current_sha256'] else 1]+[3 if n else 0 for n in observed]+[0])
        cell.append(['match']+['mapped' if n else '—' for n in observed]+['—'])
    source('02_elf_dependencies',[ds,di,'runtime_dependencies/summary.json'],kind='matrix',title='Two candidate ELFs and their dependency closure',subtitle='Loader mappings are distinct from the operational worker. Python sources have no ELF mappings.',
      columns=['Pinned file','Zero loader','One loader','Final worker'],labels=labels,cell_text=cell,values=values,height=8.7,
      direct_elf_needs={k:v['direct_dynamic_needs'] for k,v in elf.items()},footnote='Direct DT_NEEDED links for each ELF are listed in the numerical source. A dash means no observation in that column.')
    hist='inputs/06H/atomic_preflight/qualification_receipt.json'; current='mjb_zero_step_load/receipt.json'; zero='admission/decision.json'
    h=j(hist);z=j(zero)
    source('03_integration_scope',[hist,current,zero],kind='matrix',title='Integration counts and their scope',subtitle='The historical compiler validation, the primary simulation, and an unstarted native test have distinct denominators.',
      labels=['06H / whole process','06H / formal primary state','06I / this round','06I / MJB load experiment'],columns=['Result','Scope'],
      cell_text=[['≥ '+str(h['total_real_mj_step_calls_lower_bound']),'Exact total unknown'],[str(h['primary_state_mj_step_calls']),'Formal trials: 0'],[str(z['actual_this_round']['mj_step_calls']),'No model execution'],['Not run','No entry-counter trace']],
      values=[[2,2],[3,3],[3,3],[0,0]],footnote='No model was loaded in 06I. A zero work count does not measure the internal behavior of mj_loadModel.')
    src='final_elf_preflight/frozen_slots.csv';slots=rows(src);comp=Counter(r['component'] for r in slots)
    source('04_state108',[src,'final_elf_preflight/receipt.json'],kind='matrix',title='108-slot input and final readback coverage',subtitle='Signed source bytes are available for every slot. Neither final ELF restored a primary MjData.',
      columns=['Input slots','Zero readbacks','One readbacks'],labels=list(comp),cell_text=[[str(v),'—','—'] for v in comp.values()],values=[[3,0,0] for _ in comp],
      footnote='Reference row 0 contains six arm commands in rad and two finger commands in m. No final-worker observation is imputed.')
    src='same_state_fcl/pair_reference.csv';pairs=rows(src);v=[float(r['signed_reference_m']) for r in pairs];worst=pairs[v.index(min(v))]
    source('05_fcl85',[src,'same_state_fcl/receipt.json'],kind='distances',title='Frozen distances for the 85-pair FCL roster',subtitle='Reference input only. Current final-MJB queries: 0 of 85 for each candidate.',
      left=.14,distance_m=v,pair_names=[[r['body_a'],r['body_b']] for r in pairs],minimum_pair=worst['body_a']+' / '+worst['body_b'],
      footnote='A missing final measurement is left empty. The positive values in this figure confer no current collision clearance.')
    src='inputs/06H/final_deadline/FINAL_DEADLINE_GATE.json'; gate=j(src);times=gate['times_ns'];ev=sorted(times,key=lambda k:times[k]);base=times['prepared_ns']
    source('06_handshake',[src,'final_deadline/timing.json','parent_child_handshake/events.csv'],kind='timeline',title='Archived parent–child handshake timing',
      subtitle='06H software substitute, single run. Its response budget was 350 ms.',events=[x.replace('_ns','').replace('_',' ') for x in ev],
      elapsed_ms=[(times[k]-base)/1e6 for k in ev],raw_mono_ns=times,
      footnote='FINAL1, GRANT1 and durable reservation are documented separately. This trace gives no worst-case native scheduling bound.')
    src='off_guest_witness/deployment_status.json';w=j(src)
    source('07_trust_chain',[src,'trust_anchor/qualification_receipt.json','audit/input_identity.json'],kind='matrix',title='Release evidence and production trust roles',
      subtitle='Role enrollment, a deployed witness and a trial-bound authorization are separate requirements.',
      labels=['Release signature','Local qualification fixtures','Independent issuer','Off-guest witness','Production ticket'],columns=['Result','Scope'],
      cell_text=[['verified','76 signed members'],[f"{w['local_fixture_cases_meeting_expected_outcome']} / {w['local_fixture_cases']}",'software only'],['UNBOUND','no independent enrollment'],['not deployed','configured path absent'],['0 issued / used','effective steps: 0']],
      values=[[3,3],[3,2],[1,1],[1,1],[0,0]],footnote='Local fixture receipts do not protect a real host against a VM rollback after grant.')
    src='admission/matrix.csv';gates=rows(src);mapping={'PASS':3,'PARTIAL':2,'BLOCKED':1,'NOT_RUN':0}
    source('08_admission',[src,'admission/decision.json'],kind='matrix',title='First 2 ms admission review',subtitle='Final disposition: BLOCKED. Each row has a separate evidence scope in the technical matrix.',
      labels=[r['gate'] for r in gates],columns=['Technical status'],cell_text=[[r['status']] for r in gates],values=[[mapping[r['status']]] for r in gates],
      height=8,left=.43,footnote='PARTIAL designates narrower evidence. No production authorization was consumed.')
def manifest():
    rec=[]
    for p in sorted((ROOT/'figures/numerical_sources').glob('*.json')):
        name=p.stem;base=str(p.relative_to(ROOT))
        paths=[base,'figures/thesis_png/'+name+'.png','figures/thesis_pdf/'+name+'.pdf','figures/plot.py','figures/make_sources.py']
        rec.append({'name':name,'data':base,'artifacts':{s:filehash(s) for s in paths}})
    assert len(rec)==8
    wr('figures/manifest.json',dict(figures=rec,plot_scope='Offline archive figures; no simulated camera rendering.'))
if __name__=='__main__':
    import sys
    if sys.argv[1:]==['--manifest']: manifest()
    else: main()
