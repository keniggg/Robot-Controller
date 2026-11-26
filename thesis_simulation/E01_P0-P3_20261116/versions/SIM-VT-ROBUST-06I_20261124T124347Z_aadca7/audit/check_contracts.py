"""Derive frozen prefix counts and compare the host scalar contract without loading the simulator."""
import csv,hashlib,json,os,platform,shutil,subprocess
from pathlib import Path
from freeze_06h import ROOT,V,H,sha,table,read,put,require
F=V/'SIM-VT-ROBUST-06F_20261124T085611Z_3fe88f'
G=V/'SIM-VT-ROBUST-06G_20261124T103641Z_0bd430'
def main():
    r=ROOT/'inputs/proof';r.mkdir(exist_ok=True)
    fi=table((F/'SHA256SUMS').read_bytes());gi=table((G/'SHA256SUMS').read_bytes())
    require(sha(F/'SHA256SUMS')==read(H/'audit/input_identity.json')['parent_archives']['F_SHA256SUMS']['sha256'],'F seal')
    require(sha(G/'SHA256SUMS')==read(H/'audit/input_identity.json')['parent_archives']['G_SHA256SUMS']['sha256'],'G seal')
    opts=read(H/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json');fp=opts['cpu_fp'];pr=opts['terminal_proof']
    counts={};orig={}
    for name in ['247_prefix.csv','493_timing.csv','986_inflight.csv']:
        rel='prefix_rebinding/'+name;p=F/rel
        require(sha(p)==fi[rel],rel);shutil.copyfile(p,r/name)
        with p.open(encoding='utf-8-sig') as f:rows=list(csv.DictReader(f))
        ids=[a.get('id',(a.get('prefix'),a.get('branch'),a.get('offset'))) for a in rows]
        require(len(ids)==len(set(ids)) and len(ids)==int(name.split('_')[0]),name)
        require(all(a['terminal_proof_sha256']==pr['proof_sha256'] and a['path_sha256']==opts['identities']['bench_path_hash'] and a['finite_and_same_fiber_invariance']=='True' and a['radius_denominator']=='32' for a in rows),'contract '+name)
        counts[name]=len(rows);orig[name]=dict(path=str(p),sha256=fi[rel])
    b=read(H/'inputs/full_inclusion.json')
    entry=next(a for a in b['radii'] if a['radius_den']==32)
    require(pr['proof_sha256']==sha(H/'inputs/full_inclusion.json') and pr['leaves']==entry['C_leaves']==32 and entry['C_unresolved']==0 and entry['B_P_norm_upper']==pr['successor_upper']<1/32,'32-leaf bound')
    src=G/'audit/probe_fp.c';exe=G/'audit/probe_fp'
    require(gi['audit/probe_fp.c']==sha(src) and gi['audit/probe_fp']==sha(exe),'G probe identity')
    deps=subprocess.check_output(['readelf','-d',str(exe)],text=True)
    require('mujoco' not in deps.lower() and 'mujoco' not in subprocess.check_output(['nm','-D',str(exe)],text=True).lower(),'unexpected simulation dependency')
    lib=next(p for p,v in opts['dependencies'].items() if v==fp['libm_hash'])
    require(sha(lib)==fp['libm_hash'],'libm')
    host=json.loads(subprocess.check_output([str(exe),lib],text=True))
    for k in ('cos_offset','sin_offset','mantissa_bits','mxcsr_control_masked','rounding_mode','double_bytes','radix'):
        require(host[k]==opts['fp_probe'][k],'scalar environment '+k)
    cpus={}
    for block in Path('/proc/cpuinfo').read_text().strip().split('\n\n'):
        c=dict((k.strip(),v.strip()) for k,v in (line.split(':',1) for line in block.splitlines() if ':' in line))
        n=int(c['processor'])
        if n not in os.sched_getaffinity(0):continue
        fields=dict(cpu_vendor=c['vendor_id'],cpu_family=c['cpu family'],cpu_model=c['model'],cpu_stepping=c['stepping'],cpu_name=c['model name'],machine=platform.machine(),flags_sha256=hashlib.sha256(' '.join(sorted(c['flags'].split())).encode()).hexdigest())
        require(all(fp[k]==v for k,v in fields.items()),'cpu');cpus[n]=fields
    require(set(cpus)==os.sched_getaffinity(0),'affinity')
    shutil.copyfile(src,r/'probe_fp.c')
    put(ROOT/'audit/certificate_binding.json',dict(status='PASS_ARCHIVED_CONTRACT_AND_HOST_SCALAR_PROBE',provenance=orig,counts=counts,proof=pr,fp_probe=host,host_logical_cpu_ids=sorted(cpus),cpu_contract=fp,observed_in_final_worker=False,ld_so_readelf=deps,probe_sha256=sha(exe),libm_sha256=sha(lib),source_sha256=sha(src),MJB_association='conditional on exact binary model and final worker readback'))
if __name__=='__main__':main()
