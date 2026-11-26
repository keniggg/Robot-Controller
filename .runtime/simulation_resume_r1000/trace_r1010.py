import json,sys
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');out=C/'actuation_trace_r1010';storage,binding=_storage(out,'ssd');out.mkdir()
g=C/'link_r1003/experiments/gpu_render_task_r1005/physics/production_graph'
write_new(out/'criteria.json',dict(trace=reference(g/'virtual_feedback.jsonl'),configuration=reference(g/'virtual_feedback_contract.json'),prior=reference(C/'runtime_review_r1008/results.json'),variants=['exact recorded motion_intent','same exact writes/feedback, production ordinary automatic-stream classification'],changed_factor='only write classification, not commands, feedback, timing or guard thresholds',maximum_replay_cases=2,maximum_physical_tasks=0,private_access='compile-time member visibility for diagnostic snapshot only; guard method bodies remain byte-identical',expected='first replay must reproduce every recorded actuation status before drawing conclusions',storage_binding=binding))
code=r'''
import ctypes,json,subprocess,os
from pathlib import Path
out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
root=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z/link_r1003/experiments/gpu_render_task_r1005/physics/production_graph')
header=Path('src/real-arm/alicia_d_driver/include/alicia_d_driver/actuation_confirmation.hpp').resolve()
source=out/'diagnostic.cpp'
source.write_text(r"""
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>
#define private public
#include "actuation_confirmation.hpp"
#undef private
struct D { ActuationConfirmation a; std::string s; D(const double* p):a(ActuationConfirmationConfig{p[0],p[1],p[2],p[3],p[4]}){} };
extern "C" {
void* make(const double* p,double t){auto* d=new D(p);d->a.reset_for_positive_enable(t);return d;}
void destroy(void* p){delete static_cast<D*>(p);}
void feedback(void* p,const double* q,double t){static_cast<D*>(p)->a.note_feedback(std::vector<double>(q,q+6),t);}
int commit(void* p,const double* request,const double* q,double t,int motion){auto& a=static_cast<D*>(p)->a;if(!a.admit_command(std::vector<double>(request,request+6),t,nullptr))return 0;if(motion)a.note_streamed_target(std::vector<double>(q,q+6),t);else a.note_committed_reference(std::vector<double>(q,q+6),t);return 1;}
const char* status(void* p,double t){auto& d=*static_cast<D*>(p);d.a.update(t);d.s=d.a.status_text();return d.s.c_str();}
void snapshot(void* p,double* v){auto& a=static_cast<D*>(p)->a;v[0]=a.probe_active_;v[1]=a.probe_start_sec_;v[2]=a.latest_feedback_stamp_sec_;for(int i=0;i<6;i++){v[3+i]=a.probe_baseline_.size()==6?a.probe_baseline_[i]:0.;v[9+i]=a.probe_requested_delta_.size()==6?a.probe_requested_delta_[i]:0.;v[15+i]=a.latest_feedback_.size()==6?a.latest_feedback_[i]:0.;v[21+i]=a.committed_target_.size()==6?a.committed_target_[i]:0.;}}
}
""")
binary=out/'diagnostic.so';p=subprocess.run(['/usr/bin/g++','-std=c++14','-O2','-shared','-fPIC','-I'+str(header.parent),str(source),'-o',str(binary)],capture_output=True,text=True,timeout=30)
(out/'build.log').write_text(p.stdout+p.stderr);assert p.returncode==0
lib=ctypes.CDLL(str(binary));ptr=ctypes.c_void_p;dp=ctypes.POINTER(ctypes.c_double);d=ctypes.c_double
for n,args,result in [('make',[dp,d],ptr),('destroy',[ptr],None),('feedback',[ptr,dp,d],None),('commit',[ptr,dp,dp,d,ctypes.c_int],ctypes.c_int),('status',[ptr,d],ctypes.c_char_p),('snapshot',[ptr,dp],None)]:
 f=getattr(lib,n);f.argtypes=args;f.restype=result
cfg=json.loads((root/'virtual_feedback_contract.json').read_bytes());p=cfg['actuation_configuration'];vals=[p[k] for k in ['reconnect_sync_tolerance_rad','actuation_command_probe_min_delta_rad','actuation_measured_response_min_delta_rad','actuation_confirmation_timeout_sec','actuation_confirmation_freshness_sec']]
rows=[json.loads(s) for s in (root/'virtual_feedback.jsonl').open()]
epoch=rows[0]['stamp_ns']-2000000;results=[]
for variant in ['recorded','automatic_stream']:
 h=lib.make((d*5)(*vals),epoch/1e9);mismatches=[];last=None;transitions=[];probes=[];prior_probe=False
 try:
  for index,row in enumerate(rows):
   stamp=row['stamp_ns']/1e9
   if row.get('event')=='actual_actuator_write_committed':
    motion=row['motion_intent'] if variant=='recorded' else True
    assert lib.commit(h,(d*6)(*row['requested_positions'][:6]),(d*6)(*row['positions'][:6]),stamp,int(motion))
   else:
    if row['accepted']:lib.feedback(h,(d*6)(*row['public_positions'][:6]),stamp)
    snap=(d*27)();lib.snapshot(h,snap)
    current=lib.status(h,stamp).decode()
    if variant=='recorded' and current!=row['actuation_status']:mismatches.append(dict(index=index,expected=row['actuation_status'],actual=current))
    if current!=last:
     transitions.append(dict(index=index,stamp_ns=row['stamp_ns'],status=current,snapshot=list(snap)));last=current
   snap=(d*27)();lib.snapshot(h,snap)
   if bool(snap[0]) and not prior_probe:probes.append(dict(index=index,stamp_ns=row['stamp_ns'],snapshot=list(snap)))
   prior_probe=bool(snap[0])
 finally:lib.destroy(h)
 results.append(dict(variant=variant,recorded_status_mismatches=mismatches,transitions=transitions,probes=probes,physical_steps=0,feedback_and_commands_edited=False))
assert not results[0]['recorded_status_mismatches'],results[0]['recorded_status_mismatches'][:3]
(out/'results.json').write_text(json.dumps(dict(kind='recorded-input pure original guard replay; not world simulation',cases=results,header=str(header),physical_steps=0),indent=2))
print(json.dumps([dict(variant=r['variant'],mismatches=len(r['recorded_status_mismatches']),last_status=r['transitions'][-1]['status'],probe_count=len(r['probes'])) for r in results]))
'''
(out/'child_code.py').write_text(code)
r=run_isolated(out/'replay',C/'source_manifest_r1001.json',['-c',code],cpus=[4],timeout_sec=90)
write_new(out/'results.json',dict(isolation=r,trace_replay=reference(out/'replay/results.json') if (out/'replay/results.json').exists() else None,physical_steps=0,world_acceptance=False))
(out/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(out,expected=binding);print('trace replay isolation passed',r['passed'])
