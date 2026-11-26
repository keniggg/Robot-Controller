"""Extract independent static gates from the frozen candidate; never import it."""
from pathlib import Path
import ast
import json
import hashlib
ROOT=Path(__file__).resolve().parents[1]
H=ROOT/'inputs/06H'
def read(p): return json.loads((ROOT/p).read_bytes())
def write(p,d): (ROOT/p).write_text(json.dumps(d,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def main():
    recovered=read('mjb_recovery/final_receipt.json')
    assert not (ROOT/'inputs/frozen_stop_bench.mjb').exists()
    native='inputs/06H/release_candidate/native/native.cpp'
    gate='inputs/06H/release_candidate/driver_native.py'
    text=(ROOT/native).read_text()
    tree=ast.parse((ROOT/gate).read_bytes())
    deny=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='approved')
    assert len(deny.body)==1 and isinstance(deny.body[0],ast.Raise)
    reason=ast.literal_eval(deny.body[0].exc.args[0])
    assert reason=='NATIVE_ADMISSION_BLOCKED_XML_COMPILER_NO_QUALIFIED_MJB'
    required=['pinned(model_file,pins::mjb_sha)','mj_loadModel("bench.mjb"','mj_saveModel(s->model.get(),nullptr','mj_makeData(m)','mj_setState(m,','mj_kinematics(m,d)','FCL_CHANGED_108_BITS','ROSTER_DISTANCES']
    lines={s:next(i for i,l in enumerate(text.splitlines(),1) if s in l) for s in required}
    gates={'purpose':'independent file-based review of signed release; no dlopen in this program',
           'signed_dispatch_gate':gate,'approval_function':{'name':'approved','line':deny.lineno,'unconditional_raise':reason},
           'native_source':native,'native_source_lines':lines,
           'native_path_pin':'inputs/06H/release_candidate/native/generated_pins.hpp:7',
           'frozen_bundle_root_absolute':True,'effective_steps':0,
           'native_preflight_status':'NOT_RUN','source_qualification':'The Python production admission remains explicitly blocked. The final C++ model import path uses a byte-pinned MJB and performs a verification round-trip into RAM. No function of the native model path was invoked here.'}
    write('admission/positive_candidate_review.json',gates)
    receipt={'status':'NOT_RUN_MISSING_EXACT_MJB','required':'inputs/frozen_stop_bench.mjb',
             'required_sha256':read('audit/input_identity.json')['expected_mjb_sha256'],'prerequisite':'mjb_recovery/final_receipt.json',
             'mjb_load_attempts':0,'xml_load_attempts':0,'xml_compiles':0,'new_mjb_generated':0,
             'model_subprocesses_launched':0,'mj_step_calls_in_model_loading':0,
             'entry_interceptor_exercised':False,'counter_before':None,'counter_after':None,'primary_simulation_time':None,
             'scope':'No model load was attempted. A runtime zero-step counter certificate was not obtained.',
             'future_validation':'Use exact approved bytes with instrumentation at the actual resolved mj_step body for every mapped copy, active before constructors and process creation. Inventory dynamic and direct branches, local calls, aliases, relocations, callbacks and late loads; deny unknown call paths. Check independent process scope and same-primary state. PLT observation alone is insufficient.'}
    write('mjb_zero_step_load/receipt.json',receipt)
    fields=['state108_before','state108_after','simulation_time','eight_reference_row0','fingers_actual','queue_depth','sole_writer','ar32_fp','native_fcl','actual_collision_count']
    hashes=read('final_elf_preflight/file_identity.json')['final_elf']
    write('final_elf_preflight/receipt.json',{'status':'BLOCKED_AT_P1','same_state_prerequisite':receipt['required_sha256'],
          'builds':[dict(elf=k,sha256=v['sha256'],preflight='NOT_RUN',native_entry_invocations=0,
                         observations={f:None for f in fields}) for k,v in hashes.items()],
          'signed_input_fields':'final_elf_preflight/frozen_slots.csv','prior_xml_evidence_used_as_current':False})
    write('same_state_fcl/receipt.json',{'status':'NOT_RUN','signed_pairs':85,'new_queries_by_elf':{'native_zero':0,'native_one':0},
            'restored_primary_count':0,'collision_count':None,'minimum_clearance_m':None,'hash_before':None,'hash_after':None,
            'state_equal':None,'row_level_evidence':'same_state_fcl/pair_reference.csv'})
    print('Closed P2/P3 without native entry; reviewed signed production gate and final load path.')
if __name__=='__main__':main()
