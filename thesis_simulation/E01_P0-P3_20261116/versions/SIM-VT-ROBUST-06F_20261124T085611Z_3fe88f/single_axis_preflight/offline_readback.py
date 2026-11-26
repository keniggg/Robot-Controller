"""Portable audit. Standard CPython, zero native operations, no file write."""
from pathlib import Path
import csv,hashlib,json
def run(root):
    s=root/'single_axis_preflight';reg=json.loads((s/'evidence_index.json').read_text(encoding='utf8'))
    for n,h in reg['records'].items():
        p=(root/n).resolve()
        if root not in p.parents:raise ValueError('path escapes version root')
        if hashlib.sha256(p.read_bytes()).hexdigest()!=h:raise ValueError(n)
    state=json.loads((root/'watchdog'/'sessions'/reg['final_normal']/'private_state.json').read_text(encoding='utf8'))
    orig=bytes.fromhex(state['full_source_f64_hex']);owner_before=bytes.fromhex(state['full_restored_f64_hex']);owner_after=bytes.fromhex(state['full_post_forward_f64_hex']);ev=bytes.fromhex(state['evaluation_copy_state_f64_hex'])
    assert len(orig)==108*8 and orig==owner_before==owner_after and state['simulation_time']==0
    assert [k for k in range(108) if orig[8*k:8*k+8]!=ev[8*k:8*k+8]]==list(range(17,25))
    with (s/'native_layout_108.csv').open(encoding='utf-8-sig',newline='') as f:rows=list(csv.DictReader(f))
    assert len(rows)==108 and all(bytes.fromhex(r['source_bits_little_endian'])==orig[i*8:(i+1)*8] for i,r in enumerate(rows))
    with (s/'static_fcl_comparison.csv').open(encoding='utf-8-sig',newline='') as f:v=list(csv.DictReader(f))
    assert len({(r['i'],r['j']) for r in v})==len(v)==85 and all(r['same_binary64']=='True' and float(r['current_m'])>0 for r in v)
    a=json.loads((s/'receipt.json').read_text(encoding='utf8'))
    assert len(a['identity'])==10 and a['fixed_reference_channels']==7 and a['native_steps']==a['permitted_native_steps']==a['actuator_target_dispatch']==a['real_hardware']==0 and not a['formal_motion_allowed']
    print('PASS: %d source digests; 108 private state slots; 85 positive FCL pairs; native steps 0' % len(reg['records']))
if __name__=='__main__':run(Path(__file__).resolve().parents[1])
