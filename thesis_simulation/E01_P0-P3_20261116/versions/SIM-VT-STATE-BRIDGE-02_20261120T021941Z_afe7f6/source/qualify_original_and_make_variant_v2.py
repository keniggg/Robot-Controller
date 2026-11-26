"""Create the mimic-only audit model only after checked actual original readback."""
import difflib
import hashlib
import json
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]


def read(rel):
    return json.loads((ROOT/rel).read_bytes())


def flag(a,key):
    v=a[key]
    assert v in (True, False, 'true', 'false'),key
    return v is True or v=='true'


def bits(x):
    return struct.pack('<d',float(x))


def same(s,t):
    return set(s)==set(t) and all(bits(s[k])==bits(t[k]) for k in s)


def write(rel,v):
    with (ROOT/rel).open('x',encoding='utf-8') as f:
        json.dump(v,f,ensure_ascii=False,indent=2)
        f.write('\n')


def file_ref(rel):
    return dict(path=rel,sha256=hashlib.sha256((ROOT/rel).read_bytes()).hexdigest())


def main():
    p='runs/original_state_v2/'
    o=read(p+'native_stdout.json'); i=read(p+'isolation_result.json'); prob=read(p+'probe_receipt.json')
    original='evidence/mapping_inputs/native_model.urdf'
    srdf='evidence/source_excerpt/native_srdf__alicia_d_descriptions.srdf'
    q=prob['observed_state']['joint_positions']
    assert i['passed'] and not i['import_violations'] and not i['boundary_attempts']
    assert prob['raw_sha256']==file_ref(p+'native_stdout.json')['sha256']
    assert prob['sources']['urdf']['sha256']==file_ref(original)['sha256']
    assert prob['sources']['srdf']['sha256']==file_ref(srdf)['sha256']
    assert o['operation']=='probe_original_state' and flag(o,'model_left_is_mimic')
    assert same(q,o['joint_positions']) and not flag(o,'actual_fcl_executed')
    left='left_finger'; right='right_finger'
    normal=o['left_then_right_readback']; reverse=o['right_then_left_readback']; repeat=o['after_reapplying_right_readback']
    assert all(same({k:q[k] for k in q if k!=left},{k:t[k] for k in t if k!=left})
               for t in (normal,reverse,repeat))
    assert all(bits(t[left])==bits(-q[right]) for t in (normal,repeat))
    needed=not same(q,normal) and not same(q,repeat) and bits(q[left])!=bits(-q[right])
    decision=dict(status='ORIGINAL_MODEL_EXACT_STATE_UNREPRESENTABLE' if needed else 'REVIEW_REQUIRED',
        observed_variant_needed=needed, requested=q, readbacks=dict(left_then_right=normal,
                  right_then_left=reverse, after_reapplying_right=repeat),
        left_then_right_exact=same(q,normal),right_then_left_exact=same(q,reverse),
        right_then_left_satisfies_bounds=flag(o,'right_then_left_satisfies_bounds'),
        right_then_left_satisfies_mimic=flag(o,'right_then_left_satisfies_mimic'),
        after_reapplying_right_exact=same(q,repeat), original_mimic_residual_m=q[left]+q[right],
        reason='Master setter reapplies mimic to the dependent left joint; left-last can only leave an inconsistent raw slot.',
        evidence=file_ref(p+'native_stdout.json'), isolation=file_ref(p+'isolation_result.json'), fcl_run=False)
    write('evaluation/original_model_decision.json',decision)
    if not needed:
        return
    text=(ROOT/original).read_bytes()
    element=b'    <mimic joint="right_finger" multiplier="-1" offset="0"/>\n'
    assert text.count(element)==1
    xml=ET.fromstring(text)
    left_xml=xml.find('./joint[@name="left_finger"]')
    mimic=left_xml.find('mimic')
    assert mimic.attrib=={'joint':'right_finger','multiplier':'-1','offset':'0'}
    left_xml.remove(mimic)
    take=text.replace(element,b'',1)
    # Remove indentation-only text/tail before the semantic XML comparison; bytes diff below also stays exact.
    def identity(t):
        return (t.tag,t.attrib,(t.text or '').strip(),tuple(identity(c) for c in t))
    assert identity(xml)==identity(ET.fromstring(take))
    target='models/research/observed_state_only.urdf'
    with (ROOT/target).open('xb') as f:
        f.write(take)
    with (ROOT/'audit/observed_state_only.diff').open('x',encoding='utf-8') as f:
        f.writelines(difflib.unified_diff(text.decode().splitlines(keepends=True),take.decode().splitlines(keepends=True),
                      fromfile=original,tofile=target))
    write('audit/observed_model_identity.json',dict(model=file_ref(target),original=file_ref(original),srdf=file_ref(srdf),
        actual_original_probe=file_ref(p+'native_stdout.json'),difference='one mimic element removed from left_finger',
        source_bytes_restorable_by_single_insert=True, all_other_urdf_elements_retained=True,
        mechanical_limits_m={'left_finger':[-.05,0.],'right_finger':[0.,.05]},
        mesh_edits=0, status='OBSERVED_STATE_ONLY', motion_authority=False, planning_authority=False))


if __name__=='__main__':
    main()
