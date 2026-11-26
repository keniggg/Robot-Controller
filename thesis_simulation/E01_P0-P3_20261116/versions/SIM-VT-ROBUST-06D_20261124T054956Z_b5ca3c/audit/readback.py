"""Verify selectively independent data paths before the immutable package seal; no native simulation."""
import ast, csv, json, re, subprocess, sys, zipfile
from pathlib import Path
import numpy as np
from io06d import *

def rel_links():
    cnt=0
    for base in ['reports','thesis_draft','phase2_preparation']:
        for file in (ROOT/base).glob('*.md'):
            for link in re.findall(r'\]\(([^)]+)\)',file.read_text()):
                if link.startswith(('http://','https://','#')):continue
                assert (file.parent/link.split('#')[0]).exists(),(file,link)
                cnt+=1
    return cnt

def verify():
    baseline=get(ROOT/'audit/baseline.json')
    for k,h in baseline['parent_manifest_hashes'].items():assert sha(V/names[k]/'SHA256SUMS')==h
    for rel in listing('C'):verified('C',rel)
    for row in rows(ROOT/'audit/primary_sources.csv'):assert sha(row['source'])==row['sha256']
    portable=rows(ROOT/'audit/portable_inputs.csv')
    for row in portable:assert sha(row['source'])==row['sha256']==sha(ROOT/row['member'])
    exits=get(ROOT/'wallclock_monitor/exit_paths.json')
    assert [x.get('actual_exit_code') for x in exits['cases'][:2]]==[0,37] and exits['cases'][2]['child_reaped']
    times=rows(ROOT/'wallclock_monitor/latency_quantiles.csv')
    assert float(next(r for r in times if r['segment']=='publish_to_freeze')['max_us'])==324.504
    ok=get(ROOT/'admission/decision.json')
    assert len(rows(ROOT/'admission/准入矩阵.csv'))==14 and ok['matrix_counts']=={'PASS':10,'PARTIAL':3,'BLOCKED':1}
    assert not any(ok['actual_actions'].values()) and not ok['physical_admission']
    assert len(rows(ROOT/'tests/20项回归覆盖.csv'))==20
    assert get(ROOT/'tests/quadratic_edge_receipt.json')['pairs']==48
    bindings=get(ROOT/'terminal_sets/terminal_set_certificate.json')
    assert len(rows(ROOT/'terminal_sets/terminal_set_candidates.csv'))==7
    for file,h in bindings['evidence_sha256'].items():assert sha(ROOT/file)==h
    assert sha(ROOT/'nonlinear_invariance/extended_graph.npz')==get(ROOT/'nonlinear_invariance/extended_graph.json')['archive']
    assert sha(ROOT/'admission/finite_energy_bounds.npz')==get(ROOT/'admission/finite_energy_certificate.json')['numeric_sources']['finite_energy_bounds.npz']
    assert get(ROOT/'admission/whole_mass_certificate.json')['unclipped_affine_servo_force']
    assert not get(ROOT/'admission/equality_submap_certificate.json')['Fh_inclusion_proved']
    with np.load(ROOT/'terminal_sets/selected_membership.npz',allow_pickle=False) as m:
        bits=m['all_contained'];assert bits.shape==(247,448)
        assert np.all(bits[:,32:]) and not np.all(bits[:,31]) and bits[:,0].sum()==176
        raw=[json.loads(x) for x in (ROOT/'prefix_coverage/raw_subcases.jsonl').read_text().splitlines()]
        assert len(raw)==986
        for r in raw:
            a=r['hold_start_boundary'];b=r['diagnostic_end_boundary'];off=r['freeze_native_offset']
            assert (a-off,b-off)==(101,201) and bits[r['last_reference_row'],a:b+1].all()
    reproduce={}
    for cmd in ['supervisor_integration/final_review.py','nonlinear_invariance/verify.py','thesis_draft/verify_paper.py']:
        reproduce[cmd]=subprocess.check_output([sys.executable,'-B',str(ROOT/cmd)],text=True).strip()
    figures=get(ROOT/'thesis_figures/figure_manifest.json')
    assert len(figures)==10 and len(set(f['id'] for f in figures))==10
    for f in figures:
        for file,h in f['files'].items():assert sha(ROOT/'thesis_figures'/file)==h
    matrix=get(ROOT/'phase2_preparation/实验矩阵.json')
    for p,h in matrix['historical_naming_audit'].items():assert sha(V/p)==h
    assert len(matrix['models'])==7 and len(matrix['controls'])==5 and not matrix['execution_authorized']
    copies={row['source'] for row in portable}
    frozen_sources=get(ROOT/'thesis_draft/evidence_sources.json')
    assert all(str(V/p) in copies for p in frozen_sources if not p.startswith(ROOT.name+'/'))
    source_count=0
    for p in ROOT.rglob('*.py'):
        if 'portable_inputs' in p.parts or 'handoff' in p.parts: continue
        tree=ast.parse(p.read_bytes(),str(p));source_count+=1
        calls=[t for t in ast.walk(tree) if isinstance(t,ast.Call)]
        assert not any(getattr(t.func,'attr','') in ('mj_step','mj_step1','mj_step2','mj_Euler','mj_RungeKutta') or getattr(t.func,'id','') in ('mj_step','mj_step1','mj_step2') for t in calls),p
    resp=dict(status='PASS',stage='pre-seal readback under original version path',native_execution=False,parent06C_primary_sha256_count=len(listing('C')),
              archived_parent_manifests=len(baseline['parent_manifest_hashes']),portable_copies=len(portable),reviewed_python_units=source_count,report_relative_links=rel_links(),regenerated_readonly_checks=reproduce,
              check_scope='source audit plus actual mathematical and software receipts; archive-level verification recorded separately after independent extraction',
              dedicated_writes_to_original_archives=0)
    if '--record' in sys.argv:put('audit/final_readback.json',resp)
    print(json.dumps(resp,ensure_ascii=False))
if __name__=='__main__': verify()
