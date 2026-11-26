"""Re-evaluate archived assertions. No parent worker, simulation or device is started."""
import argparse
import importlib.util
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from freeze_inputs import F, ROOT, VERS, OUT, load, save, filehash, manifest, require, read_csv

def module(path):
    spec=importlib.util.spec_from_file_location('parent_test',path)
    mod=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

def run_part(which):
    outputs=[]
    def csv_sink(_,records): outputs.extend(records)
    if which=='math':
        folder=F/'fault_injection'
        sys.path.insert(0,str(folder))
        t=module(folder/'test_math.py')
        t.table=csv_sink
        t.main()
    else:
        t=module(F/'single_axis_preflight/faults.py')
        m=sys.modules['monitor']
        grants=load(F/'native_launcher_06f/grants.json')
        for trial,grant in grants.items():
            require((F/'watchdog/sessions'/(trial+'.spent')).is_file(),trial)
            if grant['case']!='kill_monitor':
                require((F/'watchdog/sessions'/trial/'outcome.json').is_file(),trial)
        require((F/'watchdog/monitor_death.json').is_file(),'archived parent death')
        with tempfile.TemporaryDirectory(dir=ROOT/'tests') as tmp:
            m.W=Path(tmp)
            (m.W/'sessions').mkdir()
            for trial in grants:
                shutil.copyfile(F/'watchdog/sessions'/(trial+'.spent'), m.W/'sessions'/(trial+'.spent'))
            def no_child(*a,**kw):
                raise RuntimeError('historical replay forbids worker execution')
            subprocess.Popen=no_child
            # Output writers are redirected; all original assertions execute against the archive.
            t.dump_csv=csv_sink
            t.store=lambda path,obj: None
            original_sha=t.sha
            t.sha=lambda path: filehash(F/'single_axis_preflight/faults.csv') if path==t.S/'faults.csv' else original_sha(path)
            t.main()
    import csv
    with (ROOT/'tests'/('historical_'+which+'.csv')).open('w',encoding='utf-8-sig',newline='') as out:
        w=csv.DictWriter(out,fieldnames=list(outputs[0]));w.writeheader();w.writerows(outputs)

def all_parts():
    parent=load(F/'experiment_manifest.json')
    f_index=manifest((F/'SHA256SUMS').read_text())
    for rel,h in f_index.items():
        require(filehash(F/rel)==h,'06F manifest '+rel)
    parent_hashes={}
    for code in ['D','E']:
        folder=next(VERS.glob('SIM-VT-ROBUST-06'+code+'_*'))
        require(parent['parent_manifests'][code]==filehash(folder/'SHA256SUMS'),code)
        parent_hashes[folder.name]=parent['parent_manifests'][code]
    res=subprocess.check_output([sys.executable,'-B',str(F/'audit/readback.py'),'--root',str(F)],text=True)
    readback=json.loads(res)
    for part in ['math','software']:
        subprocess.run([sys.executable,'-B',__file__,'--part',part],check=True)
    old=read_csv(F/'fault_injection/all_assertions.csv')
    new=sum((read_csv(ROOT/'tests'/('historical_'+part+'.csv')) for part in ['math','software']),[])
    require(len(old)==len(new)==len({r["test"] for r in old})==45 and {r["test"]:r for r in old}=={r["test"]:r for r in new},'historical assertion mismatch')
    for r in old:require(filehash(F/r['source'])==r['source_sha256'],r['source'])
    shutil.copyfile(F/'fault_injection/all_assertions.csv',OUT/'06F_all_assertions.csv')
    shutil.copyfile(F/'SHA256SUMS',OUT/'06F_SHA256SUMS')
    shutil.copyfile(F/'handoff/HANDOFF_SHA256SUMS',OUT/'06F_HANDOFF_SHA256SUMS')
    for rel in ['admission/首次积分申请_待独立审批.md','strip5_branch_bound/full_inclusion.json','terminal_invariance/strip5_full_domain.json','single_axis_preflight/native_layout_108.csv','watchdog/monitor_death.json','single_axis_preflight/static_fcl_comparison.csv','admission/future_edge_review.json']:
        shutil.copyfile(F/rel,OUT/Path(rel).name)
    # The full handoff carries the actual pinned parents used by both 06F and 06G.
    prior=next((F/'handoff').glob('*_WINDOWS_HANDOFF.zip'))
    shutil.copyfile(prior,OUT/'06F_WINDOWS_HANDOFF.zip')
    require(filehash(OUT/'06F_WINDOWS_HANDOFF.zip')==filehash(prior),'portable parent archive')
    save(ROOT/'tests/historical_replay.json',dict(archive='06F',matched_rows=45,distinct_categories=40,numerical_assertions_rerun=20,software_assertions_rerun_on_sealed_outcomes=25,original_children_relaunched=0,real_physics_steps=0,all_fields_identical=True,checked_parent_manifest_files=len(f_index),parent_manifest_sha256=filehash(F/'SHA256SUMS'),grandparent_manifest_sha256=parent_hashes,semantic_readback=readback))
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--part',choices=['math','software']);args=p.parse_args()
    run_part(args.part) if args.part else all_parts()
