"""Check the technical conclusions on an independently extracted full or review ZIP."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

def ensure(test, reason):
    if not test:
        raise ValueError(reason)

def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()

def readback(root):
    def doc(name):
        return json.loads((root/name).read_bytes())
    required = ('SOURCE_FREEZE_FINAL.json', 'BUILD_TOOLCHAIN_IDENTITY.json', 'TRYCOMPILE_COUNTER_AUDIT.md',
                'POSITIVE_BUILD_LINK_AUDIT.md', 'ISOLATION_FINAL_CHECK.json', 'POST_BUILD_VALIDATORS.md',
                'CERTIFICATE_REBINDING_READY.csv', 'APPROVAL_RECEIPT_STATUS.json', 'PREBUILD_READINESS.md',
                'FINAL_TECHNICAL_REPORT.md')
    for name in required:
        ensure((root/name).is_file() and (root/name).stat().st_size>0, name)
    source=doc(required[0])
    ensure(len(source['rows'])==54 and source['unique_byte_identities']==34 and source['mesh_count']==10,
           'source freeze counts')
    ensure(source['xml_sha256']=='c2e4f6d7c16eb34306a412a0b2a035a842cf6f5157fb15730e1181d07724007c' and
           source['source_recipe_sha256']=='d28436891d0ddc58f9aacde6da8480ae21de3d621396bfc4f017a732bd11ca32','model inputs')
    iso=doc('ISOLATION_FINAL_CHECK.json')
    ensure(iso['current_probe']['version']==323 and iso['real_integrations']==iso['new_mjb']==iso['xml_model_loads']==0,'probe scope')
    a=doc('APPROVAL_RECEIPT_STATUS.json')
    ensure(a['review_status']=='NOT_FOUND' and a['request_id']=='06K-ba3d6e-build-01' and
           not a['execution_enabled'] and all(x==0 for x in a['effective_budget'].values()),'approval lock')
    runs=doc('tests/regression_summary.json')
    ensure(runs['new_required_cases_passed']==20 and [r['id'] for r in runs['required_cases']]==list(range(1,21))
           and all(r['pass'] is True for r in runs['required_cases']),'new test coverage')
    for name,expected in runs['raw_receipt_sha256'].items():
        ensure(digest(root/name)==expected,'test receipt '+name)
    ensure(runs['historical_28']=={'passed':28,'total':28,'rerun_in_prebuild':0},'old test provenance')
    ensure(digest(root/'approval/tests/lock_tests.json')==a['old_28_tests']['verified_receipt_sha256'],'archived approval tests')
    contracts=doc('certificates/binding_contracts.json')
    counts={c:sum(r['classification']==c for r in contracts) for c in set(r['classification'] for r in contracts)}
    with (root/'CERTIFICATE_REBINDING_READY.csv').open(encoding='utf-8-sig',newline='') as f:
        rows=list(csv.DictReader(f))
    ensure(len(rows)==14 and all(r['classification']==c['classification'] and r['historical_sha256']==c['historical_sha256']
           for r,c in zip(rows,contracts)) and counts=={'REUSABLE':2,'REBOUND_REQUIRED':5,'RECOMPUTE_REQUIRED':5,'INVALID_UNDER_NEW_IDENTITY':2},'14 bindings')
    figs=doc('figures/figure_manifest.json')
    ensure(len(figs)==3,'figure manifest')
    for f in figs:
        for kind,ext,field in [('thesis_png','png','png_sha256'),('thesis_pdf','pdf','pdf_sha256'),('numerical_sources','json','numerical_sha256')]:
            file=root/'figures'/kind/(f['figure']+'.'+ext)
            ensure(digest(file)==f[field],'figure '+str(file))
        ensure(digest(root/'figures/plot.py')==f['script_sha256'],'plot script')
        numerical=doc('figures/numerical_sources/'+f['figure']+'.json')
        ensure(all(digest(root/n)==h for n,h in numerical['source_sha256'].items()),'numerical figure source')
    for mode in ('host','portable'):
        data=doc('audit/precheck_'+mode+'.json')
        ensure(data['status']=='BUILD_BLOCKED' and data['evidence_check']=='PASS' and data['effective_compiler_temp_budget']==0,'saved one-click '+mode)
    bad=doc('audit/precheck_integrity_negative.json')
    ensure(bad['exit_code']==4 and bad['observation']['reason']=='PRECHECK_INDEX_IDENTITY' and
           bad['observation']['construction_enabled'] is False,'changed catalogue rejection')
    # The compact package carries evidence only. In the full packet rerun the read-only wrapper.
    whole=(root/'audit/precheck_pins.json').exists()
    if whole:
        proc=subprocess.run([sys.executable,'-B',str(root/'prebuild.py'),'--mode','portable'],cwd=root,capture_output=True,text=True)
        out=json.loads(proc.stdout)
        ensure(proc.returncode==3 and out==doc('audit/precheck_portable.json'),'extracted one-click mismatch')
    return {'status':'PASS','format':'complete' if whole else 'review','source_rows':54,'new_required_controls':20,
            'certificate_items':14,'figures_verified':len(figs),'portable_precheck_executed':whole,
            'approval':'NOT_FOUND','effective_budget':0}

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',required=True,type=Path)
    print(json.dumps(readback(parser.parse_args().root.resolve()),ensure_ascii=True))
