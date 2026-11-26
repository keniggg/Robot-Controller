"""Finalize the read-only precheck input pins and make the review subset before packaging."""
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]

def digest(p):
    with p.open('rb') as f:
        h=hashlib.sha256()
        for b in iter(lambda:f.read(1024*1024),b''):
            h.update(b)
    return h.hexdigest()

def exclusive_json(p,obj):
    with p.open('x',encoding='utf-8') as f:
        json.dump(obj,f,ensure_ascii=False,indent=2)
        f.write('\n')

def main():
    folders=('validators','freeze_env','counter_link','approval','certificates','quarantine','tests')
    selected=set()
    for folder in folders:
        for p in (ROOT/folder).rglob('*'):
            if p.is_symlink() or '__pycache__' in p.parts or p.suffix=='.pyc':
                raise ValueError('unexpected release member '+str(p))
            if p.is_file():
                selected.add(p.relative_to(ROOT).as_posix())
    selected.update(p.name for p in ROOT.iterdir() if p.is_file() and p.suffix in ('.json','.md','.csv'))
    pins={n:digest(ROOT/n) for n in sorted(selected)}
    # The check executable pins this catalogue. The full handoff hashes the executable separately.
    cat=ROOT/'audit/precheck_pins.json'
    code=ROOT/'prebuild.py'; old=code.read_text()
    if old.count('PRECHECK_PIN_TO_BE_FROZEN')!=1:
        raise ValueError('precheck is already frozen')
    exclusive_json(cat,{'schema':'06K-PREBUILD-02/pins/v1','files':pins})
    code.write_text(old.replace('PRECHECK_PIN_TO_BE_FROZEN',digest(cat)),encoding='utf-8')
    review={p.name for p in ROOT.iterdir() if p.is_file() and p.suffix in ('.json','.md','.csv')}
    review.update(['audit/readback.py','audit/portable_verify.py','audit/precheck_host.json','audit/precheck_portable.json','audit/precheck_integrity_negative.json',
                   'tests/regression_summary.json','tests/output_faults.json','tests/certificate_interfaces_receipt.json',
                   'certificates/binding_contracts.json','counter_link/fault_tests.json','counter_link/static_audit.json',
                   'counter_link/sdk_decoder_fixture.json','counter_link/qualification_02/normal/guest/events.jsonl','counter_link/qualification_02/normal/wire.json','counter_link/contract.json','counter_link/strict_worker/readback.json',
                   'freeze_env/fault_tests.json','freeze_env/probe/raw_result.json','validators/fault_tests.json',
                   'validators/native_syntax_receipt.json','validators/component_tests.json','approval/tests/lock_tests.json','approval/APPROVAL_RECEIPT_SCHEMA.json'])
    review.update(p.relative_to(ROOT).as_posix() for p in (ROOT/'figures').rglob('*') if p.is_file())
    review.update(p.relative_to(ROOT).as_posix() for p in (ROOT/'counter_link/live_probe').rglob('*.json') if p.is_file() and p.stat().st_size<100000)
    review.update(p.relative_to(ROOT).as_posix() for p in (ROOT/'validators').glob('*.py') if p.is_file())
    exclusive_json(ROOT/'audit/review_members.json',sorted(review))
    print(json.dumps({'catalogue_pins':len(pins),'review_members':len(review),'catalogue_sha256':digest(cat)}))

if __name__=='__main__':
    main()
