"""Pin the review entrance and list the compact archive members. Archive signing authority is external."""
import hashlib,json,shutil
from pathlib import Path
R=Path(__file__).resolve().parents[1]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,d):
    with p.open('x',encoding='utf8') as f:json.dump(d,f,ensure_ascii=False,indent=2);f.write('\n')
def main():
    # Pin all implementation bytes (including native ELF/objects and basis) and the actual evidence used by the gate.
    cases=json.loads((R/'fault_injection/INTEGRATED_TEST_RESULTS.json').read_bytes())
    special={'counter_integration/sdk_zero_only/receipt.json','requalification_orchestrator/STAGE_DEPENDENCY_GRAPH.json',
          'tests/acceptance/0/parent_result.json','admission/final_matrix.json','witness/deployment.json',
          'counter_integration/profile.json','PARENT_VERSION_BINDING.json','PREBUILD03_INPUT_MANIFEST.json',
          'INTEGRATION_SCOPE.json','source/previous_SHA256SUMS','source/recipe.canonical',
          'source/previous/BUILD_TOOLCHAIN_IDENTITY.json','source/previous/freeze_env/inputs/model.xml',
          'positive_build_link/readback.json','fault_injection/INTEGRATED_TEST_RESULTS.json'}
    special.update(c['raw'] for c in cases['cases']);special.update(cases['raw_sources'])
    for folder in ('source/approval','parent_supervisor','counter_integration/build','build','handshake','observer','witness',
                   'requalification_orchestrator/frozen_validators','requalification_orchestrator/inherited_custody'):
        special.update(p.relative_to(R).as_posix() for p in (R/folder).rglob('*') if p.is_file())
    for folder in ('persistent_ledger','counter_integration','positive_build_link','requalification_orchestrator'):
        special.update(p.relative_to(R).as_posix() for p in (R/folder).glob('*.py'))
    pins={n:sha(R/n) for n in sorted(special)}
    index=R/'prebuild_final_gate/evidence_pins.json'
    script=R/'prebuild_final_gate.py';body=script.read_text()
    assert body.count('REPLACE_AT_SEAL_03')==1
    save(index,{'members':pins})
    script.write_text(body.replace('REPLACE_AT_SEAL_03',sha(index)))
    review=set()
    for folder in ('counter_integration','parent_supervisor','persistent_ledger','handshake','observer','witness','positive_build_link','requalification_orchestrator','reports','admission'):
        for p in (R/folder).iterdir():
            if p.is_file() and p.suffix in ('.md','.json','.csv'):review.add(p.relative_to(R).as_posix())
    for p in (R/'figures').rglob('*'):
        if p.is_file():review.add(p.relative_to(R).as_posix())
    review.update(c['raw'] for c in cases['cases'])
    review.update(cases['raw_sources'])
    review.update(['PARENT_VERSION_BINDING.json','PREBUILD03_INPUT_MANIFEST.json','INTEGRATION_SCOPE.json',
                  'counter_integration/sdk_zero_only/receipt.json','tests/acceptance/0/parent_result.json',
                  'fault_injection/INTEGRATED_TEST_RESULTS.json','fault_injection/INTEGRATED_TEST_RESULTS.csv',
                  'audit/portable_verify.py','audit/readback.py','audit/extract_verify.py','admission/final_gate_receipt.json',
                  'admission/gate_negative_tests.json','fault_injection/combined_final/results.json'])
    save(R/'audit/review_members.json',sorted(review))
    shutil.copyfile(R/'audit/extract_verify.py',R/'handoff/extract_verify.py')
    print(len(pins),len(review),sha(index))
if __name__=='__main__':main()
