"""Finalize figures and the small readback selection without rewriting signed release inputs."""
import csv,json
from pathlib import Path
from p0 import ROOT,sha,put,read,check
def rel(p):return p.relative_to(ROOT).as_posix()
def main():
    review=set()
    def add(p):review.add(str(p))
    def contents(folder):
        for p in (ROOT/folder).rglob('*'):
            if p.is_file():add(rel(p))
    for p in ['admission','reports','figures','trust_anchor','crash_protection','final_deadline']:contents(p)
    for p in ['audit/readback.py','audit/portable_verify.py','audit/p0.py','audit/prepare_handoff.py',
              'audit/conclude.py','audit/history.py','audit/final_wire_replay.py','audit/final_wire_fixture.cpp',
              'audit/windows_input.py','audit/windows_input_receipt.json','audit/windows_input_members.csv','audit/任务原文.txt',
              'atomic_preflight/qualification_receipt.json','atomic_preflight/summary.json','atomic_preflight/原生步前核查与计数更正.md',
              'atomic_preflight/development_vfs_failure/receipt.json','atomic_preflight/incident_xml_compiler/TryCompile_objdump.txt',
              'atomic_preflight/incident_xml_compiler/archived_members.json','parent_child_handshake/PARENT_CHILD_HANDSHAKE.md',
              'release_candidate/native/RELEASE_BINARY_AUDIT.md','independent_observer/INDEPENDENT_OBSERVER_CONTRACT.md',
              'fault_injection/history.json','fault_injection/handshake/required_35.csv','fault_injection/handshake/qualified_cases.json',
              'release_candidate/RELEASE_CANDIDATE_MANIFEST.json','audit/review_members.json','SHA256SUMS']:add(p)
    m=read(ROOT/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json');review.update(m['members'])
    for d in ['atomic_preflight/one_shot_static','atomic_preflight/zero_static',
              'fault_injection/handshake/qualification_v2/normal/observer/witness']:contents(d)
    for r in read(ROOT/'fault_injection/handshake/qualified_cases.json')['rows']:
        check(r['pass_at_target'] and sha(ROOT/r['evidence'])==r['sha256'],r['case']);add(r['evidence'])
        if isinstance(r['early_block_evidence'],str):add(r['early_block_evidence'])
    sig=read(ROOT/'trust_anchor/EXTERNAL_RELEASE_REVIEW.json');check(sig['prechecked_sha256']==sha(ROOT/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'),'detached')
    figs=[]
    for p in sorted((ROOT/'figures/numerical_sources').glob('fig*.json')):
        fig=read(p)
        for k,h in fig['sources'].items():check(sha(ROOT/k)==h,k);add(k)
        names=[rel(p),'figures/thesis_png/'+fig['id']+'.png','figures/thesis_pdf/'+fig['id']+'.pdf','figures/plot.py','figures/make_sources.py']
        figs.append(dict(id=fig['id'],title=fig['title'],files=[dict(path=n,sha256=sha(ROOT/n)) for n in names],evidence=fig['sources']))
    check(len(figs)==7,'7 figures')
    put(ROOT/'figures/manifest.json',figs);add('figures/manifest.json')
    put(ROOT/'audit/review_members.json',sorted(review))
if __name__=='__main__':main()
