"""Reconcile 06E evidence without importing a simulator or the control stack."""
import argparse
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path

def digest(path):
    with path.open('rb') as stream:
        h = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1048576), b''):
            h.update(chunk)
        return h.hexdigest()

def require(test, message):
    if not test:
        raise ValueError(message)

def check(root, parents=False):
    def obj(name):
        return json.loads((root / name).read_bytes())
    def rows(name):
        with (root / name).open(encoding='utf-8-sig', newline='') as f:
            return list(csv.DictReader(f))
    def same(name, expected):
        require(digest(root / name) == expected, 'digest: ' + name)
    decision = obj('admission/decision.json')
    note = obj('prefix_final_audit/final_coverage.json')
    full = obj('nonlinear_invariance/native_inclusion.json')
    require(decision['status']=='BLOCKED' and decision['allow_application'] is False and
            decision['allow_execution'] is False and decision['permitted_native_steps']==0, 'permission')
    for key in ['source_binding']:
        for item in decision[key]:
            same(item['path'], item['sha256'])
    matrix = rows('admission/matrix.csv')
    require([r['id'] for r in matrix] == list('ABCDEFGHIJKLMNO'), 'matrix identity')
    require(dict(Counter(r['status'] for r in matrix))==decision['counts'], 'matrix totals')
    require(not full['full_native_invariance_proved'] and note['membership_all_set_invariance'] is False,
            'invariance scope')
    same('terminal_candidates/selected_shape_definition.json', note['terminal_set_sha256'])
    same('terminal_candidates/terminal_selection.json', note['terminal_selection_receipt_sha256'])
    same('terminal_candidates/membership_A_R32.npz',note['members_sha256'])
    prefixes = rows('prefix_final_audit/247_prefixes.csv')
    branches = rows('prefix_final_audit/493_branches.csv')
    cases = rows('prefix_final_audit/986_subcases.csv')
    require({int(r['prefix']) for r in prefixes}==set(range(247)), 'prefix ids')
    require({int(r['branch']) for r in branches}==set(range(493)), 'branch ids')
    require(len({(r['branch'],r['freeze_offset']) for r in cases})==986, 'subcase identities')
    for label, group, count in [('prefixes',prefixes,247),('branches',branches,493),('subcases',cases,986)]:
        require(len(group)==count, label+' denominator')
        for field in ['finite_hold','complete','at_freeze_in']:
            require(sum(r[field]=='True' for r in group)==note[label][field],label+' '+field)
        require(max(float(r['entry_s']) for r in group)==note[label]['latest_entry_s'],label+' time')
    children = Counter(r['branch'] for r in cases)
    branchcounts = Counter(r['prefix'] for r in branches)
    for row in branches:
        require(children[row['branch']]==2, 'two orderings')
    for row in prefixes:
        same(row['certificate'],row['sha256'])
        cert=obj(row['certificate'])
        require(cert['prefix']==int(row['prefix']) and cert['terminal_candidate']==note['terminal_candidate']
                and int(row['branches'])==branchcounts[row['prefix']], 'prefix membership')
    faults=rows('tests/combined_faults.csv')
    require({int(r['id']) for r in faults}==set(range(1,26)) and all(r['result']=='PASS' for r in faults),'fault coverage')
    cells=rows('interval_branch_bound/cells.csv')
    lookup={r['id']:r for r in cells}
    require(len(lookup)==len(cells), 'interval identities')
    for row in cells:
        if row['parent']:
            parent=lookup[row['parent']]
            require(int(row['depth'])==int(parent['depth'])+1 and row['candidate']==parent['candidate'] and row['strip']==parent['strip'], 'interval provenance')
        require(len(row['input_set_hash'])==64 and len(row['output_set_hash'])==64,'interval hash fields')
    selected=[r for r in cells if r['candidate']=='A_32' and r['terminal_leaf']=='True']
    require(len(selected)==8 and [r['strip'] for r in selected if r['status']!='EMPTY_PROVED']==['5'],'selected eight')
    solver=obj('interval_branch_bound/native_solver_cover.json')
    require(solver['native_unresolved']==128 and not solver['native_full_state_certified'], 'partition scope')
    tiny=obj('nonlinear_invariance/native_microcell_certificate.json')
    require(tiny['all_24_axes_have_positive_width'] and not tiny['applies_to_whole_terminal_ellipsoid']
            and not tiny['microcell_maps_into_self_proven'] and tiny['physical_steps']==0,'microcell scope')
    figdata=obj('figures/figure_manifest.json')
    for fig in figdata:
        for name,h in fig['files'].items():
            same(name,h)
    require(len(figdata)==10 and obj('figures/readback.json')['integrity']=='PASS', 'figure count')
    phase=obj('phase2_data_preparation/missing_and_join_audit.json')['rows']
    require(phase['observations/decisions.csv.gz']==148636 and phase['observations/exposures.csv.gz']==4462, 'phase 2')
    port=rows('audit/portable_inputs.csv')
    checked=0
    for record in port:
        p=root/record['transfer_path']
        if p.exists() or parents:
            same(record['transfer_path'],record['sha256'])
            checked+=1
        if parents:
            same('../'+record['version']+'/'+record['relative_original'],record['sha256'])
    final=obj('nonlinear_invariance/final_evidence.json')
    for artifact, h in final['local_bindings'].items():
        same(artifact,h)
    return dict(status='PASS',admission=decision['status'],matrix=decision['counts'],prefix_indexes=len(prefixes),
                branches=len(branches),subcases=len(cases),coverage_complete=note['prefixes']['complete'],
                numerical_cells=len(cells),finite_solver_children_open=solver['native_unresolved'],
                checked_figures=len(figdata),verified_portable_inputs=checked,
                compared_original_sources=checked if parents else 0,software_fault_categories=len(faults))
if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--check-parents',action='store_true')
    args=parser.parse_args()
    print(json.dumps(check(args.root.resolve(),args.check_parents),ensure_ascii=False))
