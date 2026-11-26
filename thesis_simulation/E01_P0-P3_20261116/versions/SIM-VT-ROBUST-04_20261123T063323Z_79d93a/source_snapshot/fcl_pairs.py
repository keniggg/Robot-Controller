"""Classify each URDF collision pair using the actual ACM and the returned native contacts/distances."""
import csv,itertools,xml.etree.ElementTree as ET
from fcl_inputs import ROLES
FINGERS=('Link7','Link8')
def acm_entry(acm,a,b):
    labels=acm['names']
    if a in labels and b in labels:return acm['entries'][labels.index(a)][labels.index(b)]=='true'
    dn=acm['default_names'] or [];dv=acm['default_values'] or []
    assert len(dn)==0 and len(dv)==0,'Source contains ACM defaults not covered by this adapter'
    return False
def enumeration(meta,row):
    root=ET.parse(ROLES['urdf']).getroot()
    links=[a.get('name') for a in root.findall('link') if a.find('collision') is not None]
    assert len(links)==10 and sum(len(a.findall('collision')) for a in root.findall('link'))==10
    objs=[a['id'] for a in meta['world_objects']];assert set(objs)=={'diagnostic_target','observed_support','carton_work_support'}
    pre,post=meta['collision_acm_before'],meta['collision_acm_after']
    cases=[('self',a,b) for a,b in itertools.combinations(links,2)]+[('world',a,b) for a,b in itertools.product(links,objs)]
    collisions={frozenset([a['a'],a['b']]):a for a in (row['contacts'] or [])}
    out=[];diff=[];hitset=set()
    for scope,a,b in cases:
        pair=frozenset([a,b]);key=(a+'_carton') if a in FINGERS and b=='diagnostic_target' else (a+'_table') if a in FINGERS and b=='carton_work_support' else None
        before=acm_entry(pre,a,b);after=acm_entry(post,a,b)
        if before!=after:diff.append(set(pair))
        direct=None;origin=None;contact=collisions.get(pair)
        if contact:
            assert not after
            direct=-float(contact['depth']);origin='exact_pair_reported_max_penetration';hitset.add(pair)
        elif key:
            assert not after;direct=float(row['pairs'][key]);origin='native_named_pair'
        elif pair==frozenset([row[scope+'_a'],row[scope+'_b']]):
            direct=float(row[scope]);origin='native_global_closest_pair'
        status='allowed_by_frozen_ACM' if after else ('contact_reported' if contact else 'eligible_full_scene_no_contact_reported')
        out.append(dict(domain=scope,body_a=a,body_b=b,permitted_before=before,permitted_after=after,
            query_eligible=not after,contact_reported=bool(contact),contact_point_count=int(contact['n']) if contact else 0,
            max_native_penetration_m=float(contact['depth']) if contact else None,named_pair_distance_m=direct,
            named_distance_basis=origin or ('excluded' if after else 'not_exposed'),
            domain_minimum_lower_bound_m=float(row[scope]) if not after and float(row[scope])>=0 else None,coverage=status))
    assert len(diff)==1 and diff[0]=={'base_link','observed_support'} and hitset==set(collisions)
    assert bool(collisions)==(row['collision']=='true')
    return out

