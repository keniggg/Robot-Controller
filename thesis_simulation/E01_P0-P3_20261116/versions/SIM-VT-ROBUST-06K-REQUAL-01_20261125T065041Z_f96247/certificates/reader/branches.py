"""Enumerate all authorized single-axis reference orderings on a finite new-model graph."""
import io
import math
import numpy as np
from evidence import basis, strict_json, sha, require, object_bytes, write_bytes
from evaluate import checked_pairs, refs, terminal

def compute(stage,e):
    from basis.boundary_criteria import Bounds
    basis('boundary_criteria.py')
    terminal(e)
    rowref=np.asarray(refs())
    meta=e.doc('graph_meta')
    require(meta['terminal_sha256']==sha(e.bytes('terminal')) and meta['terminal_shape_sha256']==sha(e.bytes('terminal_shape'))
            and meta['source_state_sha256']==sha(e.bytes('state_before')) and meta['reference_csv_sha256']==sha(basis('reference.csv')),'GRAPH_BINDING')
    policy=strict_json(basis('policy.json'))
    dom=e.doc('local_geometry')
    lim=dom['pair_lower_m']
    require([(p['i'],p['j']) for p in lim]==checked_pairs() and dom['unresolved']==0 and
            all(math.isfinite(p['lower_m']) and p['lower_m']>0 for p in lim),'LOCAL_GEOMETRY')
    with np.load(io.BytesIO(e.bytes('graph')),allow_pickle=False) as ar:
        x,box,ml,mh,ref=[ar[k] for k in ('x','box','membership_squared_lo','membership_squared_hi','references')]
    require(x.shape[:1]==(247,) and x.ndim==3 and x.shape[2]==24 and 203<=x.shape[1] and
            box.shape==(247,x.shape[1]-1,8,4) and ml.shape==mh.shape==x.shape[:2] and
            all(a.dtype==np.dtype('<f8') and np.isfinite(a).all() for a in (x,box,ml,mh,ref)),'GRAPH_SHAPE')
    require(np.array_equal(ref.view('<u8'),rowref.view('<u8')) and np.all(0<=ml) and np.all(ml<=mh),'REFERENCE_OR_MEMBERSHIP')
    # A straddling enclosure means membership is unproven. It never earns an inside label.
    membership=mh<=1/1024
    bounds=Bounds(x,box,policy)
    require(np.all(bounds.lo>=dom['lower']) and np.all(bounds.hi<=dom['upper']),'LOCAL_DOMAIN_EXIT')
    require(np.array_equal(x[0,0,:8],np.frombuffer(e.bytes('state_before'),dtype='<f8')[1:9]),'GRAPH_SOURCE_STATE')
    nh=policy['additional_hold_ns']//policy['dt_ns']; cache={}; cases=[]; branches=[]; prefixes=[]
    for prefix in range(247):
        pf=[]
        for j in range(prefix,min(246,prefix+1)+1):
            pair=[]
            for off in (0,1):
                if (j,off) not in cache:
                    arm=bounds.dwell(j,off,True); finger=bounds.dwell(j,off,False)
                    require(arm is not None and finger is not None,'NO_CONTIGUOUS_DWELL')
                    hs=max(arm,finger)+1; he=hs+nh
                    require(he<x.shape[1] and bounds.hold(j,hs,he),'INITIAL_HOLD')
                    ends=None
                    for a in range(hs,x.shape[1]-nh):
                        b=a+nh
                        if not membership[j,a:b+1].all() or not bounds.hold(j,a,b):continue
                        drift=np.maximum(abs(bounds.lo[j,hs-1:b+1]-bounds.hi[j,hs-1]),abs(bounds.hi[j,hs-1:b+1]-bounds.lo[j,hs-1]))
                        if (np.nextafter(drift,np.inf).max(axis=0)<=policy['maximum_drift_by_axis']).all() and bounds.quiet_arm[j,hs:b].all() and bounds.quiet_finger[j,hs:b].all():
                            ends=b;break
                    require(ends is not None,'NO_CERTIFIED_TERMINAL_HOLD')
                    entry=np.flatnonzero(membership[j,off:])
                    cache[j,off]=dict(arm=arm,finger=finger,entry=int(entry[0])+off,hold_start=hs,original_end=he,terminal_end=ends,
                                      terminal_drift_by_axis=bounds.span(j,ends-nh,ends).tolist())
                item=dict(prefix=prefix,branch=len(branches),last_reference_row=j,offset=off,**cache[j,off])
                pair.append(item);cases.append(item)
            row=dict(prefix=prefix,branch=len(branches),last_reference_row=j,offsets=[0,1],
                     max_steps_from_freeze=max(a['terminal_end']-a['offset'] for a in pair))
            branches.append(row);pf.append(row)
        prefixes.append(dict(prefix=prefix,branches=[r['branch'] for r in pf],max_steps_from_freeze=max(r['max_steps_from_freeze'] for r in pf)))
    require((len(prefixes),len(branches),len(cases))==(247,493,986),'COVERAGE')
    output={'prefix_247':prefixes,'timing_493':branches,'inflight_986':cases}[stage]
    write_bytes(e.dest/'computed_rows.json',object_bytes(output))
    return dict(rows=len(output),counts=[247,493,986],graph_steps=x.shape[1],dt_ns=policy['dt_ns'],
                unresolved_terminal_holds=0,minimum_local_geometry_m=min(p['lower_m'] for p in lim),
                membership_unresolved_cells=int(((ml<=1/1024)&(~membership)).sum()),
                scope='finite graph row recomputation conditional on qualified new-model outward enclosures')
