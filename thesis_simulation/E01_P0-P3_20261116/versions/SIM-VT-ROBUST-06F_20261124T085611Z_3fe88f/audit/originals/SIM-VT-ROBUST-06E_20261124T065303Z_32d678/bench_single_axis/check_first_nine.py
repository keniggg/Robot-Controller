"""Verify the nine independently available records before receiving final P1/P2."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT/'controller_integration'))
from source06e import *
from bench_contract import independent_identities,compare_identity
def main():
    ids=independent_identities();b=read(source(C,'geometry_binding/binding.json'))
    w=read(ROOT/'wallclock_watchdog/receipt.json')
    known=dict(model_hash=b['model_hash'],scene_hash=b['scene_hash'],initial_state_hash=b['source_state_hash'],
       equilibrium_hash=b['equilibrium_hash'],local_domain_hash=b['local_domain_hash'],bench_path_hash=b['path_hash'],
       controller_hash=b['controller_hash'],stop_owner_hash=b['controller_files']['stop_owner.py'],watchdog_hash=w['watchdog_sha256'])
    r=compare_identity(known,ids)
    if len(ids)!=9 or not r['consistent']:raise RuntimeError(r)
    if '--archive' in sys.argv:stamp('bench_single_axis/nine_identity_receipt.json',dict(actual=ids,source_consistency=r,
       verified=9,pending='final selected terminal proof',physical_motion_permitted=False))
    print('9 independently available identity digests verified')
if __name__=='__main__':main()
