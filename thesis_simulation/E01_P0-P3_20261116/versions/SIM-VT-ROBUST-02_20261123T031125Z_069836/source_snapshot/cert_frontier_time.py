"""Map every positive but below-precision frontier cell onto the final absolute time and 2-ms fractional row."""
import csv,gzip,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from cert_bind import time_fraction
from cert_source import *
def run():
    plan=read(D/'candidate_paths/legs.json')['candidates']
    out=OUT/'final_leaf_times';out.mkdir(exist_ok=True)
    for name in 'AB':
        src=D/'collision_analysis'/('precision_frontier_'+name+'.csv.gz')
        if not src.exists():continue
        p=plan[name]
        with gzip.open(src,'rt') as f,gzip.open(out/('precision_'+name+'_resolved_frontier.csv.gz'),'xt') as g:
            rd=csv.DictReader(f);wr=csv.writer(g);wr.writerow(['leg','v_lo','v_hi','error_cell','final_complete_time_lo_s','final_complete_time_hi_s','final_reference_index_lo','final_reference_index_hi','resolved_world_lower_m'])
            for r in rd:
                j=int(r['leg']);a=p['leg_global_index'][j]['begin_index'];T=p['durations_s'][j];u=a*.002+time_fraction(float(r['v_lo']))*T;v=a*.002+time_fraction(float(r['v_hi']))*T
                wr.writerow([j,r['v_lo'],r['v_hi'],r['error_cell'],u,v,u/.002,v/.002,r['applied_lower_world_m']])
if __name__=='__main__':run()

