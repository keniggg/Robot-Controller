"""Seal the readback of the requested products before independently packing both archives."""
from research_io import *
from PIL import Image
def identity(p):return dict(path=p.relative_to(D).as_posix(),bytes=p.stat().st_size,sha256=sha(p))
def main():
    figures=[];sources=sorted((D/'figures/numerical_sources').glob('*_lineage.json'))
    assert len(sources)==6
    titles=['原路径两类 FCL 碰撞反例','三种过渡方案的关节路径','完整路径联合误差盒沿程下界','Link8 与 carton、工作台的分项裕量','64 个角点与已知内部误差的直接查询','连续细分证书与净距分辨率']
    md=['# 论文图与数值追溯','','图 1、图 5 的直接值来自原生 FCL 查询。图 3、图 4、图 6 给出能覆盖区间的计算下界。图 2 仅绘制关节参考。所有坐标与时间来自离线几何设计。','','|图|题目|输出|数值与处理|','|---:|---|---|---|']
    for i,p in enumerate(sources,1):
        r=read(p);assert p.name.startswith('F%d_'%i)
        for o in [r['numerical'],r['script'],r['style'],*r['outputs'],*r['sources']]:
            target=D/o['path'];assert target.stat().st_size==o['bytes'] and sha(target)==o['sha256'],target
        a,b=[o['path'] for o in r['outputs']]
        with Image.open(D/a) as im:assert im.format=='PNG' and min(im.size)>680;im.verify()
        assert (D/b).read_bytes().startswith(b'%PDF-')
        figures.append(dict(number=i,title=titles[i-1],inputs_and_products=r,lineage=identity(p)))
        md.append('| %d | %s | [PNG](../%s) · [PDF](../%s) | [CSV](../%s) · [脚本](../%s) |'%(i,titles[i-1],a,b,r['numerical']['path'],r['script']['path']))
    write(D/'figures/figure_manifest.json',figures)
    (D/'reports/图表清单.md').write_text('\n'.join(md)+'\n')
    dec=read(D/'results/decision.json');assert not dec['physical_permission'] and dec['M0_M6']=='HOLD'
    checks=rows(D/'results/acceptance.csv');assert len(checks)==14 and len(set(x['item'] for x in checks))==14
    raw=rows(D/'audit/parent_readback.csv')
    for r in raw:assert Path(r['path']).is_file() and sha(Path(r['path']))==r['sha256']
    products=[]
    for pattern in ['reports/*.md','results/decision.json','results/full_bounds_by_set.csv','results/acceptance.csv','results/observation_waypoint_cover.json','results/baseline_path.json','results/design_validation.json','results/historical_rate_error.csv','configs/final_selection.json','configs/design_protocol.json','configs/frozen_sources_fixed_AB.json','error_sets/*','candidate_paths/legs.json','candidate_paths/*/trajectory.npz','collision_analysis/certificate_comparison.csv','collision_analysis/station_profile_final.csv','continuous_certificates/final_path_binding.json','continuous_certificates/all_methods_summary.json','continuous_certificates/common_tighter/independent_verification.json','continuous_certificates/common_tighter/isolated/result.json','collision_analysis/precision_frontier_?.json','audit/frontier_?.json','audit/independent_both_methods.json','audit/parent_readback.csv','figures/figure_manifest.json']:
        selected=sorted(p for p in D.glob(pattern) if p.is_file());assert selected,pattern
        products.extend(selected)
    for n,m in dec['methods'].items():
        w=read(D/'audit'/('frontier_'+n+'.json'));primary=read(D/'collision_analysis'/('precision_frontier_'+n+'.json'))
        assert w['recomputed_winning_seed_for_every_residual_cell'] and abs(w['world_lower_m']-primary['lower_m'][0])<2e-14
        assert m['positive_unresolved']==0 and m['whole_box_lower_m']>0 and m['sample_upper_m']>m['whole_box_lower_m']
    write(D/'experiment_manifest.json',dict(study=D.name,frozen_parent=R.name,verified_parent_entries=len(raw),parent_sha_index=sha(R/'SHA256SUMS'),report='reports/SIM-VT-ROBUST-02_中文总报告.md',mode='simulation-derived / offline robust path design / no physical execution',scene='original measured-camera A model + frozen carton + finite support + original ACM',historical_independent_physical_sources=1,preferred_candidate=dec['preferred_candidate'],M0_M6='HOLD',verified_figures=6,new_execution_counts=dec['new_execution_counts'],sealed_products=[identity(p) for p in sorted(set(products))]))
    print('Verified',len(raw),'input entries,',len(set(products)),'study products,',len(figures),'plots and',len(checks),'acceptance items.')
if __name__=='__main__':main()
