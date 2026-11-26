"""Descriptive rate/error relationship on the only observed physical trace."""
from research_io import *
import numpy as np

def main():
    f=T/'tracking/joint_feedback.npz'
    sealed={r['path']:r['sha256'] for r in rows(D/'audit/parent_readback.csv')}
    assert sha(f)==sealed[str(f)]
    with np.load(f,allow_pickle=False) as z:
        e=z['q_native'][1:,:6]-z['ctrl'][1:,:6]
        assert np.array_equal(e,z['error'][1:,:6])
        rates=[z[key][1:,:6] for key in ('v_ref','a_ref')]
        phase=z['phase'][1:]; step=z['local_step'][1:]
    with np.load(R/'error_sets/sets.npz') as z:assert np.array_equal(e,z['e6'])
    output=[]; bins=[]
    for name in ['TRACE',*dict.fromkeys(phase)]:
        mask=np.ones(len(step),bool) if name=='TRACE' else phase==name
        for j in range(6):
            for k,unit,v in zip(('reference_speed','reference_acceleration'),('rad/s','rad/s2'),rates):
                ok=mask & np.isfinite(v[:,j]); u=np.abs(v[ok,j]); y=abs(e[ok,j])*1000
                corr=None if np.ptp(u)==0 or np.ptp(y)==0 else float(np.corrcoef(u,y)[0,1])
                cuts=np.quantile(u,[.25,.50,.75])
                for b in range(4):
                    idx=np.searchsorted(cuts,u,side='left')==b
                    if np.any(idx):
                        bins.append([name,j+1,k,b+1,int(sum(idx)),float(u[idx].min()),float(u[idx].max()),float(np.median(y[idx])),float(np.max(y[idx]))])
                output.append([name,j+1,k,unit,int(ok.sum()),u.min(),u.max(),float(np.median(y)),float(y.max()),corr])
    table(D/'results/historical_rate_error.csv',['phase','joint','rate','rate_unit','finite_samples','min_absolute_rate','max_absolute_rate','median_absolute_error_mrad','max_absolute_error_mrad','pearson_absolute_rate_and_error'],output)
    table(D/'results/historical_rate_quartiles.csv',['phase','joint','rate','within_phase_quartile','n','observed_rate_lo','observed_rate_hi','median_error_mrad','max_error_mrad'],bins)
    chosen=[r for r in output if r[0]=='move_A' and r[1] in (2,3)]
    md=['# 单条物理轨迹中的参考速度、参考加速度与跟踪误差','','本表对 OBSPOSE-03 同一物理源组的 22,835 个同步误差作分阶段描述。误差为同一步实际角度减去已施加的关节参考。归档参考速度、加速度由相邻参考按 2 ms 后向差分得到。首个加速度差分缺少合法前样本，保留缺测。绝对值的 Pearson 相关系数仅描述该段随时间的共同变化。分位表保留各分层的实际样本数与误差范围。','','|阶段|关节|参考量|有效步数|最大绝对参考量|误差绝对值中位数 mrad|相关系数|','|---|---:|---|---:|---:|---:|---:|']
    for n,j,k,unit,N,lo,hi,med,worst,cor in chosen:md.append('| %s | %d | %s | %d | %.6g %s | %.3f | %.3f |'%(n,j,k,N,hi,unit,med,cor))
    md+=['','历史执行在 move_A 中止，move_B 的实际反馈为零条。同一阶段的构型、重力载荷和伺服状态与速度一起变化。现有样本无法识别减速对跟踪误差的因果作用，也无法把误差按时间伸缩比例缩小。方法 C 对参考速度、加速度和加加速度的改变按解析时间参数单独报告。','', '[逐轴完整统计](../results/historical_rate_error.csv) · [分位样本数与误差](../results/historical_rate_quartiles.csv)']
    (D/'reports/历史速度加速度与跟踪误差.md').write_text('\n'.join(md)+'\n')
if __name__=='__main__':main()
