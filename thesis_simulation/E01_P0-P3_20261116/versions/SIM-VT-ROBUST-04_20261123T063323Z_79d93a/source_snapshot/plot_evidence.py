"""Plot observed counts and independently reread historical coverage. No robotics API."""
import csv, hashlib, json, os
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties, findfont
import numpy as np

R=Path(__file__).resolve().parents[1]
F=R/'figures'
font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if Path(font.get_file()).is_file(): plt.rcParams['font.family']=font.get_name()
plt.rcParams.update({'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False,'pdf.fonttype':42,'xtick.labelsize':10,'ytick.labelsize':10})
def j(path):return json.loads((R/path).read_bytes())
def sha(path):return hashlib.sha256((R/path).read_bytes()).hexdigest()
items=[]
def save(fig,name,data,refs):
    n='figures/numerical_sources/'+name+'.json'
    (R/n).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    pdf='figures/thesis_pdf/'+name+'.pdf'
    png='figures/thesis_png/'+name+'.png'
    fig.savefig(R/png,dpi=180,bbox_inches='tight',facecolor='white')
    fig.savefig(R/pdf,bbox_inches='tight',facecolor='white')
    plt.close(fig)
    inputs=refs+[n,'source_snapshot/plot_evidence.py']
    items.append({'figure':name,'numerical_source':n,'script':'source_snapshot/plot_evidence.py','files':{p:sha(p) for p in inputs+[pdf,png]}})
c=j('results/zero_motion_receipt.json')['counts']
labels=['隔离检查','完整状态调用尝试','成功返回','源起点与 A/W/B 查询','物理积分']
vals=[sum(j('restored_state/p1_isolation_before_restore.json')['checks'].values()),c['python_mj_setState_attempts'],c['successful_mj_setState_returns'],c['new_fcl_queries'],c['mj_step']]
fig,ax=plt.subplots(figsize=(7.4,3.3))
ax.barh(range(5),vals,color=['#215b6a','#b77627','#777777','#777777','#777777'],height=.58)
ax.set_yticks(range(5));ax.set_yticklabels(labels);ax.invert_yaxis();ax.set_xlim(0,11);ax.set_xticks([0,2,4,6,8,10]);ax.set_xlabel('实际项数或调用次数');ax.set_title('01   完整状态导入止于参数绑定',loc='left',fontweight='bold')
for i,v in enumerate(vals):ax.text(v+.16,i,str(v),va='center')
ax.grid(axis='x',alpha=.14);ax.set_axisbelow(True);fig.tight_layout()
save(fig,'F01_restore',dict(labels=labels,values=vals,committed_ctrl_scalars=0),['results/zero_motion_receipt.json','restored_state/p1_isolation_before_restore.json','isolation/child.log'])
v=j('certificate_binding/coverage.json')
a=v['raw_trace_exceedances']
fig,ax=plt.subplots(figsize=(7.4,3.4))
names=['左指','右指','至少一侧'];outside=[x['outside_source_box'] for x in a];inside=[x['inside'] for x in a]
ax.barh(range(3),outside,color='#b96837',label='超出源偏移范围',height=.56)
ax.barh(range(3),inside,left=outside,color='#d8e5e7',label='在范围内',height=.56)
for i,k in enumerate(outside):ax.text(k/2,i,format(k,','),color='white',va='center',ha='center')
ax.set_yticks(range(3));ax.set_yticklabels(names);ax.invert_yaxis();ax.set_xlabel('旧轨迹物理步数（同一条 OBSPOSE-03 轨迹）');ax.set_title('02   实测双指偏移对条件证书的覆盖限制',loc='left',fontweight='bold')
ax.legend(loc='lower center',bbox_to_anchor=(.5,-.56),frameon=False,ncol=2);ax.set_xlim(0,22835)
fig.tight_layout()
save(fig,'F02_finger_scope',dict(series=a,domain_m=v['small_box_m'],nominal_lower_bound_mm=v['fixed_finger_box_mm']['world'],conditional_lower_bound_mm=v['conditioned_box_mm']['world']),['certificate_binding/coverage.json','certificate_binding/old_source_finger_counts.csv','certificate_binding/proof_sources.csv'])
(F/'figure_manifest.json').write_text(json.dumps(items,indent=2,ensure_ascii=False)+'\n')
