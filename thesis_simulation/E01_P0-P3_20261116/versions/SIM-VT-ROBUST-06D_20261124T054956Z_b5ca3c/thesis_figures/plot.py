"""Rebuild all ten archived-data figures offline using their compact numerical sources."""
from pathlib import Path
import hashlib,json,os,tempfile
import numpy as np
P=Path(__file__).resolve().parent
cache=tempfile.TemporaryDirectory(dir=P)
os.environ['MPLCONFIGDIR']=cache.name
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt, font_manager as fm
from matplotlib.patches import FancyBboxPatch
font=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
if font.exists():plt.rcParams['font.family']=fm.FontProperties(fname=str(font)).get_name()
plt.rcParams.update({'axes.spines.right':False,'axes.spines.top':False,'axes.unicode_minus':False,'pdf.fonttype':42,'font.size':10,'figure.facecolor':'white'})
ink='#173a51';blue='#26788a';gold='#a55c1d';red='#9c4147';gray='#61747e'
rows=[]
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def data(n):
    return json.loads((P/'numerical_sources'/('F%02d.json'%n)).read_text())['values']
def save(f,n,title,note):
    ident='F%02d'%n
    f.suptitle(title,x=.055,y=.965,ha='left',fontsize=16,fontweight='bold',color=ink)
    f.text(.057,.035,note,color='#425863',fontsize=9,va='bottom')
    f.subplots_adjust(left=.11,right=.96,top=.81,bottom=.21,wspace=.27,hspace=.38)
    files=['plot.py','extract.py',f'numerical_sources/{ident}.json']
    if n==2:files.append('numerical_sources/F02_crop.npz')
    for ext in ('png','pdf'):
        fn=f'{ext}/{ident}.{ext}'
        f.savefig(P/fn,format=ext,dpi=145,bbox_inches=None,metadata={'Creator':'06D archived-evidence plots'})
        files.append(fn)
    rows.append(dict(id=ident,title=title,caption=note,files={v:sha(P/v) for v in files}))
    plt.close(f)
def nodes(ax,items,edges):
    ax.set(xlim=(0,1),ylim=(0,1));ax.axis('off')
    for i,j in edges:
        x,y,*_=items[i];a,b,*_=items[j]
        ax.annotate('',xy=(a,b),xytext=(x,y),arrowprops=dict(arrowstyle='-|>',linewidth=1.4,color=gray,shrinkA=29,shrinkB=29))
    for x,y,t,color in items:
        ax.text(x,y,t,ha='center',va='center',fontsize=10,color=ink,bbox=dict(boxstyle='round,pad=.55',fc=color,ec='#b4c4c8',lw=1))
pale='#e1eff0';light='#edf2f6';warm='#f7e9dc'
d=data(1);f,ax=plt.subplots(figsize=(9,4.4))
nodes(ax,[(.11,.78,'腕部 RGB-D\n%d 次曝光'%d['exposures'],pale),(.39,.78,'冻结 YOLO / 跟踪\n%d 次合法锚点'%d['anchors'],light),(.67,.78,'M3 区域恢复\nQ1 / Q2 质量门',light),(.12,.21,'仿真接触响应\n抽象触觉生产者',warm),(.42,.21,'双侧触觉交付\n%d 份样本'%d['tactile'],warm),(.85,.38,'因果消费\n%d 个决策边界'%d['decisions'],pale)],[(0,1),(1,2),(2,5),(3,4),(4,5)])
save(f,1,'腕部视觉与抽象触觉如何到达决策端','M3-ONLINE 的一次历史运行。曝光、锚点、触觉交付和决策使用各自的分母。')
d=data(2);f,axs=plt.subplots(2,3,figsize=(9.3,6))
with np.load(P/'numerical_sources/F02_crop.npz') as z:
 for ax,k,lab in zip(axs.ravel(),['rgb','base','appearance','geometry','m3','truth'],['原 RGB，裁切展示','M0 · 基础跟踪','外观支持','局部几何支持','M3 · 基础与双支持扩张','独立可见监督 · 评分']):
    ax.imshow(z[k],cmap=None if k=='rgb' else 'gray',interpolation='nearest');ax.set_title(lab,fontsize=10);ax.axis('off')
save(f,2,'同一接触曝光中两种支持的空间分工','M3-ONLINE / V1 / f1000。独立监督只用于评分。该帧新覆盖 1,441 个目标像素，新增误覆盖 0。')
d=data(3);f,ax=plt.subplots(figsize=(8.2,4.8));order=['VALID','UNKNOWN','REJECTED']
coords={order[0]:(.5,.80),order[1]:(.17,.18),order[2]:(.84,.18)}
ax.set(xlim=(-.05,1.05),ylim=(-.12,1.12));ax.axis('off')
for a,b,count in d['transition_counts']:
    if a==b:continue
    x,y=coords[a];u,v=coords[b]
    ax.annotate('',xy=(u,v),xytext=(x,y),arrowprops=dict(arrowstyle='-|>',color=gray,shrinkA=28,shrinkB=28,connectionstyle='arc3,rad=.20'))
    off=1 if a=='VALID' else -1
    ax.text((x+u)/2+off*.055,(y+v)/2,str(count),ha='center',color=ink)
for st,(x,y) in coords.items():
    same=next(c for a,b,c in d['transition_counts'] if a==b==st)
    ax.text(x,y,f"{st}\n{d['q2_counts'][st]} 次曝光\n{same} 次同态延续",ha='center',va='center',bbox=dict(boxstyle='round,pad=.46',fc=pale if st=='VALID' else warm,ec='#b0bfc3'))
save(f,3,'重新入画工况中实际发生的 Q2 状态转移','M3-REAPPEAR 的 V1/M3，1,424 个原曝光、1,423 个相邻转移。箭头标记观察次数。')
d=data(4);f,axs=plt.subplots(3,1,sharex=True,figsize=(8.8,5.4))
for ax,(key,v) in zip(axs,d.items()):
    for t,ok in zip(v['exposure'],v['valid']):ax.scatter(t,.7,marker='o' if ok else 'x',s=20,c=blue if ok else red)
    ax.vlines(v['delivered_nonzero'],.05,.28,color=gold,lw=.7)
    for lo,hi in v['intervals']:ax.plot([lo,hi],[.45,.45],color=blue,lw=4)
    ax.axvline(0,ls=':',c=gray);ax.set(ylim=(0,1),yticks=[],ylabel={'on':'ONLINE','in':'INDEP','re':'REAPPEAR'}[key]);ax.grid(axis='x',alpha=.15)
axs[-1].set_xlabel('距该来源首次受守卫夹指接触的仿真时间 (s)')
save(f,4,'接触曝光、非零触觉与实际消费的共观测区间','圆点为合格曝光，叉号为未合格，短竖线为有效非零触觉交付；粗线只表示合格决策的连续区间。')
d=data(5);f,(ax,camera)=plt.subplots(1,2,figsize=(10.2,4.8),gridspec_kw={'width_ratios':[1.7,1]});t=np.array(d['seconds']);t-=t[0];q=np.array(d['qrad']);diff=(q-q[0])*1000.
for j in range(6):ax.plot(t,diff[:,j],label='J%d'%(j+1),lw=1.55)
for k,nam in zip(d['knots'],['A','W','B']):
 i=d['indices'].index(k);ax.axvline(t[i],ls=':',color=gray,alpha=.7)
 ax.text(t[i],1.01,nam,transform=ax.get_xaxis_transform(),ha='center',weight='bold',color=ink)
ax.set(xlabel='从 A 离开的轨迹参考时间 (s)',ylabel='相对 A 的关节角 (mrad)');ax.legend(ncol=6,fontsize=8,loc='lower center');ax.grid(alpha=.13)
camera.scatter([1000*float(r['work_distance_m']) for r in d['camera']],[100*float(r['frustum_fraction']) for r in d['camera']],color=blue)
for r in d['camera']:camera.annotate(r['state'],(1000*float(r['work_distance_m']),100*float(r['frustum_fraction'])),xytext=(4,4),textcoords='offset points')
camera.set(xlabel='光心至目标距离 (mm)',ylabel='完整投影入画率 (%)',ylim=(0,105),xlim=(110,207));camera.grid(alpha=.13)
save(f,5,'方法 B 的三观察构型及六轴过渡轨迹','原 37,617 行冻结参考中的 A—W—B 段。每 25 行显示一个参考，并保留三处精确节点；未执行该轨迹。')
d=data(6);f,axs=plt.subplots(1,2,figsize=(8.7,4.25),gridspec_kw={'width_ratios':[2,1]})
for ax,ix,unit in [(axs[0],range(6),'mrad'),(axs[1],range(6,8),'mm')]:
 for j,i in enumerate(ix):
    ax.plot([d['lo'][i]*1000,d['hi'][i]*1000],[j,j],c=blue,lw=5,solid_capstyle='round');ax.plot(0,j,'o',c=gold,ms=4)
 ax.axvline(0,ls=':',c=gray);ax.set_yticks(range(len(ix)));ax.set_yticklabels([d['axes'][i].replace('_finger','') for i in ix]);ax.set_xlabel('相对新锚点的坐标差 ('+unit+')');ax.set_ylim(-.65,len(ix)-.35)
save(f,6,'局部台架的八维联合位置域','06C 中 85 个配对的连续净距下界为 43.488100 mm。两侧滑轨使用独立坐标；长度单位单列。')
d=data(7);f,axs=plt.subplots(1,3,figsize=(12.2,4.5));a=sorted(d['rows'],key=lambda r:r[2]);x=np.arange(len(a))+1
for ax,idx,lab in [(axs[0],1,'后继范数上界 / 半径'),(axs[1],2,'余项下界 / 充分界')]:
 ax.axhline(1,color=gray,ls='--');ax.scatter(x,[r[idx] for r in a],c=[red if r[2]>1 else blue for r in a],s=19);ax.set(xlabel='见证点序号',ylabel=lab)
axs[1].set_yscale('log')
cand=d['candidates'];axs[2].barh(np.arange(len(cand)),[int(r['latest_suffix'])*2 for r in cand],color=[gray]*4+[blue]);axs[2].set_yticks(np.arange(len(cand)));axs[2].set_yticklabels(['原始','折扣','半径 1/2','半径 1/4','速度/漂移缩放'],fontsize=8);axs[2].set_xlabel('最迟入集 (ms)');axs[2].invert_yaxis()
save(f,7,'终端候选的方向性检验与五种设计的有限入集','前两图为 06C 的 26 个见证；右图为 06D 的 247 个真实参考行。入集与全集合后继包含分开核验。')
d=data(8);f,ax=plt.subplots(figsize=(8.7,4.3));y=np.array(d['steps'])*d['dt']*1e3;ax.plot(d['index'],y,color=gray,lw=1.4,label='06C 原椭球');ax.plot(d['index'],np.asarray(d['new_steps'])*2,color=blue,lw=1.7,label='06D 速度与漂移缩放椭球');ax.legend()
ax.axhline(y.max(),ls=':',c=gold);ax.set(xlabel='最后接受的参考行',ylabel='进入候选集的数学时间 (ms)',xlim=(0,246),ylim=(-5,305));ax.grid(alpha=.14)
save(f,8,'247 个停止前缀到达两种候选椭球的时间','冻结时已入集为 39 行（06C）与 176 行（06D），最迟时间为 284 ms 和 64 ms。横轴为同一路径的相关前缀。')
d=data(9);f,ax=plt.subplots(figsize=(9.4,5.0))
nodes(ax,[(.11,.81,'RUNNING',light),(.42,.81,'请求 → 锁存',pale),(.79,.81,'八路冻结\n旧票据失效',pale),(.79,.30,'减速与反馈\n六轴 + 双指',warm),(.42,.30,'内部 ALL_SETTLED\n随后 HOLDING',light),(.11,.30,'保持结束\n外层验收',pale),(.65,.04,'异常 → FAULT',warm)],[(0,1),(1,2),(2,3),(3,4),(4,5),(3,6),(4,6)])
save(f,9,'八路唯一参考所有者的停止状态机','06C 空策略的 493 个顺序均进入故障。06D 按 200 ms 驻留及附加 200 ms 保持，986 个数学子情况满足有限诊断。')
d=data(10);f,axs=plt.subplots(1,2,figsize=(9.6,4.8),gridspec_kw={'width_ratios':[1,1.25]});names=['CONTACT','ONLINE','INDEP','REAPPEAR'];ok=[z['usable'] for z in d.values()]
axs[0].barh(np.arange(4),[13]*4,color='#dde7e8');axs[0].barh(np.arange(4),ok,color=blue)
for j,k in enumerate(ok):axs[0].text(k+.2,j,f'{k}/13',va='center',fontsize=9)
axs[0].set(yticks=np.arange(4),yticklabels=names,xlim=(0,17),xlabel='接触采样且消费合格的唯一曝光');axs[0].invert_yaxis()
nodes(axs[1],[(.48,.87,'图像与抽象触觉\n4 条运行 / 3 个来源',pale),(.48,.52,'方法 B 冻结参考\n名义双指的连续几何',light),(.48,.16,'局部台架离散证明\n有限到达 / 终端资格',warm)],[])
save(f,10,'第一阶段证据地图与不可合并的分母','左图的 CONTACT 与 ONLINE 共享初始化谱系。06D 含终端不变性的完整覆盖为 0/247 前缀；I 与墙钟最坏界 N 仍阻断，积分预算 0 步。')
(P/'figure_manifest.json').write_text(json.dumps(rows,indent=2,ensure_ascii=False))
print('10 PNG, 10 PDF, 10 linked numerical sources')
