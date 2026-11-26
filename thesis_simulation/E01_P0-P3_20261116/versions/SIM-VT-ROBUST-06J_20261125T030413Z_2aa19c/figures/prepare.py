"""Create numerical figure sources from sealed records and the 06J matrices."""
import csv
import hashlib
import json
from pathlib import Path
R=Path(__file__).resolve().parents[1]
OUT=R/'figures/numerical_sources'
def j(p):return json.loads((R/p).read_bytes())
def c(p):
    with (R/p).open(encoding='utf-8-sig',newline='') as f:return list(csv.DictReader(f))
def h(p):return hashlib.sha256((R/p).read_bytes()).hexdigest()
def save(name,refs,**contents):
    contents['sources']={p:h(p) for p in refs}
    (OUT/(name+'.json')).write_text(json.dumps(contents,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
def main():
    OUT.mkdir(parents=True,exist_ok=True)
    hp='historical_mjb_identity.json';wp='windows_external_search_receipt.json';old=j(hp);w=j(wp)
    sc=w['historical_windows_coverage']
    save('01_recovery_scope',[hp,wp],kind='scope',title='原件恢复证据的范围',rows=[
      ['06A 历史回执',str(len(old['four_archived_receipts']))+' 份','保存摘要，原件大小未知'],
      ['06I · Ubuntu SSD',f"{old['inherited_search_counts']['loose_files']:,} 个普通文件",'复用封存回执，精确命中 0'],
      ['Windows · 指定交接包',f"{sc['outer_archives']} 个外层 + {sc['named_nested_archives']} 个嵌套",f"{sc['central_entries_sum']:,} 条记录，精确命中 0"],
      ['Windows 其余登记位置','本机不可访问','未核验，匹配数未知']],
      note='各行分母不同。Ubuntu 与 Windows 间可能存在相同的交接包，不能相加为独立文件数。')
    mp='model_sources/static_audit_receipt.json';m=j(mp)
    keys=['must_check','archived_SRDF_disable_collisions','stationary_environment_pair','fixed_base_to_its_mount']
    save('02_collision_roster',[mp],kind='geometry',title='冻结单轴台架的碰撞几何',names=['必须检查','SRDF 装配排除','固定环境之间','基座与安装板'],
         values=[m['pair_classes'][k] for k in keys],solids=m['active_geometry'],total=m['pair_count'],
         note='几何分类来自冻结模型和配对规则。新模型的 FCL 查询数为 0，尚无新的碰撞净距。')
    rp='bench_evidence/reference_247.csv';bp='bench_evidence/bench_binding.json';r=c(rp);b=j(bp)['reference']
    save('03_joint_reference',[rp,bp],kind='reference',title='封存的 J1 单轴参考',time_s=[float(x['time_s']) for x in r],
         j1_rad=[float(x['q1_rad']) for x in r],left_ref_m=[float(x['left_m']) for x in r],right_ref_m=[float(x['right_m']) for x in r],
         note='247 行参考跨越 246 个间隔。其他七路参考固定；图中没有本轮执行反馈。')
    cp='certificate_rebinding_matrix.csv';g=c(cp)
    save('04_certificate_scope',[cp],kind='cert',title='更换模型身份后的证书处置',rows=[{'id':int(r['编号']),'label':r['审查对象'],'status':r['classification']} for r in g],
        note='每项的适用范围、冻结来源、验收条件及停止判据见证书重绑定矩阵。')
if __name__=='__main__':main()
