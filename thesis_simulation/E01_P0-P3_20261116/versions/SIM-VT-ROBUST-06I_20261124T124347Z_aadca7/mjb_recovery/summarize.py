"""Validate closure and consolidate counts without multiplying nested aliases."""
import csv,gzip,hashlib,json
from collections import Counter
from pathlib import Path
D=Path(__file__).resolve().parent;I=D.parent;V=I.parent;R=D/'resumed';F=D/'repaired';M=I/'mjb_provenance'
def get(p):return json.loads(p.read_bytes())
def rows(p):
    with gzip.open(p,'rt',newline='') as f:yield from csv.DictReader(f)
def out(p,j):p.write_text(json.dumps(j,indent=2,ensure_ascii=False)+'\n')
def main():
    raw=get(R/'scan_receipt.json');fix=get(F/'exception_closure.json');ex=get(D/'registered_runtime/receipt.json');prov=get(M/'evidence.json')
    target=raw['target_sha256'];assert fix['current_unresolved_exceptions']==0 and not ex['exceptions']
    matches=get(R/'matches.json')+get(F/'matches.json')+ex['exact_matches'];named=get(R/'candidates.json')+get(F/'candidates.json')+ex['mjb_candidates']
    parents=[next(V.glob(x+'*')) for x in raw['focus_prefixes']];groups={str(p):Counter() for p in parents}
    c=Counter();aliases={};unique={};similar=[];opaque=[]
    with (D/'zip_counts_by_source.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['archive_path','sha256','members_this_level','canonical_path','alias'])
        for base in [R,F]:
            for r in rows(base/'archives.csv.gz'):
                path=r['physical_or_virtual_archive'];h=r['sha256']
                if path in aliases:continue
                aliases[path]=h
                if not r['alias']:unique[h]=r
                if r['format']=='ZIP':
                    w.writerow([path,h,r['entries_at_this_level'],r['canonical_first_occurrence'],r['alias']])
                    c['zip_occurrences']+=1;c['zip_entry_occurrences_one_level']+=int(r['entries_at_this_level'])
    c['zip_unique']=sum(r['format']=='ZIP' for r in unique.values())
    c['zip_entries_unique_container']=sum(int(r['entries_at_this_level']) for r in unique.values() if r['format']=='ZIP')
    for base in [R,F]:
        for name in ['files','members']:
            for r in rows(base/(name+'.csv.gz')):
                p=r['loose_path'] if name=='files' else r['container_canonical_path']+'!'+r['member']
                fn=p.rsplit('!',1)[-1].rsplit('/',1)[-1].lower()
                c['loose_files' if name=='files' else 'member_records']+=1
                if r['full_sha256']:c['complete_sha256_objects']+=1
                if r['decision'] not in ('directory','tar_special_or_dir') and name=='members':c['read_regular_members']+=1
                if r['decision']=='directory' and name=='members':c['zip_directory_records']+=1
                if r['decision']=='tar_special_or_dir' and name=='members':c['tar_special_records']+=1
                if fn.endswith('.mjc') or fn.endswith(('.bin','.dat')) and any(s in fn for s in ('model','compiled','bench')):
                    similar.append(dict(path=p,sha256=r['full_sha256'],size=r['size'],first20=r['header_hex']))
                if fn.endswith(('.7z','.rar','.zst','.zstd','.lz4','.enc','.gpg')):opaque.append(p)
                p=p.split('!',1)[0]
                if p.startswith(str(V)+'/'):
                    g=str(V)+'/'+p[len(str(V))+1:].split('/',1)[0]
                    if g in groups:groups[g][name]+=1
    assert all(r['sha256'] and r['sha256']!=target for r in similar)
    for g,vals in groups.items():vals['directory_present']=Path(g).is_dir();vals['canonical_or_alias_containers']=sum(p.split('!',1)[0].startswith(g+'/') for p in aliases)
    c['directories']=sum(1 for _ in rows(R/'directories.csv.gz'));links=Counter(r['status'] for r in rows(R/'links.csv.gz'))
    groups_table=[dict(path=g,**v) for g,v in groups.items()]
    h=parents[-1];cfg=get(parents[0]/'models/stop_bench/scene_contract.json')
    role_paths=[('06-PREP工作台和资源',parents[0]/'models/stop_bench'),('06-PREP登记的母模型',Path(cfg['source_model']).parent),('06A内存序列化和回执',parents[1]/'controller_integration'),('06H冻结输入',h/'inputs'),('06H原生发布',h/'release_candidate/native'),('06H冻结运行库',Path(next(x['path'] for x in prov['sources'] if x['role']=='historical_library_identity')).parent),('项目外对应运行时',Path(ex['runtime_root']))]
    registry=[dict(role=n,path=str(p),exists=p.is_dir(),scope='registered_runtime/' if str(p)==ex['runtime_root'] else 'resumed/ and repaired/') for n,p in role_paths]
    out(D/'registered_locations.json',dict(focused_groups=groups_table,registered_model_and_runtime_locations=registry));out(D/'binary_name_neighbors.json',similar);out(D/'opaque_named_formats.json',opaque)
    hist={'partial_gzip_ignored':[dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),size=p.stat().st_size) for p in sorted(D.glob('*.csv.gz'))], 'first_resumed_read_exceptions':raw['exceptions'],'repaired':fix}
    bkup=get(M/'backup_locations.json')
    final=dict(status='MISSING_IN_SEARCHED_SCOPE' if not matches else 'RECOVERED',target_path='inputs/frozen_stop_bench.mjb',target_sha256=target,exact_matches=len(matches),same_name_matches=sum(x['path'].lower().endswith('frozen_stop_bench.mjb') for x in named),mjb_named_or_magic_candidates=len(named),similar_binary_named_occurrences=len(similar),similar_binary_distinct_sha256=len({x['sha256'] for x in similar}),unresolved_read_exceptions=0,ssd_counters=dict(c),distinct_container_counts_by_format=dict(Counter(x['format'] for x in unique.values())),link_classification=dict(links),opaque_named_formats_count=len(opaque),registered_runtime=ex,backup_locations_count=len(bkup['locations']),backup_filename_candidates=len(bkup['candidate_files']),interrupted_pass=hist,focus_parent_versions=groups_table,model_loads=0,simulator_entry_calls=0,required_external_input={'filename':'frozen_stop_bench.mjb','sha256':target,'format':'original binary bytes; size not independently archived'},limits=['No claim about unmounted, off-machine, arbitrary encrypted or undocumented packed storage. Outside focus items were screened by file header.','Container aliases are recorded by full SHA256. Member counts do not multiply descendants by alias path.','Secondary backup locations searched by name, registered project runtime received byte reads.'],sources={'directories':'resumed/directories.csv.gz','files':'resumed/files.csv.gz','archive_members':['resumed/members.csv.gz','repaired/members.csv.gz'],'containers':'zip_counts_by_source.csv','proximate_files':'binary_name_neighbors.json','registry':'registered_locations.json','backups':'../mjb_provenance/backup_locations.json','source_evidence':'../mjb_provenance/evidence.json','exception_closure':'repaired/exception_closure.json','repair_map':'repaired/recovery_sources.csv','external_runtime':'registered_runtime/receipt.json','git':'registered_runtime/git_objects.csv'})
    out(D/'final_receipt.json',final)
    group_table='\n'.join(f"| {p.name} | {groups[str(p)]['files']:,} | {groups[str(p)]['members']:,} |" for p in parents)
    loc='\n'.join(f"- {x['role']}：{x['path']}" for x in registry)
    txt=f"""# 冻结 MJB 精确检索与来源链

本轮在指定范围内找到 **{len(matches)}** 份匹配原件。恢复需要历史文件 inputs/frozen_stop_bench.mjb，其 SHA-256 为 {target}。已核验摘要未独立记录原始长度。MJB 加载和最终 ELF 原生预检缺少输入。

## 来源

06A 的 controller_integration/native_port.py 在 compiled_hash 中分配 uint8 缓冲区，调用 mj_saveModel(m,None,buf)，然后对缓冲区字节取 SHA-256。四份 static_*/result.json 记录相同的 compiled_mjb_sha256。06H 资格回执指向其中一份原记录，已核对其文件哈希。本轮仅作源码阅读。这些证据能追溯摘要，无法证明缓冲区是否曾保存到磁盘，也无法确定外部副本是否存在。十项来源路径、字段和实测哈希见 evidence.json。

## 搜索分母

SSD 大论文目录下检查 {c['directories']:,} 个目录、{c['loose_files']:,} 个磁盘普通文件路径。按容器完整 SHA-256 去重后，{c['zip_unique']:,} 个 ZIP（含 NPZ）共有 {c['zip_entries_unique_container']:,} 条目录记录；各支持容器合计实际读出 {c['read_regular_members']:,} 个普通成员。各物理及嵌套路径和重复容器映射见 mjb_recovery/zip_counts_by_source.csv。扫描支持 ZIP/NPZ、TAR、GZIP、BZIP2 和 XZ。全部普通条目读取前缀以识别已知 MJB 魔数，重点条目、容器和疑似 MJB 做完整 SHA-256。对 ZIP 的每个别名路径只计其直接成员时，共有 {c['zip_entry_occurrences_one_level']:,} 条记录。

| 重点父版本 | 普通磁盘文件路径数 | 首次展开在该路径下的成员记录数 |
|---|---:|---:|
{group_table}

同名或同魔数条目 {len(named)}。相近二进制名称 model_a.dat 与 model_d.dat 合计 {len(similar)} 项，对应 {final['similar_binary_distinct_sha256']} 种其他 SHA-256，逐条见 binary_name_neighbors.json。额外读取工作树运行时副本的 {ex['runtime_counters']['loose_files']} 个磁盘文件，并对论文项目 Git 历史 {ex['git_objects']} 个对象计算了完整 SHA-256。外部定点备份、目录或索引共核查 {len(bkup['locations'])} 处，各路径的存在性、搜索方式和匹配条目见 backup_locations.json。

{loc}

## 重启与覆盖核验

暂停前留存的五个 gzip 原样保留。此次完整磁盘检索的初次嵌套读取出现 {raw['exceptions']:,} 条 Python 流接口异常，均集中在 {fix['resolved_container_count']:,} 个容器。重新核对磁盘副本与嵌套容器的完整哈希后，按成员全路径和出现次数完成补读，未决异常 0。两次成员明细、异常映射和最终核验共同组成完整结果。

未挂载介质、Windows 私有备份、任意加密或自定义嵌入载荷属于证据边界。另列未展开格式后缀命中 {len(opaque)} 条，详见 opaque_named_formats.json。本轮只读取字节，模型加载与积分均为 0。最终机器回执为 mjb_recovery/final_receipt.json。
"""
    (M/'冻结MJB精确检索与来源链.md').write_text(txt)
    print(dict(c),final['distinct_container_counts_by_format'],'opaque',len(opaque),'near',len(similar))
if __name__=='__main__':main()
