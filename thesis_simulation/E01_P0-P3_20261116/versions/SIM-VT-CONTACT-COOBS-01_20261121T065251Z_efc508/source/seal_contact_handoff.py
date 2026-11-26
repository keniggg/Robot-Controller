"""Seal full Windows and compact ChatGPT review packages without repeating experiments."""
import argparse
import csv
import io
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import subprocess
import sys
import tempfile
import zipfile

# Reuse the byte-pinned verification/template implementation of QUALITY-TRAJ-01.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'source_snapshot'))
from make_windows_handoff import LIST_NAME, file_digest, list_bytes, make, member, verify
from audit_contact_release import RAW, SCORE, MILESTONES, event_step, read, rows, sha


CACHE_DIRS=frozenset({'.git','__pycache__','.pytest_cache','pycache','cache','.mypy_cache'})
SMALL_LIMIT=5_000_000
F1='figures/thesis_png/F01_contact_stages.png'
F2='figures/thesis_png/F02_tactile_stop_sync.png'
F3='figures/thesis_png/F03_visual_q1_coobservation.png'
RESULT_FILES=('coobservation_summary.json','events_timeline.json','exposure_evaluation.csv','coobservation_segments.csv')
SMALL_WINDOWS=(
    ('trajectory','trajectory.jsonl'),('abstract_samples','tactile/abstract_samples.jsonl'),
    ('abstract_deliveries','tactile/abstract_deliveries.jsonl'),('r0_decisions','tactile/r0_decisions.jsonl'),
    ('coobservation_candidate','decisions/coobservation_candidate.jsonl'),
    ('stop_receipts','decisions/stop_receipts.jsonl'),
)


def sources(root, include_handoff=False):
    for directory, children, files in os.walk(root,followlinks=False):
        parent=Path(directory)
        children[:]=sorted(name for name in children
                           if name not in CACHE_DIRS and not (parent/name).is_symlink()
                           and not (name=='handoff' and parent==root and not include_handoff))
        for name in sorted(files):
            path=parent/name
            if (not path.is_symlink() and path.is_file() and path.suffix not in ('.pyc','.pyo')
                    and path!=root/'SHA256SUMS'):
                yield path


def write_json(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('x',encoding='utf-8') as stream:
        json.dump(value,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')


def run_readback(extracted, trusted, mode):
    command=[sys.executable,'-I','-B',str(trusted),'--root',str(extracted),'--mode',mode]
    return json.loads(subprocess.run(command,cwd=extracted,check=True,capture_output=True).stdout)


def full_science_readback(root, trusted_root):
    result={}
    native=trusted_root/'source/audit_contact_native_admission.py'
    if (root/'audit/contact_native_readback.json').is_file():
        found=json.loads(subprocess.run([sys.executable,'-I','-B',str(native),'--root',str(root)],
                                       cwd=root,check=True,capture_output=True).stdout)
        if found!=read(root/'audit/contact_native_readback.json'):
            raise ValueError('Native per-reference extraction readback changed')
        result['native_discrete_reference_boundaries']=found['distinct_reference_boundaries']
    tactile=trusted_root/'source/audit_tactile_stop_archive.py'
    if (root/RAW/'tactile/tactile_summary.json').is_file():
        cmd=[sys.executable,'-I','-B',str(tactile),'--tactile',str(root/RAW/'tactile'),
             '--decisions',str(root/RAW/'decisions')]
        data=json.loads(subprocess.run(cmd,cwd=root,check=True,capture_output=True).stdout)
        result['tactile_and_stop_status']=data['status']
        result['tactile_deliveries']=data['deliveries']
    # Recompute masks, event joins and intervals from extracted files rather than
    # compare only the reported counts.
    scorer=trusted_root/'source/score_contact_coobs.py'
    with tempfile.TemporaryDirectory(prefix='contact_coobs_extracted_scoring_') as output:
        command=[sys.executable,'-I','-B',str(scorer),'--root',str(root),'--output',output]
        if (root/'supervision/visible_frames.jsonl').is_file():
            command.extend(('--supervision','supervision/visible_frames.jsonl'))
        subprocess.run(command,cwd=root,check=True,capture_output=True)
        for name in RESULT_FILES:
            if file_digest(Path(output)/name)!=file_digest(root/SCORE/name):
                raise ValueError('Extracted coobservation result differs byte-for-byte: '+name)
        result['coobservation_artifacts_byte_rebuilt']=len(RESULT_FILES)
    return result


def verify_extracted(zip_path, listing, trusted_root, mode, full_map=None):
    proof=verify(zip_path,listing)
    exact=listing.read_bytes()
    if not exact.startswith(b'\xef\xbb\xbf'):
        raise ValueError('Windows CSV BOM absent')
    with io.StringIO(exact.decode('utf-8-sig'),newline='') as stream:
        entries={row['path']:(int(row['bytes']),row['sha256']) for row in csv.DictReader(stream)}
    expected=set(entries)|{LIST_NAME}
    trusted=trusted_root/'source/audit_contact_release.py'
    if file_digest(trusted)!=entries['source/audit_contact_release.py']:
        raise ValueError('Trusted readback source differs from packaged code')
    name='results/contact_full_archive_readback.json' if mode=='full' else 'review/审阅只读复算.json'
    with tempfile.TemporaryDirectory(prefix='contact_coobs_extraction_') as temporary:
        recovered=Path(temporary)
        with zipfile.ZipFile(zip_path) as envelope:
            if set(envelope.namelist())!=expected or len(envelope.infolist())!=len(expected):
                raise ValueError('Archive inventory changed before extraction')
            for filename in sorted(expected):
                relative=PurePosixPath(filename)
                path=recovered.joinpath(*relative.parts)
                path.parent.mkdir(parents=True,exist_ok=True)
                with envelope.open(filename) as source,path.open('xb') as destination:
                    shutil.copyfileobj(source,destination,1024*1024)
        if set(p.relative_to(recovered).as_posix() for p in recovered.rglob('*') if p.is_file())!=expected:
            raise ValueError('Independent extraction of member list differed')
        if (recovered/LIST_NAME).read_bytes()!=exact:
            raise ValueError('Extracted internal manifest differs')
        for filename, pair in entries.items():
            if file_digest(recovered/filename)!=pair:
                raise ValueError('Extracted content SHA-256 mismatch: '+filename)
        observed=run_readback(recovered,trusted,mode)
        if observed!=read(recovered/name):
            raise ValueError('Extracted independent science checks differ')
        independent={}
        if mode=='full':
            independent=full_science_readback(recovered,trusted_root)
        else:
            with (recovered/'来源对应表.csv').open(encoding='utf-8-sig',newline='') as stream:
                for row in csv.DictReader(stream):
                    if full_map.get(row['full_path'])!=row['full_sha256']:
                        raise ValueError('Small review provenance differs from verified full ZIP member: '+row['full_path'])
            independent={'small_to_full_sha256_mapping_verified':True}
        if file_digest(zip_path)!=(proof['bytes'],proof['sha256']):
            raise ValueError('Zip changed during verification')
    return dict(status='INDEPENDENT_EXTRACTION_AND_READBACK_PASS',mode=mode,zip_name=zip_path.name,
        zip_bytes=proof['bytes'],zip_sha256=proof['sha256'],payload_files_verified=len(entries),
        embedded_file_listing_sha256=proof['manifest_sha256'],readback_matches_archived_evidence=True,
        physical_experiment_rerun=False,additional_checks=independent,readback=observed)


def copy_exact(root,out,path,index):
    source=root/path
    if not source.is_file():
        return
    target=out/path
    target.parent.mkdir(parents=True,exist_ok=True)
    shutil.copyfile(source,target)
    key=sha(source)
    index.append(dict(small_path=path,small_sha256=key,full_path=path,full_sha256=key,
                      relation='VERBATIM',derivation='source bytes preserved'))


def map_derived(root,out,index,path,ancestor,scope):
    index.append(dict(small_path=path,small_sha256=sha(out/path),full_path=ancestor,full_sha256=sha(root/ancestor),
                      relation='DERIVED',derivation=scope))


def write_mapping(out,index):
    with (out/'来源对应表.csv').open('x',encoding='utf-8-sig',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=('small_path','small_sha256','full_path','full_sha256','relation','derivation'))
        writer.writeheader()
        writer.writerows(index)


def event_windows(root):
    raw=root/RAW
    result=read(raw/'observation_result.json',{})
    synopsis=read(root/SCORE/'events_timeline.json',{})
    points={event_step(synopsis[k]) for k in MILESTONES if synopsis.get(k)}
    for path in ('first_actual_reference_write.json','arrived_guard.json','runtime_exception.json'):
        entry=read(raw/path,{})
        if entry and 'source_step' in entry:
            points.add(entry['source_step'])
    if isinstance(result.get('terminal_source_step'),int):
        points.add(result['terminal_source_step'])
    return points


def copy_subset(root,out,index,pair,centres,radius):
    name,logical=pair
    full=RAW+'/'+logical
    source=root/full
    if not source.is_file():
        return
    relative='review/raw_windows/'+name+'.jsonl'
    target=out/relative
    target.parent.mkdir(parents=True,exist_ok=True)
    with source.open('rb') as original,target.open('xb') as selected:
        for line in original:
            if not line.strip():
                continue
            row=json.loads(line)
            step=row.get('source_step',row.get('legal_input',{}).get('decision_step'))
            if isinstance(step,int) and any(abs(step-c)<=radius for c in centres):
                selected.write(line)
    map_derived(root,out,index,relative,full,
                f'Original unedited JSONL rows at |source_step−milestone| ≤{radius} if recorded; absolute source steps retained')


def select_figures(root,out,index,width):
    from PIL import Image
    for item in (F1,F2,F3):
        if not (root/item).is_file():
            continue
        path='review/figures/'+Path(item).name
        target=out/path
        target.parent.mkdir(parents=True,exist_ok=True)
        with Image.open(root/item) as original:
            reduced=original.convert('RGB')
            if reduced.width>width:
                reduced.thumbnail((width,width*5),resample=getattr(Image,'Resampling',Image).LANCZOS)
            reduced.save(target,format='PNG',optimize=True)
        map_derived(root,out,index,path,item,f'PNG resized for review, width cap {width}px, same plotted numbers')


def chat_material(root,out,radius,width,alternative=False):
    index=[]
    ids=['results/acceptance.json','audit/stop_decision.json','audit/contact_native_readback.json',
         'configs/protocol.json','configs/contact_policy.json','configs/contact_limits.json',
         'configs/contact_regions.json','configs/tactile_contact_protocol.json','configs/approach/candidate_protocol.json',
         'plans/approach/closure_admission.json','plans/approach/native_admission.json','plans/approach/scenario_plan.json',
         'source_snapshot/contact_entry.patch','source/audit_contact_release.py',
         'source/worktree/simulation_validation/research_carton_contact_regions.py',
         'source/worktree/simulation_validation/research_contact_tactile.py',
         'source/worktree/simulation_validation/research_contact_runtime.py',
         'figures/figure_manifest.json']
    ids.extend(SCORE+'/'+name for name in RESULT_FILES)
    ids.extend(p.relative_to(root).as_posix() for p in sorted((root/'reports').glob('*.md')))
    ids.extend(RAW+'/'+name for name in ('observation_result.json','formal_first_anchor_gate.json',
                                         'same_process_preflight.json','first_actual_reference_write.json',
                                         'arrived_guard.json','arrived_closure_geometry.json','runtime_exception.json',
                                         'isolation_result.json','tactile/tactile_summary.json','decisions/stop_summary.json',
                                         'vision/frames.jsonl'))
    if alternative:
        ids.append(RAW+'/vision/tracking_q1.jsonl')
    for name in ids:
        copy_exact(root,out,name,index)
    report=read(root/SCORE/'coobservation_summary.json')
    worker=read(root/RAW/'observation_result.json',{})
    events=read(root/SCORE/'events_timeline.json',{})
    centres=event_windows(root)
    for pair in SMALL_WINDOWS:
        copy_subset(root,out,index,pair,centres,radius)
    select_figures(root,out,index,width)
    plans=read(root/'plans/approach/native_admission.json',{})
    target=out/'中文核查摘要.md'
    target.write_text(
        '# SIM-VT-CONTACT-COOBS-01 中文核查摘要\n\n'
        f"本包对应 SSD 版本 {root.name}。同源 carton 代理，独立初始化新增 0，本轮真实硬件连接 0。\n\n"
        f"原生接近检查为 {plans.get('status','未取得')}。实际仿真积分 "
        f"{worker.get('real_mj_step_calls',0)} 步，控制写入 {worker.get('ctrl_write_calls',0)} 次。"
        f"共观测评分为 {report['status']}。正式曝光 {report['formal_exposure_count']} 次，"
        f"相同采样步上有实际指侧接触的曝光 {report['contact_sampled_exposure_count']} 次，"
        f"实际交付的非零抽象触觉 {report['nonzero_delivered_abstract_samples']} 次。\n\n"
        '事件时序、逐曝光质量和共观测区段位于 results/coobs/。'
        '原始事件附近的 JSONL 行带完整源步，没有改变数值。其他时段的原始记录保存在完整 Windows ZIP。'
        '此次材料为 simulation-derived，触觉为 abstract tactile。正式 M0–M6 保持 HOLD。\n',
        encoding='utf-8')
    map_derived(root,out,index,'中文核查摘要.md',SCORE+'/coobservation_summary.json',
                '汇总同版本实际执行与评分。原生计划、worker 和时序原样副本另列')
    write_json(out/'审阅包范围.json',dict(task='SIM-VT-CONTACT-COOBS-01',full_archive_version=root.name,
        trial=report['trial_id'],physics_milestone_centers=sorted(centres),
        excerpt_radius_steps=radius,maximum_archive_bytes=SMALL_LIMIT,restored_or_dynamic_runs_in_package=0,
        sources_are_read_only=True,formal_m0_m6='HOLD'))
    map_derived(root,out,index,'审阅包范围.json',SCORE+'/events_timeline.json',
                '包选取范围及实际目录元数据，使用冻结事件源步')
    write_mapping(out,index)
    for k,v in events.items():
        if k in MILESTONES and v and event_step(v) not in centres:
            raise ValueError('An actual milestone was excluded from small review log selection')


def compact_zip(out, path):
    entries=[]
    with zipfile.ZipFile(path,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=9) as zipped:
        for p in sorted(sources(out)):
            name=p.relative_to(out).as_posix()
            n,key=file_digest(p)
            entries.append(dict(path=name,bytes=n,sha256=key))
            info=member(name)
            info.file_size=n
            with zipped.open(info,'w') as target,p.open('rb') as data:
                shutil.copyfileobj(data,target,1024*1024)
        payload=list_bytes(entries)
        zipped.writestr(member(LIST_NAME),payload)
    return payload


def make_chat(root, full_listing):
    target=root/'handoff'
    with full_listing.open(encoding='utf-8-sig',newline='') as f:
        full_map={row['path']:row['sha256'] for row in csv.DictReader(f)}
    attempts=[]
    trusted=root/'source/audit_contact_release.py'
    finalists=[]
    with tempfile.TemporaryDirectory(prefix='contact_coobs_small_') as stage:
        work=Path(stage)
        for number,(radius,width,tracking) in enumerate(((425,2200,True),(160,1800,False),(65,1450,False),(25,1100,False)),1):
            selected=work/f'payload_{number}'
            selected.mkdir()
            chat_material(root,selected,radius,width,tracking)
            appraisal=run_readback(selected,trusted,'chat')
            write_json(selected/'review/审阅只读复算.json',appraisal)
            scratch=work/f'candidate_{number}.zip'
            listing=compact_zip(selected,scratch)
            size=scratch.stat().st_size
            attempts.append(dict(candidate=number,bytes=size,excerpt_radius_steps=radius,figure_max_width_px=width,
                                 included_full_tracking_ledger=tracking))
            if size<=SMALL_LIMIT:
                finalists.append((scratch,listing,size))
                if 2_000_000<=size<=4_000_000:
                    break
        if not finalists:
            raise ValueError('Complete review package exceeds 5,000,000 bytes for every prespecified presentation profile')
        selected,listing,size=min(finalists,key=lambda row:(abs(row[2]-3_000_000),-row[2]))
        zipname=target/f'CHAT_REVIEW_{root.name}.zip'
        listname=target/'CHAT_REVIEW_文件清单.csv'
        with selected.open('rb') as source,zipname.open('xb') as destination:
            shutil.copyfileobj(source,destination,1024*1024)
        with listname.open('xb') as destination:
            destination.write(listing)
    receipt=verify_extracted(zipname,listname,root,'chat',full_map)
    receipt.update(ceiling_bytes=SMALL_LIMIT,review_archive_size_profiles=attempts)
    write_json(target/'CHAT_REVIEW_独立解压核验.json',receipt)
    with (target/(zipname.name+'.sha256')).open('x',encoding='utf-8') as f:
        f.write(f"{receipt['zip_sha256']}  {zipname.name}\n")
    return receipt


def seal(root):
    for landmark in ('results/acceptance.json','configs/protocol.json','figures/figure_manifest.json',
                     SCORE+'/coobservation_summary.json'):
        if not (root/landmark).is_file():
            raise ValueError('Stable archive evidence not available: '+landmark)
    if (root/'SHA256SUMS').exists() or ((root/'handoff').is_dir() and any((root/'handoff').iterdir())):
        raise FileExistsError('Release has already been pinned or attempted')
    readback=root/'results/contact_full_archive_readback.json'
    main=run_readback(root,root/'source/audit_contact_release.py','full')
    write_json(readback,main)
    inventory=sorted(p.relative_to(root).as_posix() for p in sources(root))
    receipt=make(root,inventory,[])
    full_path=root/'handoff'/receipt['file']
    full_listing=root/'handoff'/LIST_NAME
    science=verify_extracted(full_path,full_listing,root,'full')
    write_json(root/'handoff/独立解压核验.json',science)
    small=make_chat(root,full_listing)
    summary={'status':'BOTH_PACKAGES_VERIFIED','full':{k:science[k] for k in
                ('zip_name','zip_bytes','zip_sha256','payload_files_verified')},
             'chat':{k:small[k] for k in ('zip_name','zip_bytes','zip_sha256','payload_files_verified')}}
    write_json(root/'handoff/交接汇总.json',summary)
    entries=sorted(p.relative_to(root).as_posix() for p in sources(root,include_handoff=True))
    with (root/'SHA256SUMS').open('x',encoding='utf-8',newline='\n') as checks:
        for name in entries:
            checks.write(f'{sha(root/name)}  {name}\n')
    subprocess.run(['sha256sum','-c','--quiet','SHA256SUMS'],check=True,cwd=root)
    return dict(**summary,checksum_entries_verified=len(entries))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',required=True,type=Path)
    a=p.parse_args()
    print(json.dumps(seal(a.root.resolve()),ensure_ascii=False,indent=2))
