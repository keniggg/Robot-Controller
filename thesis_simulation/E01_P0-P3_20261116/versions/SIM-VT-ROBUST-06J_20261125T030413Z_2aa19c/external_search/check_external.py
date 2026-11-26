"""Read named files from a previously returned Windows receipt and inspect host mount availability."""
from pathlib import Path, PureWindowsPath
import datetime
import hashlib
import json
import os
import re
import shutil
import subprocess
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT.parents[2] / 'ROBUST_06H_CHAT_REVIEW_20261124T123010Z.zip'
PARENT=ROOT.parent/'SIM-VT-ROBUST-06I_20261124T124347Z_aadca7'
TARGET='d552981ff54d2c32d0db776b0d26658778e6f424652b55d996681e5da097f645'
PIN='dd0794c8fa7bc9569d8275966ab6e0b1f132f24d92d1698da9ab919ff2af56bb'
def sha(b):return hashlib.sha256(b).hexdigest()
def read_json(p):return json.loads(p.read_bytes())
def save(path,obj):
    with path.open('x',encoding='utf-8',newline='\n') as f:
        json.dump(obj,f,ensure_ascii=False,indent=2);f.write('\n')
def shared_folders():
    tool='vmware-hgfsclient'
    p=shutil.which(tool)
    result={'tool':tool,'local_path':p}
    if p is None:return dict(result,status='TOOL_NOT_INSTALLED')
    try:
        r=subprocess.run([p],capture_output=True,text=True,check=False,timeout=8)
        return dict(result,returncode=r.returncode,share_names=r.stdout.splitlines(),diagnostic=r.stderr.strip(),
                    meaning='Configured VMware shared-folder names; no mount or file access.')
    except (OSError,subprocess.TimeoutExpired) as err:return dict(result,status='enumeration_inconclusive',error=str(err))

def main():
    before=read_json(PARENT/'audit/input_identity.json')
    entry=next(r for r in before['parents'] if r['label']=='WINDOWS_AUDIT')
    assert sha(ARCHIVE.read_bytes())==PIN==entry['sha256']
    evidence=ROOT/'external_search'/'historical';evidence.mkdir()
    names=('mjb_search_receipt.json','mjb_recovery_audit.md','AUDIT_SCOPE.md','search_frozen_model.py','PAYLOAD_READBACK.json','zip_verification.json')
    with zipfile.ZipFile(ARCHIVE) as z:
        manifest={p:h for h,p in (s.split('  ',1) for s in z.read('PACKAGE_SHA256SUMS').decode('utf-8-sig').splitlines())}
        members=[]
        for n in names:
            b=z.read(n)
            assert sha(b)==manifest[n]
            (evidence/n).write_bytes(b)
            members.append({'name':n,'bytes':len(b),'sha256':sha(b),'source':'Windows 06H external audit ZIP'})
    old=read_json(evidence/'mjb_search_receipt.json')
    assert old['mjb_sha256']==TARGET
    scopes=old['scanned']; hits=[r for r in old['exact_digest_hits'] if r['sha256']==TARGET]
    wp=PureWindowsPath(read_json(evidence/'PAYLOAD_READBACK.json')['path'])
    dp=PureWindowsPath(read_json(evidence/'zip_verification.json')['full']['path'])
    assert wp.parent.name.startswith('review_SIM_VT_ROBUST_06H') and dp.parent.name=='交接包'
    mounts=subprocess.run(['findmnt','-rn','-o','TARGET,SOURCE,FSTYPE'],capture_output=True,text=True,check=True).stdout.splitlines()
    relevant=[s for s in mounts if re.search(r'(/mnt|/media|/gvfs|/ssd_data|drvfs|9p|hgfs|cifs|virtiofs)',s,re.I)]
    locations=[]
    for n in ['/mnt','/media/zhuyupei','/run/user/'+str(os.getuid())+'/gvfs','/home/zhuyupei/ssd_data/大论文']:
        p=Path(n)
        try: listing=sorted(x.name for x in p.iterdir());status='TOP_LEVEL_LISTED'
        except OSError as err:listing=None;status=f'{type(err).__name__}: {err}'
        locations.append({'root':n,'status':status,'immediate_names':listing})
    external_mounts=[s for s in relevant if re.match(r'(/mnt/|/media/)|.* (drvfs|9p|fuse.vmhgfs-fuse|cifs|virtiofs)$',s)]
    assert not external_mounts, 'review actual mounted sources before continuing'
    assert all(not r['immediate_names'] for r in locations[:3]), 'live external volume present'
    save(ROOT/'windows_external_search_receipt.json',{
         'schema':'SIM-VT-ROBUST-06J/external-search/1','utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
         'target_sha256':TARGET,'accessible_storage_disposition':'UNRECOVERABLE_FROM_CURRENTLY_ACCESSIBLE_REGISTERED_SOURCES',
         'windows_disposition':'EXISTING_WINDOWS_RECEIPT_VERIFIED_SCOPE_LIMITED','windows_target_hit_count_in_old_receipt':len(hits),
         'current_full_windows_search':'NOT_PERFORMED_NO_HOST_OR_MOUNT','current_full_windows_match_count':None,
         'archive':str(ARCHIVE),'archive_sha256':PIN,'archive_receipt_identity_verified_against':'06I/audit/input_identity.json#parents[WINDOWS_AUDIT]',
         'read_only_evidence_members':members,
         'historical_windows_coverage':{'handoff':str(dp.parent),'one_drive_project':str(wp.parent.parent),
           'one_drive_review_instance':str(wp.parent),'total_archives':len(scopes),'outer_archives':sum(r['scope'].startswith('exact version') for r in scopes),
           'named_nested_archives':sum(r['scope']=='nested' for r in scopes),'central_entries_sum':sum(r['members'] or 0 for r in scopes),
           'source_report_member_reads':9653,'archived_paths_and_hashes':'external_search/historical/mjb_search_receipt.json#scanned',
           'hash_comparison':'All non-directory entries were hashed in the selected ZIPs. Filename-screened loose MJB/model .bin candidates were hashed; nested ZIP selection was depth < 2, basename containing 06.',
           'non_target_library_hit':old['exact_digest_hits'],'old_loose_candidates':old['loose_candidates'],
           'current_unpacked_inventory':old['unpacked_current_identity_hits'],'mjb_matches':hits},
         'coverage_by_location':[
             {'path':str(dp.parent),'result':'HISTORICAL_SELECTED_HANDOFF_ARCHIVES_AND_LOOSE_CANDIDATE_SCREEN','fresh_scan':False},
             {'path':str(dp.parent.parent.parent),'result':'BROADER_WINDOWS_PROJECT_NOT_MOUNTED_OR_EXHAUSTIVELY_COVERED','fresh_scan':False},
             {'path':str(wp.parent.parent),'result':'HISTORICAL_NAMED_REVIEW_DIRS_ONLY; REST_NOT_ACCESSIBLE','fresh_scan':False},
             {'path':'/media/zhuyupei/SanStand','result':'REGISTERED_REMOVABLE_NOT_MOUNTED','fresh_scan':False},
             {'path':'additional Windows offline backups','result':'NO_ADDITIONAL_REGISTERED_PATH_EXPOSED','fresh_scan':False}],
         'runtime':{'guest':os.uname().sysname,'mounts':relevant,'top_level_access':locations,'vmware_shared_folder_inventory':shared_folders()},
         'supplemental_live_scans':0,'ubuntu_ssd_rescans':0,'physical_device_connections':0,
         'original_signed_model_supplied':False,'windows_machine_or_cloud_contact':False,
         'limitations':'Windows historical handoff and selected review locations were read through an existing result. Other areas on D:, the wider OneDrive project, unmounted storage or private backups remain unverified. Content hash of libmujoco is not the model hash.',
         'manual_supplement':'external_search/windows_incremental.py for explicitly named newly accessible project subdirectories; no automatic scan requested.'})
if __name__=='__main__':main()
