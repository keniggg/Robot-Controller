from pathlib import Path
import json,hashlib,subprocess,sys,time
s=Path(__file__).resolve().parent;p=json.loads((s/'plan.json').read_text());w=Path(p['worktree']);out=Path(json.loads((s/'output.json').read_text())['output']);sys.path.insert(0,str(w/'tools'));from experiment_storage import select
select('ssd',config_path=w/'.runtime/experiment_storage.json').validate(out);m=json.loads(Path(p['manifest']).read_text());records=json.loads((out/'backups_verified.json').read_text())['files'];sha=lambda f:hashlib.sha256(Path(f).read_bytes()).hexdigest()
for row in records:
 assert sha(row['target'])==row['candidate_sha256']
 if row['operation']=='replace':assert sha(row['backup'])==row['formal_before_sha256']
rels={r['relative_path'].encode() for r in records}
before=set((out/'existing_status.z').read_bytes().split(b'\0'));after=set(subprocess.check_output(['git','status','--porcelain=v1','-z'],cwd=w).split(b'\0'))
unrelated=lambda rows:{r for r in rows if r and r[3:] not in rels}
assert unrelated(before)==unrelated(after)
assert not any(r.startswith((b'A ',b'M ',b'D ',b'AM',b'MM')) for r in after-before)
assert subprocess.check_output(['git','diff','--cached','--binary'],cwd=w)==(out/'existing_index.patch').read_bytes()
original=json.loads((out/'SOURCE_LANDING_FAILED.json').read_text());assert set(original['applied'])=={r['target'] for r in records}
receipt=dict(status='five_approved_source_files_installed',files=records,previous_audit_failure=original['error'],audit_correction='Original status assertion omitted expected newly modified tracked task/visual files. Exact changed status rows are all authorized paths; unrelated status and staged diff unchanged.',status_added=[r.decode() for r in sorted(after-before)],status_removed=[r.decode() for r in sorted(before-after)],all_five_hashes_match=True,unrelated_status_unchanged=True,index_unchanged=True,max_observations=1,parameter_changes=0,timestamp_ns=time.time_ns())
with (out/'SOURCE_LANDED.json').open('x') as f:json.dump(receipt,f,indent=2,ensure_ascii=False);f.write('\n')
print(json.dumps(dict(status=receipt['status'],output=str(out),all_five_hashes_match=True,unrelated_status_unchanged=True)))
