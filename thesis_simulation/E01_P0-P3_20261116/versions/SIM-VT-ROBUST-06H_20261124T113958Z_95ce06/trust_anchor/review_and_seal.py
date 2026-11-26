"""Independent release review. No dlopen, simulator, hardware or ticket creation."""
import json,re,subprocess,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from trust_anchor.authority import connect
from trust_anchor.codec import *
from trust_anchor.verify_release import verify_release
from independent_observer.client import TEST_PIN,RELEASE_PIN
from independent_observer.verify import FREEZE_PIN
def file_hash(p):
    h=hashlib.sha256()
    with p.open('rb') as s:
        for b in iter(lambda:s.read(1048576),b''):h.update(b)
    return h.hexdigest()
def checked_manifest(p):
    b=p.read_bytes();m=read_json(b);members,deps=m['members'],m['dependencies']
    must(m['schema']=='SIM-VT-ROBUST-06H/release-manifest/v1' and m['version']==ROOT.name,'unknown release')
    must((m['proposed_steps'],m['effective_budget'],m['dt'],m['reference_index'],m['physics_abi'])==(1,0,.002,0,'3.2.3'),'release boundary')
    must(m['prefix_counts']==[247,493,986] and m['local_geometry']['pairs']==85,'frozen case counts')
    must((m['terminal_proof']['radius'],m['terminal_proof']['successor_upper'],m['terminal_proof']['leaves'],m['terminal_proof']['unresolved'])==(.03125,.03113479698499538,32,0),'terminal proof')
    mandatory={'inputs/freeze.json':FREEZE_PIN,'trust_anchor/test_witness.pub':TEST_PIN,'trust_anchor/release_candidate.pub':RELEASE_PIN}
    for name,pin in mandatory.items():must(members[name]==pin,name)
    for name,h in members.items():
        path=ROOT/name;must(path.resolve()==path and ROOT in path.parents and file_hash(path)==h,'member mismatch '+name)
    for path,h in deps.items():
        f=Path(path);must(f.is_absolute() and file_hash(f)==h,'dependency mismatch '+path)
    must(file_hash(Path(m['compiler']))==m['compiler_sha256'],'compiler identity')
    s=read_json((ROOT/'inputs/freeze.json').read_bytes());must(s['identities']==m['identities'],'model and source digest')
    out={}
    for name,budget in [('zero_budget_build',0),('one_shot_build',1)]:
        row=m['native_builds'][name];binary=ROOT/row['path']
        must(row['compiled_budget']==budget and row['objects'] and row['sha256']==members[row['path']],'build digest')
        for obj in row['objects']:must((ROOT/obj).read_bytes()[:4]==b'\x7fELF','invalid object')
        nm=subprocess.check_output(['nm','-D',str(binary)],text=True)
        dis=subprocess.check_output(['objdump','-d',str(binary)],text=True)
        sites=re.findall(r'^\s*([\da-f]+):[^\n]*\b(callq?|jmpq?)\s+[\da-f]+ <mj_step@plt>',dis,re.M)
        must(len(sites)==budget and all(op.startswith('call') for _,op in sites) and bool(re.search(r'\bU mj_step$',nm,re.M))==bool(budget),'ELF step site count')
        must(not re.search(r'\bU mj_loadXML$',nm,re.M),'XML compiler has internal stepping')
        out[name]={'sha256':file_hash(binary),'step_site_count':len(sites),'imports_mj_loadXML':False}
    return dict(prechecked_sha256=sha(b),member_count=len(members),dependency_count=len(deps),executables=out,production_ticket_count=0)
def main():
    p=ROOT/'release_candidate/RELEASE_CANDIDATE_MANIFEST.json'
    x=checked_manifest(p)
    with connect('release') as s:
        send(s,{'action':'seal','sha256':x['prechecked_sha256']});response=recv(s);must(response.get('ok'),response)
    sig=ROOT/'trust_anchor/RELEASE_CANDIDATE_SIGNATURE.json';pk=ROOT/'trust_anchor/release_candidate.pub'
    check=verify_release(p,sig,pk,RELEASE_PIN);must(check['manifest_sha256']==x['prechecked_sha256'],'manifest changed at signature')
    x['signature']=check
    env=read_json(sig.read_bytes());signed=verify(env,pk.read_bytes(),RELEASE_PIN,RELEASE)
    def rejected(label,func):
        try:func()
        except Exception as e:return dict(case=label,observed=type(e).__name__,rejected=True)
        raise ValueError('negative control unexpectedly accepted: '+label)
    x['negative_controls']=[
        rejected('wrong signature',lambda:verify(dict(env,signature_hex='00'*64),pk.read_bytes(),RELEASE_PIN,RELEASE)),
        rejected('test witness key substituted',lambda:verify(env,(ROOT/'trust_anchor/test_witness.pub').read_bytes(),RELEASE_PIN,RELEASE)),
        rejected('manifest changed after signing',lambda:must(sha(p.read_bytes()+b' ')==signed['manifest_sha256'],'changed manifest')),
        rejected('release signature submitted in execution reservation domain',lambda:verify(env,pk.read_bytes(),RELEASE_PIN,PROD_RESERVE))]
    save(ROOT/'trust_anchor/EXTERNAL_RELEASE_REVIEW.json',x)
    print(json.dumps(x,indent=2))
if __name__=='__main__':main()
