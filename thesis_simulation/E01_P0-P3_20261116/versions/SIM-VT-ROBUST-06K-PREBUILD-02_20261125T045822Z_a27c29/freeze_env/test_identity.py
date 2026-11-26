"""Four negative controls: copy actual pinned bytes, flip one byte, never parse or execute the mutated input."""
import tempfile
from common import *

def main():
    inputs=json.loads((R/'SOURCE_FREEZE_FINAL.json').read_bytes())
    env=json.loads((R/'BUILD_TOOLCHAIN_IDENTITY.json').read_bytes())['identity']['toolchain']
    selection=[('xml','bench MJCF source'),('stl','bench geometry')]
    cases=[]
    for code,role in selection:
        r=next(row for row in inputs['rows'] if row['role']==role)
        cases.append((R/r['packaged_path'],r['parent_and_current_sha256'],r['parent_and_current_size'],code))
    for name,role in [('ld','toolchain:ld'),('cc','compiler')]:
        r=env[name];cases.append((Path(r['path']),r['sha256'],r['bytes'],role))
    results=[]
    for num,(p,h,size,role) in enumerate(cases,1):
        src=frozen(p,h,size,role)
        mutated=bytearray(src)
        mutated[len(mutated)//2]^=1
        if role in ('compiler','toolchain:ld'):
            def inspect_copy(t):
                return check_tool_file({'path':str(t),'realpath':str(t.resolve()),'sha256':h,'bytes':size},role)
        else:
            def inspect_copy(t):return frozen(t,h,size,role)
        with tempfile.TemporaryDirectory(dir=D) as td:
            f=Path(td)/'fixture';f.write_bytes(mutated)
            try:inspect_copy(f)
            except ValueError as exc:outcome=str(exc)
            else:outcome='ACCEPTED'
        expected=role+':SHA256'
        results.append({'id':num,'case_id':num,'case':role,'input':'single-bit mutation of private copy, size unchanged',
            'original_sha256':h,'fixture_sha256':digest(mutated),'expected':expected,'observed':outcome,'pass':outcome==expected})
    save(D/'fault_tests.json',{'domain':'06K-PREBUILD-02/source-negative-controls/v1','cases':results,'passed':sum(r['pass'] for r in results),'total':len(results),'new_model_runs':0})
    require(all(r['pass'] for r in results),'FAULT_TEST_FAIL')
if __name__=='__main__':main()
