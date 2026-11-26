"""File/AST/text dependency inventory only; does not import copied programs."""
import ast
import difflib
import hashlib
import json
from pathlib import Path

F=Path(__file__).resolve().parents[1]
R=F.parents[1]


def sha(raw):return hashlib.sha256(raw).hexdigest()


def main():
    calls=[];literals=[];matrix=[];patch=[]
    io_names=('open','read_text','read_bytes','write_text','write_bytes','mkdir','unlink','rmdir','rename','replace','copy2','copytree','TemporaryDirectory','mkdtemp','gettempdir','run','Popen','execv','exec_module','spec_from_file_location','save','savez','load')
    for version,name in [('prep','rgbd_recorder_prep_20261027T030256Z'),('passive','rgbd_passive_wiring_20261027T062204Z')]:
        root=F/'src'/version;origin=R/'sources'/name
        for p in sorted(root.rglob('*.py')):
            text=p.read_text();tree=ast.parse(text,filename=str(p));rel=str(p.relative_to(F))
            for n in ast.walk(tree):
                if isinstance(n,ast.Call):
                    call=n.func.attr if isinstance(n.func,ast.Attribute) else n.func.id if isinstance(n.func,ast.Name) else ''
                    if call in io_names:calls.append(dict(file=str(p),relative_file=rel,line=n.lineno,call=ast.get_source_segment(text,n)[:500],
                        execution_class='historical_only' if 'baseline' in p.parts or 'production_baseline' in p.parts or 'historical' in p.parts else 'reviewed active or explicitly disabled entrypoint'))
                if isinstance(n,ast.Constant) and isinstance(n.value,str) and any(s in n.value for s in ('/home/','/media/','/tmp','/var/tmp','__pycache__','.cache','SanStand')):
                    literals.append(dict(file=str(p),line=n.lineno,value=n.value[:1000],
                        note='literal alone is not evidence of runtime read/write; actual I/O is separately traced'))
        original={str(p.relative_to(origin)):p for p in origin.rglob('*') if p.is_file()}
        current={str(p.relative_to(root)):p for p in root.rglob('*') if p.is_file()}
        for rel in sorted(set(original)|set(current)):
            a=original.get(rel);b=current.get(rel);old=sha(a.read_bytes()) if a else None;new=sha(b.read_bytes()) if b else None
            matrix.append(dict(version=version,relative_file=rel,original_path=str(a) if a else None,new_path=str(b) if b else None,old_sha256=old,new_sha256=new,changed=old!=new))
            if old!=new:
                try:before=a.read_text().splitlines(True) if a else [];after=b.read_text().splitlines(True) if b else []
                except UnicodeError:continue
                patch.extend(difflib.unified_diff(before,after,fromfile=version+'/sealed/'+rel,tofile=version+'/research_copy/'+rel))
    (F/'checks/static_io_calls.json').write_text(json.dumps(calls,ensure_ascii=False,indent=2)+'\n')
    (F/'checks/path_literals.json').write_text(json.dumps(literals,ensure_ascii=False,indent=2)+'\n')
    (F/'diffs/source_sha_matrix.json').write_text(json.dumps(matrix,ensure_ascii=False,indent=2)+'\n')
    (F/'diffs/source_changes.patch').write_text(''.join(patch))
    active=json.loads((F/'checks/production_before.json').read_text())
    tokens=[str(R.parent/n) for n in ('交接指令','新实验记录','补充资料')]+['交接指令','新实验记录','补充资料',str(R)]
    references=[]
    for row in active:
        p=Path(row['path']);text=p.read_text()
        found=[token for token in tokens if token in text]
        references.append(dict(path=str(p),matched_literals=found,sha256=sha(p.read_bytes())))
    (F/'checks/production_directory_reference_scan.json').write_text(json.dumps(dict(scoped_files=len(references),files=references,
        forbidden_formal_program_data_roots=[str(R.parent/n) for n in ('交接指令','新实验记录','补充资料')],
        limitation='finite source/config literal scan, not a live dependency or process-loaded-version assertion'),ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(ast_io_calls=len(calls),path_literals=len(literals),source_entries=len(matrix),changed_entries=sum(r['changed'] for r in matrix),formal_scoped_reference_matches=sum(bool(r['matched_literals']) for r in references)),ensure_ascii=False))


if __name__=='__main__':main()
