"""Prepare, seal and independently read back both local OBSPOSE-02 archives."""
import argparse
import csv
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import tempfile
import zipfile

from make_windows_handoff import LIST_NAME, file_digest, list_bytes, member, name_key, paths, verify
from verify_release import BASE, LINKS, PRIOR_TRACE, TRACE, digest, read, stats, evidence_paths, figure_inputs, trace_stats, verify_extracted

LIMIT=5_000_000
README="source_snapshot/README_Windows手动交接.md"

def check(test,reason):
    if not test: raise ValueError(reason)

def link_registry(root):
    rows=[];cache={}
    for directory,dirs,files in os.walk(root,followlinks=False):
        if Path(directory)==root:
            dirs[:]=[n for n in dirs if n!="handoff"]
        for n in sorted(dirs+files):
            q=Path(directory)/n
            if not q.is_symlink():continue
            name=q.relative_to(root).as_posix()
            target=q.resolve(strict=True)
            link=os.readlink(q)
            rec=dict(alias=name,link_text=link,link_text_sha256=hashlib.sha256(os.fsencode(link)).hexdigest(),target=str(target),
                     target_kind="file" if target.is_file() else "directory",target_file_sha256="",
                     parent_manifest="",parent_manifest_sha256="",subtree_ledger_rows="",subtree_ledger_sha256="")
            if target.is_file():
                rec["target_file_sha256"]=digest(target)
            else:
                check(target.is_dir(),"nonregular linked target: "+str(target))
                owner=next((x for x in [target,*target.parents] if (x/"SHA256SUMS").is_file()),None)
                if owner is not None:
                    manifest=owner/"SHA256SUMS"
                    if owner not in cache:
                        entries=[]
                        for line in manifest.read_text(encoding="utf-8").splitlines():
                            if "  " in line:
                                dg,relative=line.split("  ",1)
                                entries.append((relative,dg))
                        cache[owner]=(digest(manifest),entries)
                    mh,entries=cache[owner]
                    prefix=target.relative_to(owner).as_posix().rstrip("/")
                    if prefix==".":prefix=""
                    matched=sorted((rel,sha) for rel,sha in entries if not prefix or rel==prefix or rel.startswith(prefix+"/"))
                    payload="".join(sha+"  "+rel+"\n" for rel,sha in matched).encode()
                    rec.update(parent_manifest=str(manifest),parent_manifest_sha256=mh,subtree_ledger_rows=len(matched),
                        subtree_ledger_sha256=hashlib.sha256(payload).hexdigest() if matched else "")
            rows.append(rec)
    fields=("alias","link_text","link_text_sha256","target","target_kind","target_file_sha256","parent_manifest","parent_manifest_sha256","subtree_ledger_rows","subtree_ledger_sha256")
    out=io.StringIO(newline="")
    w=csv.DictWriter(out,fieldnames=fields,lineterminator="\r\n");w.writeheader();w.writerows(sorted(rows,key=lambda r:r["alias"]))
    return [r["alias"] for r in rows],out.getvalue().encode("utf-8-sig")

def source_map(root,aliases):
    include=[p.name for p in root.iterdir() if p.name not in ("handoff","SHA256SUMS")]
    return paths(root,include,list(aliases)+["audit/plot_cache","audit/mpl_cache","audit/detector_runtime"])

def small_candidates(root,sources):
    explicit=set(BASE)|{LINKS,README,"source_snapshot/make_windows_handoff.py","source_snapshot/package_release.py","source_snapshot/verify_release.py"}
    explicit.update({"audit/camera_reuse.json","reports/SIM-VT-OBSPOSE-02_中文总报告.md","reports/图表清单.md","figures/figure_manifest.json",
        "kinematics/native_acceptance.json","kinematics/native_candidate_audit.csv","plans/native_directed_paths.csv",
        "results/all_candidate_window_summary.csv","geometry/old_sensitivity.json","experiment_manifest.json"})
    explicit.update(evidence_paths(root))
    explicit.update(figure_inputs(root))
    extra={"audit/init/independent_camera_settled/readback.json","audit/init/independent_camera_settled/observed_start.json",
           "audit/input_recovery.csv","experiment_manifest.json","audit/stop_decision.json","figures/figure_manifest.json"}
    core=[];preferred=[]
    for n in sources:
        p=Path(n)
        if n in explicit or n in extra or n.startswith("reports/") or (len(p.parts)==2 and (n.startswith("configs/") or n.startswith("results/")) and p.suffix in (".csv",".json",".md")):
            core.append(n)
        elif n.startswith("plans/") and p.name.endswith(("_decision.json","_result.json","_summary.json")) and len(p.parts)==3:
            preferred.append((3,n))
        elif (n.startswith("geometry/") or n.startswith("kinematics/") or n.startswith("plans/")) and len(p.parts)==2 and p.suffix in (".csv",".json"):
            preferred.append((0,n))
        elif n.startswith("figures/numerical_sources/"):
            preferred.append((1,n))
        elif n.startswith("figures/thesis_png/"):
            preferred.append((2,n))
        elif len(p.parts)==2 and n.startswith("source_snapshot/") and p.suffix==".py":
            preferred.append((3,n))
    check(explicit<=set(core),"missing essentials in selection: "+repr(explicit-set(core)))
    return sorted(core),[n for _,n in sorted(preferred)]

def packed(root,chosen,temp,label):
    # Each ZIP has its own checksum scope. External root SHA256SUMS covers both ZIPs and their receipts.
    suffix="CHAT_REVIEW" if label.startswith("CHAT_REVIEW") else "Windows"
    payload_dir=temp/suffix
    payload_dir.mkdir(exist_ok=True)
    per_package=payload_dir/"SHA256SUMS"
    rows=[]
    for name,p in sorted(chosen.items()):
        size,dg=file_digest(p)
        rows.append(dict(path=name,bytes=size,sha256=dg))
    per_package.write_text("".join(r["sha256"]+"  "+r["path"]+"\n" for r in rows),encoding="utf-8")
    whole=dict(chosen,SHA256SUMS=per_package)
    length,sha=file_digest(per_package)
    rows.append(dict(path="SHA256SUMS",bytes=length,sha256=sha))
    listing=list_bytes(sorted(rows,key=lambda r:r["path"]))
    arc=temp/label
    with zipfile.ZipFile(arc,"w",allowZip64=True) as z:
        for name,p in sorted(whole.items()):
            info=member(name); info.file_size=p.stat().st_size;info._compresslevel=9
            with p.open("rb") as f,z.open(info,"w") as out:shutil.copyfileobj(f,out,1048576)
        z.writestr(member(LIST_NAME),listing)
    return arc,listing,whole

def independently_unpack(arc,listing,whole,stats_reference,temp):
    receipt=verify(arc,expected_sources=whole)
    with tempfile.TemporaryDirectory(dir=temp) as t:
        target=Path(t)
        with zipfile.ZipFile(arc) as z:
            check(z.testzip() is None,"CRC mismatch")
            z.extractall(target)
        check((target/LIST_NAME).read_bytes()==listing,"extracted CSV mismatch")
        # Runs the verifier shipped in the actual extracted directory with isolated Python, bytecode disabled.
        import subprocess,sys
        proc=subprocess.run([sys.executable,"-I","-B","-c",
            "import sys,runpy;from pathlib import Path;d=Path(sys.argv[1]).resolve();sys.path.insert(0,str(d/'source_snapshot'));sys.argv=[str(d/'source_snapshot/verify_release.py'),str(d)];runpy.run_path(sys.argv[0],run_name='__main__')",str(target)],
            check=True,capture_output=True,text=True,encoding="utf-8")
        report=json.loads(proc.stdout)
        check(report==verify_extracted(target) and report["scientific_readback"]==stats_reference,"independent scientific readback differs")
    return dict(**receipt,crc_pass=True,independent_extraction=True,independent_python_readback=report)

def write_json(p,data):
    p.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")

def main(root,seal):
    aliases,ledger=link_registry(root)
    source=source_map(root,aliases)
    if not seal:
        prep=trace_stats(root) if (root/"raw/independent_settled/trajectory.jsonl").is_file() else None
        print(json.dumps(dict(mode="PREFLIGHT_ONLY",zip_files_created=0,regular_sources=len(source),registered_links=len(aliases),trace_readback=prep,
            pending=[n for n in BASE if n!=PRIOR_TRACE and not (root/n).is_file()]),ensure_ascii=False))
        return
    out=root/"handoff";out.mkdir(exist_ok=True)
    check(not any(out.iterdir()) and not (root/"SHA256SUMS").exists() and not (root/LINKS).exists(),"handoff already populated")
    prior=root.parent/read(root/"configs/design_search.json")["prior"]/TRACE
    check(digest(prior)==read(root/"results/window_summary.json")["old_trace_sha256"],"prior trace provenance")
    summary=stats(root,prior)
    with tempfile.TemporaryDirectory(dir=out) as tmp:
        t=Path(tmp);link_csv=t/"handoff_parent_links.csv";link_csv.write_bytes(ledger)
        source[LINKS]=link_csv
        prior_copy=t/"OBSPOSE01_reference_trajectory.jsonl";shutil.copyfile(prior,prior_copy)
        check(digest(prior_copy)==digest(prior),"concurrent parent trace change")
        source[PRIOR_TRACE]=prior_copy
        core,options=small_candidates(root,source)
        small_name="CHAT_REVIEW_"+root.name+".zip"
        def attempt(selection):
            return packed(root,{k:source[k] for k in selection},t,small_name)
        # Use actual compressed sizes, always retaining the entire mandatory raw trajectory.
        selected=core+options
        a,listing,whole=attempt(selected)
        while a.stat().st_size>=LIMIT and options:
            options.pop()
            selected=core+options
            a,listing,whole=attempt(selected)
        check(a.stat().st_size<LIMIT,"mandatory CHAT_REVIEW is too large")
        small=independently_unpack(a,listing,whole,summary,t)
        small_list=t/"CHAT_REVIEW_文件清单.csv";small_list.write_bytes(listing)
        b,listing2,full_map=packed(root,source,t,"Windows_手动交接_"+root.name+".zip")
        full=independently_unpack(b,listing2,full_map,summary,t)
        full_list=t/LIST_NAME;full_list.write_bytes(listing2)
        staged=[(link_csv,root/LINKS),(prior_copy,root/PRIOR_TRACE),(a,out/a.name),(b,out/b.name),(small_list,out/small_list.name),(full_list,out/full_list.name)]
        for n,entry in [(a,small),(b,full)]:
            s=t/(n.name+".sha256");s.write_text(entry["sha256"]+"  "+n.name+"\n",encoding="utf-8");staged.append((s,out/s.name))
        result=t/"双包独立解压回执.json"
        write_json(result,dict(environment="Ubuntu SSD; independent Windows-compatible extractions; Python stdlib only",full=full,chat_review=small,
            small_limit_bytes_exclusive=LIMIT,small_selected_payloads=len(selected),portable_symlinks=len(aliases)))
        staged.append((result,out/result.name))
        rec=t/"ZIP校验.json";write_json(rec,full);staged.append((rec,out/rec.name))
        entries={k:digest(p) for k,p in source.items()}
        entries.update({dst.relative_to(root).as_posix():digest(src) for src,dst in staged})
        outer=t/"outer_SHA256SUMS"
        outer.write_text("".join(v+"  "+k+"\n" for k,v in sorted(entries.items())),encoding="utf-8")
        staged.append((outer,root/"SHA256SUMS"))
        check(all(not dst.exists() and not dst.is_symlink() for _,dst in staged),"output collision")
        done=[]
        try:
            for src,dst in staged:
                os.link(src,dst)
                done.append((src,dst))
            for k,v in entries.items():check(digest(root/k)==v,"final SSD readback mismatch: "+k)
        except BaseException:
            for src,dst in reversed(done):
                if src.samefile(dst):dst.unlink()
            raise
    print(json.dumps(dict(full_bytes=full["bytes"],full_sha256=full["sha256"],small_bytes=small["bytes"],small_sha256=small["sha256"],
        recorded_links=len(aliases),checksummed_files=len(entries)),ensure_ascii=False))

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root",type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument("--seal",action="store_true",help="Create and verify the two final handoffs. Default is read-only preflight.")
    a=parser.parse_args()
    main(a.root.resolve(strict=True),a.seal)
