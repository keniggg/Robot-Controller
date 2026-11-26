"""Static boundary checks over the bridge core and actual static model audit entry point."""
import argparse
import ast
from pathlib import Path

from study_iface import need, save, sha

STEP={"mj_step","mj_step1","mj_step2"}
CONTRANSPORT={"rospy","rclpy","serial","socket","socketserver","websocket","websockets"}
CONTROL={"ctrl","qfrc_applied","xfrc_applied"}
MUTATORS={"__setitem__","fill","put","setfield","resize","sort","itemset","copyto"}


def bare(node):
    if isinstance(node,ast.Name):
        return node.id
    if isinstance(node,ast.Attribute):
        return node.attr
    return None


def forbidden_target(node):
    candidates=list(ast.walk(node))
    return any(isinstance(n,ast.Attribute) and n.attr in CONTROL for n in candidates)


def inspect_file(path):
    tree=ast.parse(path.read_text(encoding="utf-8"),filename=str(path))
    violations=[]
    forward=[]
    for node in ast.walk(tree):
        if isinstance(node,(ast.Import,ast.ImportFrom)):
            imports=[node.module] if isinstance(node,ast.ImportFrom) else [x.name for x in node.names]
            for name in (n for n in imports if n):
                if name.split(".")[0] in CONTRANSPORT:
                    violations.append([node.lineno,"hardware or network transport import",name])
        if isinstance(node,ast.Call):
            func=bare(node.func)
            if func in STEP:
                violations.append([node.lineno,"physics step call",func])
            if func=="mj_forward":
                forward.append(node.lineno)
            if func in MUTATORS and (any(forbidden_target(x) for x in node.args[:1]) or
               isinstance(node.func,ast.Attribute) and forbidden_target(node.func.value)):
                violations.append([node.lineno,"actuator array mutator",func])
            if func=="setattr" and len(node.args)>1 and isinstance(node.args[1],ast.Constant) and node.args[1].value in CONTROL:
                violations.append([node.lineno,"actuator field setattr",node.args[1].value])
        if isinstance(node,(ast.Assign,ast.AnnAssign,ast.AugAssign,ast.Delete)):
            targets=node.targets if isinstance(node,(ast.Assign,ast.Delete)) else [node.target]
            for t in targets:
                if forbidden_target(t):
                    violations.append([node.lineno,"actuator array write or deletion",None])
    return violations,forward


def verify(root,listed):
    paths=set((root/"bridge").rglob("*.py"))
    paths.update(root/p for p in listed)
    need(paths,"No bridge code")
    outcomes={}
    for path in sorted(paths):
        rejects,forward=inspect_file(path)
        key=str(path.relative_to(root))
        outcomes[key]=dict(sha256=sha(path),prohibited_operation_candidates=rejects,mj_forward_call_lines=forward)
    total=sum(len(x["prohibited_operation_candidates"]) for x in outcomes.values())
    need(total==0,"Prohibited operation found in bridge source: "+str(outcomes))
    need(sum(bool(x["mj_forward_call_lines"]) for x in outcomes.values())==1,
         "Static forward not isolated to one reviewed implementation")
    return dict(status="PASS",files=outcomes,prohibited_source_operations=total,
                scope="static source check, complements real static execution and before/after ctrl equality",
                actuator_transport_imported=False)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root",required=True,type=Path)
    p.add_argument("--include",nargs="*",default=[])
    opt=p.parse_args()
    r=opt.root.resolve(strict=True)
    x=verify(r,opt.include)
    save(r/"audit/no_actuation_source_audit.json",x)
    print(f"Checked {len(x['files'])} source modules for motion, transport and ctrl writes.",flush=True)
