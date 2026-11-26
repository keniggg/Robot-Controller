"""Summarize actual traced child filesystem/network/process operations."""
import ast
import os
from pathlib import Path
import re

MUTATIONS={'mkdir','mkdirat','rmdir','rename','renameat','renameat2','unlink','unlinkat','symlink','symlinkat','link','linkat','truncate','chmod','fchmodat','utime','utimes','utimensat'}
FD_WRITES={'write','writev','pwrite64','ftruncate','fchmod','fsync','fdatasync'}
NETWORK={'socket','connect','bind','sendto','recvfrom'}
READ_ONLY_METADATA={'stat','lstat','fstat','newfstatat','readlink','readlinkat','access','faccessat'}


def summarize(path,initial_cwd,boundary):
    cwd=str(initial_cwd);root=Path(boundary).resolve();pending={}
    reads={};writes={};mutations={};network=[];execs=[];outside=[];unresolved=[];interrupted=[];exits=[]
    def count(group,p):group[p]=group.get(p,0)+1
    def absolute(p,args=''):
        p=p.removesuffix(' (deleted)') if hasattr(p,'removesuffix') else p[:-10] if p.endswith(' (deleted)') else p
        if p.startswith(('pipe:[','socket:[','anon_inode:')):return None
        if p.startswith('/') :return os.path.normpath(p)
        first=args.split('"',1)[0];fd=re.search(r'<(/[^>]*)>',first)
        return os.path.normpath(os.path.join(fd.group(1) if fd else cwd,p))
    def check(p,line):
        if p is None or p=='/dev/null':return
        try:Path(p).relative_to(root)
        except ValueError:outside.append(dict(path=p,line=line))
    for raw in Path(path).read_text(errors='replace').splitlines():
        match=re.match(r'^\s*(\d+)\s+(.*)$',raw)
        if not match:continue
        pid,body=match.groups()
        if body.startswith('+++ killed by ') or body.startswith('+++ exited with '):
            prefix=pending.get(pid,'');op=re.match(r'(\w+)\(',prefix)
            # Only a proven process termination plus a read-only metadata call
            # resolves this case. An interrupted mutation stays unknown.
            if op and op.group(1) in READ_ONLY_METADATA:
                interrupted.append(dict(pid=pid,call=pending.pop(pid),termination=raw,
                    conclusion='terminated read-only metadata syscall; no mutation'))
            elif op and op.group(1) in ('exit','exit_group'):
                exits.append(dict(pid=pid,call=pending.pop(pid),termination=raw))
            continue
        resumed=re.match(r'<\.\.\. \w+ resumed>(.*)$',body)
        if resumed:
            if pid not in pending:unresolved.append(raw);continue
            body=pending.pop(pid)+resumed.group(1)
        if '<unfinished ...>' in body:
            pending[pid]=body.split('<unfinished ...>',1)[0];continue
        m=re.match(r'(\w+)\((.*)\)\s+=\s+(.+)$',body)
        if not m:continue
        op,args,result=m.groups()
        if op in NETWORK:network.append(raw)  # Count kernel attempts, including refused/failed calls.
        if result.startswith('-1'):continue
        if result.startswith('?'):
            pending[pid]=body;continue  # Never infer success from unknown result.
        strings=[]
        for token in re.findall(r'"(?:[^"\\]|\\.)*"',args):
            try:strings.append(ast.literal_eval(token))
            except (ValueError,SyntaxError):pass
        if op in ('execve','execveat'):
            execs.append(dict(executable=strings[0] if strings else None,line=raw))
        if op=='chdir' and strings:cwd=absolute(strings[0]);continue
        if op=='fchdir':
            fd=re.search(r'<(/[^>]*)>',args)
            if fd:cwd=absolute(fd.group(1))
            else:unresolved.append(raw)
            continue
        if op in ('open','openat','creat') and strings:
            p=absolute(strings[0],args)
            if any(flag in args for flag in ('O_WRONLY','O_RDWR','O_CREAT','O_TRUNC','O_APPEND')) or op=='creat':
                count(writes,p);check(p,raw)
            else:count(reads,p)
        elif op in FD_WRITES:
            fd=re.match(r'\d+<([^>]+)>',args)
            if fd:
                p=absolute(fd.group(1));count(writes,p or 'nonpersistent_ipc');check(p,raw)
            else:unresolved.append(raw)
        elif op in MUTATIONS:
            if not strings:unresolved.append(raw);continue
            # Symlink target is a reference, not a write; destination is authoritative.
            chosen=strings[1:] if op in ('symlink','symlinkat') else strings[:2] if op.startswith(('rename','link')) else strings[:1]
            for text in chosen:
                p=absolute(text,args);count(mutations,p);check(p,raw)
    for pid,prefix in pending.items():
        op=re.match(r'(\w+)\(',prefix)
        if op and op.group(1) in NETWORK:network.append('unfinished network syscall pid='+pid+' '+prefix)
    return dict(read_open_paths=reads,write_paths=writes,mutation_paths=mutations,
        outside_persistent_writes=outside,actual_network_syscalls=network,actual_execs=execs,
        unresolved_relevant_lines=unresolved,pending_unfinished_lines=pending,
        terminated_readonly_syscalls=interrupted,
        completed_process_exits=exits,
        scope='successful filesystem mutations plus all kernel network attempts, including failures; Python audit separately records pre-syscall refusals and exact module origins')
