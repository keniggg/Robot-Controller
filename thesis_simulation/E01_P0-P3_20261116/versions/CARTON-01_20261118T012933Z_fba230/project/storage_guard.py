from pathlib import Path
import json,os,subprocess
def verify(root):
 root=Path(root).resolve()
 binding=json.loads((root/'storage_binding.json').read_text())
 m=json.loads(subprocess.check_output(['findmnt','-J','-T',str(root),'-o','TARGET,SOURCE,FSTYPE,UUID,OPTIONS'],text=True))['filesystems'][0]
 expected=binding['mount']
 for key in ('target','source','fstype','uuid'):
  if m[key]!=expected[key]:raise RuntimeError('storage identity changed: '+key)
 if 'rw' not in m['options'].split(','):raise RuntimeError('selected SSD is read-only; stop, no fallback')
 st=os.statvfs(root)
 if st.f_bavail*st.f_frsize<2*1024**3:raise RuntimeError('SSD free space below bounded pilot reserve; stop without cleanup')
 return m
