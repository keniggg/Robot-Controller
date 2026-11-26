"""Index all figure payloads with paths relative to the independent version."""
import hashlib,json,sys
from pathlib import Path
def identity(p,root):
    data=p.read_bytes();return dict(path=p.relative_to(root).as_posix(),bytes=len(data),sha256=hashlib.sha256(data).hexdigest())
def main(fig):
    root=fig.parent;script=identity(fig/'plot.py',root);collect=identity(fig/'collect_sources.py',root)
    files=sorted((fig/'numerical_sources').glob('[0-9][0-9]_*.json'))
    assert len(files)==8
    figures=[]
    for p in files:
        d=json.loads(p.read_bytes())
        for s in d['sources']:
            assert identity(root/s['path'],root)==s
        pics=[fig/('thesis_'+k)/(p.stem+'.'+k) for k in ('png','pdf')]
        assert pics[0].read_bytes()[:8]==b'\x89PNG\r\n\x1a\n' and pics[1].read_bytes().startswith(b'%PDF')
        figures.append(dict(id=d['id'],title=d['title'],files=[identity(i,root) for i in [p]+pics],plot_script=script['path'],script_sha256=script['sha256'],numeric_source_builder=collect,source_count=len(d['sources'])))
    (fig/'figure_manifest.json').write_text(json.dumps(dict(source_version=root.name,figures=figures),ensure_ascii=False,indent=2)+'\n')
if __name__=='__main__':main(Path(__file__).resolve().parent)
