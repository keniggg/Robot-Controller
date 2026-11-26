"""Make a reviewable isolated correction to the three mesh/primitive readers."""
from pathlib import Path
import difflib
here=Path(__file__).resolve().parent
old=(here.parent/'base/evaluate.py').read_text()
before="        matches(g,dict(contype=int(a.get('contype',1)),conaffinity=int(a.get('conaffinity',1)),\n                       type=7 if is_mesh else 6),'GEOM_MASK_TYPE')"
after="""        # The frozen MJCF uses mesh inference, explicit boxes and an unnamed default sphere.
        # Reject any other primitive until its type and dimensions have a defined comparison.
        source_type=a.get('type','mesh' if is_mesh else 'sphere')
        mj_type={'mesh':7,'box':6,'sphere':2}[source_type]
        require(is_mesh==(source_type=='mesh'),'GEOM_RESOURCE')
        matches(g,dict(contype=int(a.get('contype',1)),conaffinity=int(a.get('conaffinity',1)),
                       type=mj_type),'GEOM_MASK_TYPE')"""
size_old="            numbers(g['size_m'],nums(a['size']),'BOX_SIZE')"
size_new="""            sizes=nums(a['size'])
            require(len(sizes)=={'box':3,'sphere':1}[source_type],'PRIMITIVE_SIZE_DIMENSION')
            numbers(g['size_m'],sizes+[0.]*(3-len(sizes)),'PRIMITIVE_SIZE')"""
assert old.count(before)==old.count(size_old)==1
new=old.replace(before,after).replace(size_old,size_new)
(here/'evaluate.py').open('x').write(new)
(here/'change.diff').open('x').writelines(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile='checks/base/evaluate.py',tofile='checks/geometry_reader/evaluate.py'))
