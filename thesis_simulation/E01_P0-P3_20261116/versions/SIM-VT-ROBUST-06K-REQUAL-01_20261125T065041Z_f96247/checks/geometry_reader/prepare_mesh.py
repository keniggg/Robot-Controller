"""Compare oriented STL facets by frozen file order at the original rounding allowance."""
from pathlib import Path
import difflib
here=Path(__file__).resolve().parent
old=(here.parent/'base/mesh_frames.py').read_text()
start=old.index('    flat,inv=np.unique(')
end=old.index('def validate_frames',start)
replace="""    # STL stores oriented triangle soup. These frozen MJB meshes preserve face order.
    # Resolving every rounded vertex to just its nearest original coordinate can
    # combine distinct source vertices. Pair each indexed facet with its source
    # facet and check the three oriented corners, preserving multiplicity.
    actual=transformed[faces]
    errors=np.minimum.reduce([
        np.linalg.norm(actual-np.roll(pts,shift,axis=1),axis=2).max(axis=1)
        for shift in range(3)
    ])
    require(np.isfinite(errors).all() and np.all(errors<=atol),'ORIENTED_STL_FACETS')
    return float(errors.max()),float(atol)
"""
new=(old[:start]+replace+'\n'+old[end:]).replace('    from scipy.spatial import cKDTree\n','')
(here/'mesh_frames.py').open('x').write(new)
(here/'mesh_change.diff').open('x').writelines(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile='checks/base/mesh_frames.py',tofile='checks/geometry_reader/mesh_frames.py'))
