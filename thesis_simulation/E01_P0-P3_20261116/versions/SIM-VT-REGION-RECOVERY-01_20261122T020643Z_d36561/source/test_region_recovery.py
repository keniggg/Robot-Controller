"""Software-only semantic fixtures. No archive truth or physical simulations."""
from types import SimpleNamespace

import numpy as np

from region_recovery import appearance_vote, recover
from region_support_q2 import lab_bins


def checks():
    bins = np.array([[0,1,2,3]])
    ref = SimpleNamespace(target=np.array([.50,.24,.00,.10]),
                          context=np.array([.25,.12,.00,.21]), odds=2., n=16,
                          anchor_status='REFERENCE_AVAILABLE')
    assert appearance_vote(bins, ref).tolist() == [[True, True, False, False]]
    shape = (49,73)
    rgb = np.full((*shape,3), (60,124,177),dtype=np.uint8)
    rgb[:,46:] = (185,174,93)
    lab = lab_bins(rgb,16)
    ref.target = np.zeros(16**3)
    ref.context = np.zeros(16**3)
    ref.target[int(lab[1,1])] = 1.
    ref.context[int(lab[1,-1])] = 1.
    base = np.zeros(shape,dtype=bool)
    base[16:33,22:36] = True
    depth = np.full(shape,.45,dtype=np.float32)
    depth[:,46:] += .02
    support = np.ones(shape,dtype=bool)
    meta = dict(camera_intrinsics={"fx":300.,"fy":300.,"cx":36.,"cy":24.,"width":73,"height":49,
                  "depth_unit":"m","pixel_convention":"integer coordinates at pixel centers, x right and y down"})
    settings = {'radius_px':21,'seed_radius_px':21,'depth_min_m':.03,'depth_max_m':2.,
                'axial_floor_m':.008,'axial_fraction':.02,'normal_dot_min':.8660254037844386,'plane_pixel_footprint':1.}
    masks, diag = recover(base,rgb,depth,support,meta,ref,settings,True)
    assert diag['geometry_status']=='EVALUATED'
    assert masks['joint'].any() and masks['search'][:,46:].any() and not masks['joint'][:,46:].any()
    assert not masks['geometry'][:,46:].any()
    assert np.array_equal(masks['joint'],masks['appearance'] & masks['geometry'])
    assert np.array_equal(masks['unknown'],masks['search'] & ~masks['joint'])
    assert not (masks['search'] & base).any() and np.array_equal(masks['base'],base)
    masks,_ = recover(base,rgb,depth,support,meta,ref,settings,False)
    assert not masks['joint'].any() and np.array_equal(masks['base'],base)
    ref.target = None
    support[:,:] = False
    masks,diag = recover(base,rgb,depth,support,meta,ref,settings,True)
    assert not masks['appearance'].any() and not masks['geometry'].any() and masks['unknown'].any()
    assert diag['geometry_status']=='NO_MASK_INTERIOR_WITH_STABLE_RGBD_NORMAL'
    print('PASS Q2 vote boundary, bounded planar candidate, depth step, exact intersection, anchor passthrough, unknown')


if __name__=='__main__':
    checks()
