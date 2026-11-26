"""Actual OpenCV resampling geometry, not assertions mirroring division."""
import ast
from pathlib import Path
import cv2
import numpy as np
import pytest

PATH=Path(__file__).with_name('charuco_tracker_pixel_center_candidate.py')
tree=ast.parse(PATH.read_text())
helpers=ast.Module(body=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in ['prepare_detection_image','rescale_corners_to_source']],type_ignores=[])
ns={'np':np,'cv2':cv2};exec(compile(helpers,str(PATH),'exec'),ns)

@pytest.mark.parametrize('scale',[1.,1.5,2.,3.,4.])
@pytest.mark.parametrize('offset',[(0,0),(20,10)])
def test_real_resize_and_localized_intersection_returns_original_source(scale,offset):
    h,w=240,320
    y,x=np.mgrid[:h,:w]
    image=np.where((x<w//2)==(y<h//2),255,0).astype('uint8')
    ox,oy=offset
    crop=image[oy:h-oy if oy else h,ox:w-ox if ox else w]
    up,actual=ns['prepare_detection_image'](crop,scale)
    seed=np.array([[[up.shape[1]/2-.5,up.shape[0]/2-.5]]],np.float32)
    located=cv2.cornerSubPix(up,seed,(5,5),(-1,-1),(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,100,1e-7))
    restored=ns['rescale_corners_to_source'](located,actual,offset)
    np.testing.assert_allclose(restored,[[[159.5,119.5]]],rtol=0,atol=2e-5)

def test_no_corners_remain_missing():
    assert ns['rescale_corners_to_source'](None,3.,(20,10)) is None

def test_one_times_preserves_original_coordinates_and_shape():
    x=np.array([[[2.25,3.75],[7.125,19.5]]],np.float32)
    np.testing.assert_array_equal(ns['rescale_corners_to_source'](x,1),x)

def test_candidate_changes_only_inverse_mapping_line():
    original=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/src/real-arm/alicia_d_calibration/scripts/charuco_tracker.py').read_text()
    old='    restored = np.asarray(corners, dtype=np.float32) / float(scale)'
    new='    restored = (np.asarray(corners, dtype=np.float32) + 0.5) / float(scale) - 0.5'
    assert original.count(old)==1
    assert original.replace(old,new)==PATH.read_text()
