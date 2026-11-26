"""Deterministic software checks; no archive, labels, or dynamic simulator."""
import json
import cv2
import numpy as np

from mask_propagation import AffineChain, ReferenceChainError, cumulative_transform, render_anchor


def equal(actual, expected):
    np.testing.assert_array_equal(actual, expected)


def raises(action):
    try:
        action()
    except ReferenceChainError:
        return
    raise AssertionError("Missing expected failed-closed reference check")


def main():
    shape = (25, 30)
    seed = np.zeros(shape, dtype=bool)
    seed[6:9, 5:8] = True
    small = np.array([[1., 0., .26], [0., 1., .24]])
    old, chain = seed.copy(), AffineChain()
    chain.reset(10, seed)
    for i in range(11, 15):
        old = render_anchor(old, small, shape)
        proposal, c = chain.propose(i-1, i, small, shape)
        chain.commit(i,c)
    expected = np.zeros(shape, dtype=bool)
    expected[7:10, 6:9] = True
    equal(proposal, expected)
    equal(old, seed)
    np.testing.assert_allclose(chain.matrix[:2,2], [1.04, .96], rtol=0., atol=1e-15)
    equal(proposal, render_anchor(seed, [[1,0,1.04],[0,1,.96]], shape))

    # Noncommuting transforms preserve OpenCV's source-to-destination convention.
    translate = np.array([[1,0,4],[0,1,2],[0,0,1]])
    rotate = np.array([[0,-1,20],[1,0,0],[0,0,1]])
    product = cumulative_transform(rotate, translate)
    equal(product @ np.array([5,6,1]), np.array([12,9,1]))
    assert not np.array_equal(product, translate @ rotate)
    raster = render_anchor(seed, product, shape)
    equal(raster, cv2.warpAffine(seed.astype(np.uint8), np.linalg.inv(product)[:2],
        (30,25), flags=cv2.INTER_NEAREST|cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_CONSTANT).astype(bool))

    # Reset breaks history, an unobserved intermediate exposure is not an edge,
    # and an invalid proposal does not mutate the reference.
    new_seed = np.zeros(shape, dtype=bool)
    new_seed[12:15, 12:15] = True
    chain.reset(20,new_seed)
    identity = np.eye(3)
    raises(lambda: chain.propose(19,24,identity,shape))
    raises(lambda: chain.propose(20,24,np.full((2,3),np.nan),shape))
    p,c = chain.propose(20,24,identity,shape)
    equal(p,new_seed)
    assert chain.reference_frame_id==20
    chain.commit(24,c)
    raises(lambda: chain.propose(20,25,identity,shape))
    chain.clear()
    raises(lambda: chain.propose(24,29,identity,shape))

    # Image edge behavior and potential historical-crop recovery are explicit.
    h = np.array([[1.,0.,-9.],[0.,1.,0.],[0.,0.,1.]])
    gone = render_anchor(seed,h,shape)
    assert not gone.any()
    equal(render_anchor(seed,cumulative_transform(np.linalg.inv(h),h),shape),seed)
    assert not render_anchor(gone,np.linalg.inv(h),shape).any()
    print(json.dumps({
        "status":"PASS", "asset_scope":"deterministic software fixtures",
        "tests":["accumulate_subpixel", "matrix_order_and_inverse_flag", "detector_reset",
                 "actual_reference_and_failure_chain", "constant_zero_border_and_history_crop"],
        "new_physical_groups":0, "mujoco_steps":0, "yolo_calls":0,
    }, indent=2))


if __name__ == "__main__":
    main()
