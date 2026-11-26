"""Pure four-frustum-plane bound for the observed D405 rectified pinhole geometry."""
import math
import numpy as np


def _finite_array(value, shape, name):
    array = np.asarray(value, dtype=float)
    if array.shape != shape or not np.isfinite(array).all():
        raise ValueError('Invalid ' + name)
    return array


def check_camera(model):
    evidence = model.evidence
    camera = evidence['color_intrinsics']
    rect = evidence['rectification']
    intr = model.intrinsics
    if (model.backend_sdk_version != '2.56.5' or model.sdk.__version__ != '2.56.5'
            or evidence.get('sdk_version') != '2.56.5' or rect.get('sdk_version') != '2.56.5'
            or evidence.get('source') != 'realsense_runtime' or evidence.get('camera_frame') != 'camera_link'
            or rect.get('schema') != 'rgbd_sdk_pair_rectification_v1' or rect.get('enabled') is not True
            or rect.get('physical_camera_axes_changed') is not False or rect.get('output_intrinsics') != camera
            or camera.get('model') != 'none' or intr.model != model.sdk.distortion.none
            or (camera['width'], camera['height']) != (653,489)
            or (intr.width, intr.height) != (camera['width'], camera['height'])):
        raise ValueError('Unsupported camera model, SDK, rectification, or camera axes')
    expected = _finite_array([camera[k] for k in ('fx','fy','cx','cy')], (4,), 'color intrinsics')
    actual = _finite_array([intr.fx,intr.fy,intr.ppx,intr.ppy], (4,), 'SDK intrinsics')
    if (not np.array_equal(expected, actual) or np.any(expected[:2] <= 0)
            or np.any(expected[2:] < 0) or np.any(expected[2:] >= [intr.width,intr.height])
            or np.any(_finite_array(camera['coeffs'], (5,), 'color distortion') != 0.)
            or np.any(_finite_array(intr.coeffs, (5,), 'SDK distortion') != 0.)):
        raise ValueError('Unsupported intrinsics or nonzero distortion')
    return camera


def board_rectangle(model, taylor, radius, original_pixel):
    """Intersect two independent outer bounds, preserving the complete original rectangle on failure."""
    camera = check_camera(model)
    if radius != math.radians(4.8):
        raise ValueError('This offline candidate supports only the 4.8-degree L1 domain')
    current = _finite_array(original_pixel, (2,2), 'original projection rectangle')
    if np.any(current[:,0] > current[:,1]):
        raise ValueError('Original enclosure is inverted')
    points = _finite_array(taylor['corner_nominal_xyz_m'], (4,3), 'nominal corner coordinates')
    jac = _finite_array(taylor['corner_jacobian_xyz_per_joint'], (4,3,6), 'corner Jacobian')
    hessian = _finite_array(taylor['corner_hessian_entry_vector_norm_bound_m'], (4,), 'Hessian bound')
    low = _finite_array(taylor['corner_lower_xyz_m'], (4,3), 'camera coordinate lower bounds')
    high = _finite_array(taylor['corner_upper_xyz_m'], (4,3), 'camera coordinate upper bounds')
    if np.any(low > points) or np.any(points > high) or np.any(hessian < 0.) or np.min(low[:,0]) < .12:
        raise ValueError('Invalid Taylor enclosure or board depth below 120 mm')

    # In camera_link, optical depth is x, and the undistorted pixel coordinates are
    # u=cx-fx*y/x and v=cy-fy*z/x. For positive depth each border is a halfspace.
    width, height = camera['width'],camera['height']
    fx,fy,cx,cy = (camera[k] for k in ('fx','fy','cx','cy'))
    # Model the SDK conversion to binary32, normalized division and f*r+c. gamma
    # deliberately covers eight multiplicative roundings, including the denominator.
    max_ratio = max(np.max(abs(low[:,1:])),np.max(abs(high[:,1:]))) / np.min(low[:,0])
    eps = float(np.finfo(np.float32).eps)
    pixel_roundoff = (((1+eps)/(1-eps))**8-1) * (1+max(cx,cy)+max(fx,fy)*max_ratio) + 1.e-6
    if not np.isfinite(pixel_roundoff) or pixel_roundoff >= .01:
        raise ValueError('Unsupported precision range')
    remainder = .5 * radius**2 * hessian + 1.e-9

    def lower_signed_distance(edge):
        normals = np.array([[cx-edge,-fx,0], [width-1-cx-edge,fx,0],
                            [cy-edge,0,-fy], [height-1-cy-edge,0,fy]])
        # The support function of the joint L1 ball is the infinity norm of
        # the directional derivative. Bound the componentwise Hessian by ||n||_1.
        linear = np.einsum('dk,cki->cdi', normals, jac)
        signed = points @ normals.T - radius*np.max(abs(linear),axis=2)
        signed -= remainder[:,None]*np.sum(abs(normals),axis=1)[None,:]
        if not np.isfinite(signed).all():
            raise ValueError('Nonfinite frustum bound')
        return np.nextafter(signed,-np.inf).min()

    floor = 20.+pixel_roundoff
    if lower_signed_distance(floor) <= 0:
        return current.copy()
    upper = min(width-1,height-1)/2.
    for _ in range(56):
        middle = (floor+upper)/2.
        if lower_signed_distance(middle) > 0.:
            floor = middle
        else:
            upper = middle
    edge = np.nextafter(floor-pixel_roundoff,-np.inf)
    rect = np.array([[max(current[0,0],edge),min(current[0,1],np.nextafter(width-1-edge,np.inf))],
                     [max(current[1,0],edge),min(current[1,1],np.nextafter(height-1-edge,np.inf))]])
    if np.any(rect[:,0] > rect[:,1]):
        raise ValueError('Inconsistent independent projection enclosures')
    return rect
