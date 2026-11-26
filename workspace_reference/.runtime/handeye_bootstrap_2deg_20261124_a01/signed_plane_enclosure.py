"""Conservative support-plane clearance over a full revolute-joint L1 ball.

Pure arithmetic. No policy thresholds, ROS, devices, state writes or commands.
A Cartesian corner is a sum of fixed-length vectors rotated by upstream
unit-axis rotations. Each joint appears at most once in each term. Every
mixed or repeated second derivative has norm <= sum of the vector lengths.
Taylor's integral remainder is therefore <= H*||dq||_1**2/2. The first-order
signed distance support is rho*max_i |n dot (axis_i cross (p-origin_i))|.
"""
import numpy as np

def clearance_enclosure(fk, q, corners, normal, offset, radius):
    q=np.asarray(q,dtype=float);corners=np.asarray(corners,dtype=float)
    normal=np.asarray(normal,dtype=float)
    if (q.shape!=(6,) or corners.ndim!=2 or corners.shape[1]!=3 or len(corners)<1
            or normal.shape!=(3,) or not np.isfinite(q).all()
            or not np.isfinite(corners).all() or not np.isfinite(normal).all()
            or not np.isfinite([offset,radius]).all() or radius<=0
            or abs(np.linalg.norm(normal)-1)>1e-9):
        raise RuntimeError('invalid signed-plane enclosure input')
    tool=fk(q);points=corners@tool[:3,:3].T+tool[:3,3]
    if not np.isfinite(points).all():
        raise RuntimeError('nonfinite signed-plane FK')
    T=np.eye(4);J=np.zeros((len(corners),6));seen=[];length=0.
    for origin,index,axis in fk.chain:
        origin=np.asarray(origin)
        if (origin.shape!=(4,4) or not np.isfinite(origin).all()
                or not np.allclose(origin[3],[0,0,0,1],rtol=0,atol=1e-10)
                or not np.allclose(origin[:3,:3].T@origin[:3,:3],np.eye(3),rtol=0,atol=1e-8)
                or abs(np.linalg.det(origin[:3,:3])-1)>1e-8):
            raise RuntimeError('signed-plane chain requires proper rigid origins')
        length+=np.linalg.norm(origin[:3,3]);T=T@origin
        if index is not None:
            if index not in range(6) or index in seen:
                raise RuntimeError('signed-plane chain joint index is repeated or unsupported')
            axis=np.asarray(axis,dtype=float)
            if axis.shape!=(3,) or not np.isfinite(axis).all() or abs(np.linalg.norm(axis)-1)>1e-9:
                raise RuntimeError('signed-plane chain requires a unit revolute axis')
            seen.append(index)
            J[:,index]=np.cross(T[:3,:3]@axis,points-T[:3,3])@normal
            x,y,z=axis;K=np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])
            R=np.eye(3)+np.sin(q[index])*K+(1-np.cos(q[index]))*(K@K)
            T[:3,:3]=T[:3,:3]@R
    if sorted(seen)!=list(range(6)) or not np.allclose(T,tool,rtol=0,atol=1e-10):
        raise RuntimeError('signed-plane chain and FK disagree')
    H=length+np.linalg.norm(corners,axis=1)
    nominal=points@normal+offset
    first=radius*np.max(np.abs(J),axis=1)
    remainder=.5*H*radius*radius
    # Same 1 nm inward numerical allowance as the original guard. nextafter
    # provides one more directed rounding step on the computed lower bound.
    lower=np.nextafter(nominal-first-remainder-1e-9,-np.inf)
    if not np.isfinite(lower).all():raise RuntimeError('nonfinite signed-plane bound')
    return dict(lower_per_corner_m=lower.tolist(),nominal_per_corner_m=nominal.tolist(),
                jacobian_m_per_rad=J.tolist(),hessian_entry_norm_bound_m=H.tolist(),
                first_order_allowance_m=first.tolist(),second_order_allowance_m=remainder.tolist(),
                full_l1_radius_rad=float(radius),numerical_inward_margin_m=1e-9,
                derivation='exact signed-distance Jacobian + global integral Hessian bound',
                physical_model_accuracy_certified=False)
