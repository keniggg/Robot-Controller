"""Explicit CPU forward kernel adapter for unchanged GraspNet network code.

Not a fake predictor and not a trained-network replacement. The official
extension refuses CPU execution. These forward loops preserve its sampling,
strict boundary and padding rules; GPU equivalence remains unqualified.
"""
import ctypes
import math
import sys
from types import ModuleType


class PointNetCPU(ModuleType):
    def __init__(self, library):
        super().__init__('pointnet2._ext')
        import torch
        self.torch = torch
        self.lib = ctypes.CDLL(str(library))
        ptr = ctypes.c_void_p; integer = ctypes.c_int; single = ctypes.c_float
        self.lib.cpu_fps.argtypes = [integer]*3+[ptr]*2
        self.lib.cpu_query.argtypes = [integer]*4+[single]*3+[ptr]*4
        self.lib.cpu_three_nn.argtypes = [integer]*3+[ptr]*4
        for name in ('cpu_fps','cpu_query','cpu_three_nn'):
            getattr(self.lib,name).restype = None
        self.calls = {}

    def check(self, value, ndim, dtype=None):
        t = self.torch
        if (value.device.type != 'cpu' or value.dtype != (dtype or t.float32)
                or value.ndim != ndim or not value.is_contiguous()
                or value.requires_grad or any(n<=0 for n in value.shape)):
            raise ValueError('CPU inference requires contiguous nonempty correctly typed tensors without gradients')
        if not t.isfinite(value).all():
            raise ValueError('nonfinite kernel input')
        return value

    def points(self, value):
        self.check(value,3)
        if value.shape[-1] != 3:raise ValueError('point coordinates must be B,N,3')

    def count(self, name):
        self.calls[name] = self.calls.get(name,0)+1

    def furthest_point_sampling(self, xyz, npoint):
        self.points(xyz)
        if type(npoint) is not int or not 0<npoint<=xyz.shape[1]:
            raise ValueError('finite sampling count within input size required')
        out=self.torch.zeros((xyz.shape[0],npoint),dtype=self.torch.int32)
        self.lib.cpu_fps(xyz.shape[0],xyz.shape[1],npoint,xyz.data_ptr(),out.data_ptr())
        self.count('fps');return out

    def query(self, center, xyz, radius, samples, rotations=None, hmin=0., hmax=0.):
        self.points(center);self.points(xyz)
        if (center.shape[0]!=xyz.shape[0] or type(samples) is not int or not 0<samples<=10000
                or not math.isfinite(radius) or radius<=0.):raise ValueError('invalid query')
        if rotations is not None:
            self.check(rotations,3)
            if (rotations.shape!=(*center.shape[:2],9) or not math.isfinite(hmin)
                    or not math.isfinite(hmax) or hmin>=hmax):raise ValueError('invalid cylinder')
        out=self.torch.zeros((*center.shape[:2],samples),dtype=self.torch.int32)
        self.lib.cpu_query(xyz.shape[0],xyz.shape[1],center.shape[1],samples,radius,hmin,hmax,
            center.data_ptr(),xyz.data_ptr(),rotations.data_ptr() if rotations is not None else None,out.data_ptr())
        self.count('cylinder' if rotations is not None else 'ball');return out

    def ball_query(self, center, xyz, radius, samples):
        return self.query(center,xyz,radius,samples)

    def cylinder_query(self, center, xyz, rotations, radius, hmin, hmax, samples):
        return self.query(center,xyz,radius,samples,rotations,hmin,hmax)

    def gather(self, features, idx):
        self.check(features,3);self.check(idx,idx.ndim,self.torch.int32)
        if (idx.ndim not in (2,3) or idx.shape[0]!=features.shape[0]
                or idx.min()<0 or idx.max()>=features.shape[2]):raise ValueError('invalid gather index')
        flat=idx.reshape(idx.shape[0],-1).long()
        selected=self.torch.gather(features,2,flat[:,None,:].expand(-1,features.shape[1],-1))
        return selected.reshape(features.shape[0],features.shape[1],*idx.shape[1:])

    def gather_points(self, features, idx):
        self.count('gather');return self.gather(features,idx)

    def group_points(self, features, idx):
        self.count('group');return self.gather(features,idx)

    def three_nn(self, unknown, known):
        self.points(unknown);self.points(known)
        if unknown.shape[0]!=known.shape[0] or known.shape[1]<3:raise ValueError('three neighbors required')
        dist=self.torch.empty_like(unknown);idx=self.torch.zeros_like(unknown,dtype=self.torch.int32)
        self.lib.cpu_three_nn(unknown.shape[0],unknown.shape[1],known.shape[1],
            unknown.data_ptr(),known.data_ptr(),dist.data_ptr(),idx.data_ptr())
        self.count('three_nn');return dist,idx

    def three_interpolate(self, features, idx, weight):
        self.check(weight,3)
        if weight.shape!=idx.shape or idx.shape[-1]!=3:raise ValueError('three weighted neighbors required')
        chosen=self.gather(features,idx)
        out=chosen[:,:,:,0]*weight[:,None,:,0]+chosen[:,:,:,1]*weight[:,None,:,1]
        self.count('interpolate');return out+chosen[:,:,:,2]*weight[:,None,:,2]

    def __getattr__(self, name):
        if name.endswith('_grad'):
            raise RuntimeError('CPU adapter is inference-only; training is not implemented')
        raise AttributeError(name)


def install(library):
    if 'pointnet2._ext' in sys.modules:
        raise RuntimeError('refusing to replace an already installed pointnet extension')
    result=PointNetCPU(library);sys.modules['pointnet2._ext']=result
    return result
