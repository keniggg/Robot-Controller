"""Bounded pure ROS1 wire decoders for the two declared context message types.

No ROS import or connection. The caller must bind type/definition hash/MD5 and
publisher separately. ROS header time is not an exposure timestamp.
"""
import struct,math
class WireError(ValueError):pass
def decode(raw,kind):
    if not isinstance(raw,bytes) or len(raw)>4*1024*1024:raise WireError('invalid context byte bound')
    offset=0
    def take(fmt):
        nonlocal offset
        n=struct.calcsize(fmt)
        if offset+n>len(raw):raise WireError('truncated wire message')
        x=struct.unpack_from(fmt,raw,offset);offset+=n;return x
    def size():
        n=take('<I')[0]
        if n>len(raw):raise WireError('invalid wire length')
        return n
    def string():
        nonlocal offset
        n=size()
        if offset+n>len(raw):raise WireError('truncated string')
        v=raw[offset:offset+n].decode('utf8');offset+=n;return v
    def header():
        seq,sec,ns=take('<III')
        if ns>=10**9:raise WireError('invalid ROS nanoseconds')
        return dict(header_seq=seq,stamp_ns=sec*10**9+ns,frame_id=string())
    def array():
        n=size();v=list(take('<'+'d'*n))
        if not all(math.isfinite(x) for x in v):raise WireError('nonfinite values')
        return v
    if kind=='sensor_msgs/JointState':
        value=header();value.update(names=[string() for _ in range(size())],positions=array(),velocities=array(),efforts=array())
        if len(value['names'])!=len(value['positions']):raise WireError('joint names/positions mismatch')
    elif kind=='tf2_msgs/TFMessage':
        value=[]
        for _ in range(size()):
            row=header();row['child']=string();v=take('<7d')
            if not all(math.isfinite(x) for x in v):raise WireError('nonfinite transform')
            row.update(translation_m=list(v[:3]),quaternion_xyzw=list(v[3:]));value.append(row)
    else:raise WireError('unregistered wire type')
    if offset!=len(raw):raise WireError('trailing context bytes')
    return value
