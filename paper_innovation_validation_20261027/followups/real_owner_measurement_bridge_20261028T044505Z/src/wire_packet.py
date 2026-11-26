"""Bounded detached queue packets; no SDK handles reach the writer process."""
import base64,json,struct
import numpy as np
from bridge_contract import canonical,sha
def freeze(event,arrays=None,blobs=None,*,maximum):
    arrays=arrays or {};blobs=blobs or {};total=0;packed={}
    for name,a in arrays.items():
        if not name.isidentifier():raise ValueError('flat attachment identity required')
        a=np.asarray(a)
        if a.dtype.hasobject or a.ndim not in (2,3):raise ValueError('only numerical image arrays')
        total+=a.nbytes
        if total>maximum:raise ValueError('event image bound exceeded')
        raw=a.tobytes(order='C')
        packed[name]=dict(dtype=a.dtype.str,shape=list(a.shape),data_sha256=sha(raw),base64=base64.b64encode(raw).decode())
    documents={}
    for name,raw in blobs.items():
        if not name or '/' in name or '\\' in name or name in ('.','..'):raise ValueError('flat blob name required')
        if not isinstance(raw,bytes):raise ValueError('blob must be original bytes')
        total+=len(raw)
        if total>maximum:raise ValueError('event byte bound exceeded')
        documents[name]=dict(sha256=sha(raw),base64=base64.b64encode(raw).decode())
    packet=canonical(dict(event=event,arrays=packed,blobs=documents))
    if len(packet)>maximum:raise ValueError('serialized event exceeds queue bound')
    return packet
def thaw(packet):
    x=json.loads(packet);arrays={};blobs={}
    for name,v in x['arrays'].items():
        raw=base64.b64decode(v['base64'],validate=True)
        if sha(raw)!=v['data_sha256']:raise ValueError('array wire SHA mismatch')
        dtype=np.dtype(v['dtype'])
        if dtype.hasobject:raise ValueError('object dtype refused')
        arrays[name]=np.frombuffer(raw,dtype=dtype).reshape(v['shape'])
    for name,v in x['blobs'].items():
        raw=base64.b64decode(v['base64'],validate=True)
        if sha(raw)!=v['sha256']:raise ValueError('blob wire SHA mismatch')
        blobs[name]=raw
    return x['event'],arrays,blobs
