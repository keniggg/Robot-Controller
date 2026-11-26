"""Future no-load bridge for an independently admitted, already loaded native process.
The host attests maps/hashes and passes an existing MuJoCo module, model, private
main MjData, validated native library handle, frozen row zero and process run ID.
This function neither loads a model/library nor calls a trajectory/step entry.
"""
import ctypes as C
import io,json
from pathlib import Path
from evidence import basis,sha,require
from static_producer import equilibrium_state

def collect(mj, model, main, native, pinned_handle_digest, observed_mapped_digest, process_instance):
    import numpy as np
    require(process_instance and len(pinned_handle_digest)==64 and pinned_handle_digest==observed_mapped_digest,
            'unattested runtime library supplied by host')
    from evaluate import refs
    eq,expected=equilibrium_state(mj,model,main,refs()[0])
    qptr=C.POINTER(C.c_double); iptr=C.POINTER(C.c_int)
    m=C.c_void_p(model._address);d=C.c_void_p(main._address)
    native.k06_inspect_compiled_model.argtypes=[C.c_void_p];native.k06_inspect_compiled_model.restype=C.c_void_p
    native.json_object_to_json_string_ext.argtypes=[C.c_void_p,C.c_int];native.json_object_to_json_string_ext.restype=C.c_char_p
    native.json_object_put.argtypes=[C.c_void_p];native.json_object_put.restype=C.c_int
    obj=native.k06_inspect_compiled_model(m);require(obj,'native field extraction')
    try:fields=json.loads(native.json_object_to_json_string_ext(obj,0))
    finally:native.json_object_put(obj)
    bodies=[mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,i) for i in range(model.nbody)]
    frames=[dict(name=bodies[i],parent=bodies[int(model.body_parentid[i])],pos=model.body_pos[i].tolist(),quat=model.body_quat[i].tolist()) for i in range(1,model.nbody)]
    require(model.ncam==1,'unexpected camera')
    camera=dict(name=mj.mj_id2name(model,mj.mjtObj.mjOBJ_CAMERA,0),mode=int(model.cam_mode[0]),body=bodies[int(model.cam_bodyid[0])],
                resolution=model.cam_resolution[0].tolist(),pos=model.cam_pos[0].tolist(),quat=model.cam_quat[0].tolist())
    excluded=[[bodies[int(s)>>16],bodies[int(s)&65535]] for s in model.exclude_signature]
    arrays={}
    for i,row in enumerate(fields['meshes']):
        v=int(model.mesh_vertadr[i]);f=int(model.mesh_faceadr[i]);name=row['name']
        arrays['v_'+name]=model.mesh_vert[v:v+row['vertices']].copy()
        arrays['f_'+name]=model.mesh_face[f:f+row['faces']].copy()
    buf=io.BytesIO();np.savez_compressed(buf,**arrays)
    exp=np.frombuffer(expected,dtype='<f8');before=np.empty(108);after=np.empty(108)
    ij=np.zeros((85,3),dtype=np.intc);clearance=np.empty(85,dtype=np.float64)
    fn=native.kpre_capture85
    fn.argtypes=[C.c_void_p,C.c_void_p,qptr,qptr,qptr,iptr,qptr];fn.restype=C.c_int
    rc=fn(m,d,exp.ctypes.data_as(qptr),before.ctypes.data_as(qptr),after.ctypes.data_as(qptr),ij.ctypes.data_as(iptr),clearance.ctypes.data_as(qptr))
    require(rc in (0,1),'native capture aborted; quarantine')
    common=dict(model_object=hex(m.value),data_object=hex(d.value),process_instance=process_instance,
                state_before_sha256=sha(before.tobytes()),state_after_sha256=sha(after.tobytes()))
    return {'structure':dict(fields=fields,body_names=bodies,body_frames=frames,fixed_camera=camera,excluded_bodies=excluded),
            'mesh_arrays':buf.getvalue(),'equilibrium':eq,'state_before':before.tobytes(),'state_after':after.tobytes(),
            'state_native':dict(**common,state_size=108,state_spec=8191,time_before=0.,time_after=float(main.time)),
            'fcl':dict(**common,core_sha256=sha(basis('same_state.cpp')),mapped_library_sha256=observed_mapped_digest,
                       pairs=[dict(i=int(i),j=int(j),collision=bool(c),clearance_m=None if c else float(x)) for (i,j,c),x in zip(ij,clearance)])}
