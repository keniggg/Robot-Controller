"""Strict phase-local admission of two finite carton/finger simulation contacts.

Provides only per-contact classification and support checks. Physics integration
and control dispatch belong to the original worker.
"""
from math import cos, isfinite, radians


class CartonContactGuard:
    def __init__(self, mj, np, model, config, source):
        self.mj, self.np, self.model = mj, np, model
        self.allowed_phases = tuple(config['allowed_phases'])
        self.bounds = config['bounds']
        self.target_geom = self._named(mj.mjtObj.mjOBJ_GEOM, 'target_obb')
        self.support_geom = self._named(mj.mjtObj.mjOBJ_GEOM, 'carton_work_support_geom')
        self.mount_geom = self._named(mj.mjtObj.mjOBJ_GEOM, 'fixed_base_mount_geom')
        target = int(model.geom_bodyid[self.target_geom])
        support = int(model.geom_bodyid[self.support_geom])
        if (tuple(config['geom_identity'][key] for key in ('target_obb','carton_work_support_geom','fixed_base_mount_geom')) != (self.target_geom,self.support_geom,self.mount_geom)
                or target != self._named(mj.mjtObj.mjOBJ_BODY,'diagnostic_target')
                or support != self._named(mj.mjtObj.mjOBJ_BODY,'detected_support')
                or len(self.allowed_phases) != 2
                or len(set(self.allowed_phases)) != len(self.allowed_phases)
                or config['source_snapshot_sha256']=='' or config['model_sha256']!=source['model_sha256']
                or source['source_step']!=config['source_step']
                or float(source['simulation_time_s'])!=config['source_time_s']):
            raise ValueError('CONTACT_REGION_MODEL_OR_SOURCE_BINDING')
        self.regions = {}
        mapped = []
        for side, body_name, joint_name in (('left','Link7','left_finger'),('right','Link8','right_finger')):
            row = config['pads'][side]
            body = self._named(mj.mjtObj.mjOBJ_BODY, body_name)
            joint = self._named(mj.mjtObj.mjOBJ_JOINT, joint_name)
            colliders = [g for g in range(model.ngeom) if int(model.geom_bodyid[g])==body
                         and (model.geom_contype[g] or model.geom_conaffinity[g])]
            if (colliders != [row['geom_id']] or row['body_name']!=body_name or row['body_id']!=body
                    or int(model.jnt_bodyid[joint])!=body or row['joint_name']!=joint_name):
                raise ValueError('CONTACT_FINGER_BODY_OR_GEOM_BINDING')
            geom = colliders[0]
            mesh = int(model.geom_dataid[geom])
            if (model.geom_type[geom]!=mj.mjtGeom.mjGEOM_MESH or model.geom_contype[geom]!=1
                    or model.geom_conaffinity[geom]!=1 or self.target_geom==geom
                    or mesh!=self._named(mj.mjtObj.mjOBJ_MESH,body_name)
                    or model.geom_margin[geom] or model.geom_gap[geom]
                    or model.geom_solimp[geom,2]!=self.bounds['max_contact_depth_m']):
                raise ValueError('CONTACT_MESH_OR_SOLVER_IDENTITY')
            start,n = int(model.mesh_vertadr[mesh]),int(model.mesh_vertnum[mesh])
            qmat = np.empty(9,dtype=float)
            mj.mju_quat2Mat(qmat,model.geom_quat[geom])
            mesh_body = model.mesh_vert[start:start+n]@qmat.reshape(3,3).T+model.geom_pos[geom]
            polygon = np.asarray(row['ordered_polygon_body_m'],dtype=float)
            vertices_tol = self.bounds['compiled_vertex_match_tolerance_m']
            if (polygon.shape != (26,3) or not np.isfinite(polygon).all()
                    or np.any(np.abs(polygon[:,2]-row['plane_z_body_m'])>vertices_tol)
                    or row['outward_normal_body']!=[0.,0.,-1.]
                    or any(np.min(np.linalg.norm(mesh_body-vertex,axis=1))>vertices_tol for vertex in polygon)):
                raise ValueError('CONTACT_POLYGON_NOT_PRESENT_ON_COMPILED_MESH')
            ffirst,nface = int(model.mesh_faceadr[mesh]),int(model.mesh_facenum[mesh])
            declared = model.mesh_face[ffirst:ffirst+nface]
            coordinates = mesh_body[declared]
            on_plane = np.max(np.abs(coordinates[:,:,2]-row['plane_z_body_m']),axis=1) <= vertices_tol
            polygon_ids = {
                int(np.argmin(np.linalg.norm(mesh_body-vertex,axis=1))) for vertex in polygon
            }
            on_patch = sum(bool(good and set(ids).issubset(polygon_ids)) for ids,good in zip(declared,on_plane))
            if on_patch != row['compiled_patch_triangles']:
                raise ValueError(f'CONTACT_COMPILED_PATCH_TRIANGLE_COUNT:{side}:{on_patch}')
            self.regions[geom] = {
                'side':side, 'body':body, 'polygon':polygon[:,:2],
                'plane_z_m':float(row['plane_z_body_m']), 'minimum_cosine':cos(radians(self.bounds['max_normal_deviation_deg']))
            }
            mapped.append(geom)
        if (len(set(mapped)) != 2 or model.geom_type[self.target_geom] != mj.mjtGeom.mjGEOM_BOX
                or not np.array_equal(model.actuator_forcerange[-2:],[[-5.,5.],[-5.,5.]])
                or model.geom_margin[self.target_geom] or model.geom_gap[self.target_geom]
                or model.geom_solimp[self.target_geom,2] != self.bounds['max_contact_depth_m']):
            raise ValueError('CONTACT_TARGET_OR_FORCE_IDENTITY')
        if (self.bounds['max_normal_force_per_side_n']!=5.
                or self.bounds['max_normal_deviation_deg']!=30.
                or self.bounds['max_closure_horizontal_target_drift_m']!=.002
                or self.bounds['max_witness_plane_error_m']<=0.
                or self.bounds['max_witness_plane_error_m']>self.bounds['max_contact_depth_m']):
            raise ValueError('CONTACT_REGION_FROZEN_BOUNDS')

    def _named(self, kind, name):
        identity = self.mj.mj_name2id(self.model,kind,name)
        if identity < 0:
            raise ValueError(f'CONTACT_GEOM_OR_BODY_MISSING:{name}')
        return int(identity)

    def _inside(self, point, polygon):
        """Closed polygon membership, preserves the physical finite outline and tip notch."""
        x,y = point
        tol = self.bounds['point_xy_numeric_tolerance_m']
        inside = False
        for i, end in enumerate(polygon):
            start = polygon[i-1]
            delta=end-start
            fraction=self.np.dot(point-start,delta)/self.np.dot(delta,delta)
            nearest=start+self.np.clip(fraction,0.,1.)*delta
            if self.np.linalg.norm(nearest-point)<=tol:
                return True
            x0,y0=start
            x1,y1=end
            if (y0>y)!=(y1>y) and x < x0 + (x1-x0)*(y-y0)/(y1-y0):
                inside = not inside
        return inside

    def _pad(self, row, data, phase, finger_geom):
        np = self.np
        region = self.regions[finger_geom]
        outward_world = np.asarray(row['normal_contact_frame'],float)
        if row['geom1']!=finger_geom:
            outward_world = -outward_world
        body = region['body']
        rotation=data.xmat[body].reshape(3,3)
        # MuJoCo contact position is the midpoint of the two contact witnesses.
        # Locate the finger-side witness, then express it in the RAW STL/MJCF body frame.
        witness=(np.asarray(row['position_m'])-.5*row['distance_m']*outward_world-data.xpos[body])@rotation
        normal = outward_world@rotation
        error_z=abs(float(witness[2])-region['plane_z_m'])
        row.update(finger_side=region['side'],finger_witness_body_m=witness.tolist(),
                    outward_normal_body=normal.tolist(),witness_plane_error_m=error_z,
                    patch_polygon_inside=False,normal_pad_cosine=-float(normal[2]))
        if phase not in self.allowed_phases:
            return 'CONTACT_BEFORE_FINITE_CLOSING'
        if (not np.isfinite(witness).all() or not np.isfinite(normal).all()
                or abs(float(np.linalg.norm(normal))-1.)>1e-9):
            return 'CONTACT_INVALID_WITNESS_OR_NORMAL'
        row['patch_polygon_inside'] = self._inside(witness[:2],region['polygon'])
        if not row['patch_polygon_inside'] or error_z>self.bounds['max_witness_plane_error_m']:
            return 'CONTACT_OUTSIDE_FROZEN_FINITE_PAD'
        if row['normal_pad_cosine']<region['minimum_cosine']:
            return 'CONTACT_UNEXPECTED_PAD_NORMAL'
        if -row['distance_m']>self.bounds['max_contact_depth_m']:
            return 'CONTACT_FINGER_TARGET_SOLVER_DEPTH_LIMIT'
        if row['normal_force_n']<0.:
            return 'CONTACT_INVALID_NORMAL_FORCE'
        row['pad_region_qualified']=True
        row['active_force_contact']=(row['efc_address']>=0 and row['distance_m']<=0. and row['normal_force_n']>0.)
        return None

    def classify(self, data, phase):
        mj,np,m = self.mj,self.np,self.model
        names=mj.mjtObj.mjOBJ_BODY
        contacts=[]
        failed=None
        sums=dict(left=0.,right=0.)
        for i in range(data.ncon):
            contact = data.contact[i]
            a,b = int(contact.geom1),int(contact.geom2)
            first,second = int(m.geom_bodyid[a]),int(m.geom_bodyid[b])
            f=np.empty(6,dtype=float)
            mj.mj_contactForce(m,data,i,f)
            finger_geom=next((g for g in (a,b) if g in self.regions),None)
            target_finger = (self.target_geom in (a,b) and finger_geom is not None)
            row=dict(body1=mj.mj_id2name(m,names,first) or 'world',body2=mj.mj_id2name(m,names,second) or 'world',
                geom1=a,geom2=b,geom1_name=mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,a),
                geom2_name=mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,b),distance_m=float(contact.dist),
                position_m=contact.pos.tolist(),normal_contact_frame=contact.frame[:3].tolist(),
                force_torque_contact_frame=f.tolist(),normal_force_n=float(f[0]),
                target_support={a,b}=={self.target_geom,self.support_geom},
                target_finger=target_finger,efc_address=int(contact.efc_address),contact_index=i,
                pad_region_qualified=False,active_force_contact=False)
            if not isfinite(row['distance_m']) or not np.isfinite(f).all():
                fail='CONTACT_NONFINITE_SOLVER_DATA'
            elif target_finger:
                fail=self._pad(row,data,phase,finger_geom)
                if row['active_force_contact']:
                    sums[row['finger_side']]+=row['normal_force_n']
            else:
                fail=None
            row['contact_region_rejection']=fail
            contacts.append(row)
            failed=failed or fail
        if any(v>self.bounds['max_normal_force_per_side_n'] for v in sums.values()):
            failed=failed or 'CONTACT_FINGER_FORCE_SUM_LIMIT'
            for row in contacts:
                if row['target_finger'] and row.get('finger_side') in sums and sums[row['finger_side']]>self.bounds['max_normal_force_per_side_n']:
                    row['pad_region_qualified']=False
                    row['active_force_contact']=False
                    row['contact_region_rejection']='CONTACT_FINGER_FORCE_SUM_LIMIT'
        return contacts,failed

    def check_contact_support(self, row):
        """In closing/hold, retain inherited support plus guard the original object drift cap."""
        if (row['horizontal_displacement_m']>self.bounds['max_closure_horizontal_target_drift_m']
                or row['position_displacement_m']>self.bounds['max_closure_horizontal_target_drift_m']):
            return 'CONTACT_TARGET_SINGLE_SIDE_DRIFT_LIMIT'
        if not row['active_support'] or row.get('footprint_clearance_m',-1.)<0.:
            return 'CONTACT_TARGET_NO_LONGER_WORKTOP_SUPPORTED'
        return None


def preview_live_closure(guard, data, closure_receipt):
    """Evaluate frozen 2 ms opening coordinates with live arrival geometry in private data."""
    mj,np,m=guard.mj,guard.np,guard.model
    from .trajectory_component import motion_contact_failure
    initial=float(closure_receipt['initial_commanded_opening_m'])
    minimum=float(closure_receipt['minimum_commanded_opening_m'])
    speed=float(closure_receipt['closure_opening_speed_m_s'])
    write_count=int(closure_receipt['closing_steps'])
    last=write_count-1
    if not (m.opt.timestep==.002 and initial==.05 and 0.<minimum<initial
            and 0.<speed<=.019 and last>0
            and (last-1)*float(m.opt.timestep)*speed < (initial-minimum)+1e-12
            and last*float(m.opt.timestep)*speed >= (initial-minimum)-1e-12):
        raise ValueError('CONTACT_ARRIVAL_PREVIEW_CLOSURE_BINDING')
    jointkind=mj.mjtObj.mjOBJ_JOINT
    addresses=[int(m.jnt_qposadr[guard._named(jointkind,name)]) for name in ('left_finger','right_finger')]
    velocity=[int(m.jnt_dofadr[guard._named(jointkind,name)]) for name in ('left_finger','right_finger')]
    ranges=m.jnt_range[[guard._named(jointkind,name) for name in ('left_finger','right_finger')]]
    actual=data.qpos[addresses].copy()
    actual_open=float(actual[1]-actual[0])
    onset_min=float(closure_receipt['arrival'].get('min_contact_onset_coordinate_clearance_m',
                                                    closure_receipt['arrival'].get('min_pad_clearance_m',-1.)))
    if onset_min!=.001:
        raise ValueError('CONTACT_ARRIVAL_PREVIEW_MINIMUM_TRAVEL_BINDING')
    centre=float(actual.mean())
    spec=mj.mjtState.mjSTATE_INTEGRATION
    exact=np.empty(mj.mj_stateSize(m,spec))
    mj.mj_getState(m,data,exact,spec)
    temp=mj.MjData(m)
    receipt={'status':'BLOCKED','case':'actual_arrival_frozen_jaw_sweep','new_mj_steps':0,
             'live_qpos_unchanged':False,'live_time_s':float(data.time),
             'actual_arrival_finger_qpos_m':actual.tolist(),'actual_arrival_qdiff_m':actual_open,
             'closing_control_writes_bound':write_count,'closure_decrease_interval_count':last,'resolvable_closure_increment_m':speed*float(m.opt.timestep),
             'opening_coordinate_note':'q_right−q_left, not a net pad spacing measurement',
             'terminal_commanded_opening_coordinate_m':minimum,'checked_count':0,
             'synthetic_static_witness_not_dynamic_contact':True}
    for k in range(last+1):
        # Preserve actual arrival centre; sweep only to the admitted command width.
        opening=max(minimum,actual_open-k*speed*float(m.opt.timestep))
        moved=np.asarray([centre-.5*opening,centre+.5*opening])
        if np.any(moved<ranges[:,0]-1e-12) or np.any(moved>ranges[:,1]+1e-12):
            receipt['reason']='CONTACT_ARRIVAL_PREVIEW_JOINT_RANGE'
            break
        mj.mj_setState(m,temp,exact,spec)
        temp.qpos[addresses] = moved
        temp.qvel[velocity] = 0.
        temp.ctrl[-2:] = moved
        mj.mj_forward(m,temp)
        if any(int(item.number) for item in temp.warning):
            receipt['reason']='CONTACT_ARRIVAL_PREVIEW_NUMERICAL_WARNING'
            break
        phase='terminal_hold' if k==0 else guard.allowed_phases[0]
        rows,reason=guard.classify(temp,phase)
        all_other = [row for row in rows if not row['pad_region_qualified']]
        reason=reason or motion_contact_failure(all_other)
        support=[row for row in rows if row['target_support'] and row['efc_address']>=0
                 and row['normal_force_n']>0. and row['distance_m']<=0.]
        receipt['checked_count']+=1
        if reason or not support:
            receipt['reason']=reason or 'CONTACT_ARRIVAL_PREVIEW_SUPPORT_LOST'
            receipt['failing_opening_coordinate_m']=opening
            receipt['failing_contact_rows']=rows
            break
        matched=[row for row in rows if row['pad_region_qualified'] and row['active_force_contact']]
        if matched:
            clearance=actual_open-opening
            good=clearance>=onset_min
            receipt.update(status='PASS' if good else 'BLOCKED',
                           reason=None if good else 'CONTACT_ARRIVAL_PREVIEW_INSUFFICIENT_OPEN_TRAVEL',
                           witness_opening_coordinate_m=opening, forecast_signed_joint_travel_before_contact_m=clearance,
                           witness_after_reference_increments=k,active_finite_pad_contacts=matched)
            break
        if opening<=minimum:
            receipt['reason']='CONTACT_ARRIVAL_PREVIEW_NO_LOADED_PAD_IN_ADMITTED_CLOSURE'
            break
    if 'reason' not in receipt:
        receipt['reason']='CONTACT_ARRIVAL_PREVIEW_NO_LOADED_PAD_IN_ADMITTED_CLOSURE'
    after=np.empty_like(exact)
    mj.mj_getState(m,data,after,spec)
    if not np.array_equal(after.view(np.uint64),exact.view(np.uint64)):
        raise ValueError('CONTACT_ARRIVAL_PREVIEW_MODIFIED_LIVE_STATE')
    receipt['live_qpos_unchanged']=True
    return receipt
