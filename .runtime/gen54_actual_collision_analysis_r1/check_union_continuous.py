#!/usr/bin/python3
"""AST-isolated original spline checker, conservative union CAD target shape."""
from analyze_receipts import *

def main():
    started=time.perf_counter();cpu=time.process_time()
    source=OUT/'padded_active_reference_union_convex_terminal_r1.json';hdata=json.loads(source.read_bytes())
    source2=OUT/'immutable_receipts_geometry_r1.json';rdata=json.loads(source2.read_bytes())
    hulls={k:np.array(h['vertices'])for k,h in hdata['full_hull_replay'].items()}
    union_radius=max(np.max(np.linalg.norm(v,axis=1))for v in hulls.values())
    sdata=hdata['target_scene'];s=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in sdata.items()})
    proofs=[];overlap_events=[];endpoint_data=[]
    def projections(name,T,displacement):
        R=T[:3,:3];p=T[:3,3];axes=[a for a in R.T]+[a for a in s.rotation.T]
        for a in R.T:
            for b in s.rotation.T:
                axis=np.cross(a,b);length=np.linalg.norm(axis)
                if length>1e-10:axes.append(axis/length)
        axes=np.asarray(axes);local_axes=axes@R
        projected=hulls[name]@local_axes.T+p@axes.T
        lower=projected.min(0);upper=projected.max(0)
        # Preserve the old tool-axis L-infinity enclosure of the entire
        # Euclidean point-motion bound. Fixed 0.6mm dilation is in hulls.
        extra=displacement*np.sum(np.abs(local_axes),axis=1)
        lower-=extra;upper+=extra
        mid=s.center@axes.T;half=np.abs(axes@s.rotation)@(s.size/2)
        gaps=np.maximum(mid-half-upper,lower-mid-half);i=int(np.argmax(gaps))
        return dict(separated=bool(gaps[i]>1e-9),maximum_sufficient_axis_gap_m=float(gaps[i]),axis_base=axes[i],
            finger_projection_with_original_Linf_motion_bound_m=[float(lower[i]),float(upper[i])],target_projection_m=[float(mid[i]-half[i]),float(mid[i]+half[i])],
            tested_axes_count=len(axes),displacement_bound_m=float(displacement))
    def shape_overlap(name,T,center,size,displacement):
        if name not in hulls:return guard._obb_overlap(center,T[:3,:3],size+2*displacement,s.center,s.rotation,s.size)
        result=projections(name,T,displacement)
        if displacement==0: endpoint_data.append(dict(body=name,**result))
        if not result['separated'] and displacement==0:overlap_events.append(dict(body=name,T_base_tool=T,**result))
        return not result['separated']
    def accepted_interval(label,lo,hi,depth,displacement,q):
        T=fk(q);rows={name:projections(name,T,displacement)for name in hulls}
        assert all(r['separated']for r in rows.values())
        proofs.append(dict(segment=label,normalized_time_interval=[lo,hi],depth=depth,displacement_bound_m=displacement,finger_separation=rows))
    path=C/'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/robot/observation_path_guard.py'
    tree=ast.parse(path.read_text());fn=next(n for n in tree.body if isinstance(n,ast.FunctionDef)and n.name=='validate_observation_trajectory')
    class Rewrite(ast.NodeTransformer):
        replacements=0
        def visit_Call(self,node):
            node=self.generic_visit(node)
            if isinstance(node.func,ast.Name)and node.func.id=='_obb_overlap':
                self.replacements+=1
                displacement=ast.Constant(0.)if isinstance(node.args[2],ast.Name)else ast.Name('displacement',ast.Load())
                return ast.copy_location(ast.Call(func=ast.Name('shape_overlap',ast.Load()),args=[ast.Name('name',ast.Load()),ast.Name('transform',ast.Load()),ast.Name('center',ast.Load()),ast.Name('size',ast.Load()),displacement],keywords=[]),node)
            if isinstance(node.func,ast.Attribute)and node.func.attr=='point_motion_radii':
                node.args=[ast.Call(func=ast.Name('max',ast.Load()),args=[ast.Name('radius',ast.Load()),ast.Name('union_radius',ast.Load())],keywords=[])]
            return node
        def visit_If(self,node):
            node=self.generic_visit(node)
            if isinstance(node.test,ast.Name)and node.test.id=='passed'and any(isinstance(x,ast.Continue)for x in node.body):
                call=ast.Expr(ast.Call(func=ast.Name('accepted_interval',ast.Load()),args=[ast.Name('label',ast.Load()),ast.Name('lo',ast.Load()),ast.Name('hi',ast.Load()),ast.Name('depth',ast.Load()),ast.Name('displacement',ast.Load()),ast.Call(func=ast.Name('_polynomial',ast.Load()),args=[ast.Name('coefficients',ast.Load()),ast.Name('mid',ast.Load())],keywords=[])],keywords=[]))
                node.body.insert(0,call)
            return node
    change=Rewrite();fn=change.visit(fn);assert change.replacements==2
    env=dict(guard.__dict__,shape_overlap=shape_overlap,accepted_interval=accepted_interval,union_radius=union_radius)
    module=ast.fix_missing_locations(ast.Module(body=[fn],type_ignores=[]));exec(compile(module,str(path)+' [offline target-shape variant]','exec'),env)
    certify=env['validate_observation_trajectory'];rows=[]
    for original in rdata['rows']:
        d=load_ref(original['receipt_reference']);fk=guard.SerialUrdfFk(d['model']['xml'],d['checked_curve']['joint_names'])
        s=guard.FrozenObservationScene(**{k:np.array(v)if k in ('center','normal','rotation','size')else v for k,v in d['scene'].items()})
        g=gg.GripperGeometry(**{k:np.array(v)if isinstance(v,list)else v for k,v in d['config']['evaluated_gripper'].items()})
        assert d['opening_m']==hdata['opening_m']
        bias=np.array(d['following_sample']['sdk_positions_rad'])-np.array(d['following_sample']['accepted_positions_rad'])
        identity=np.eye(4);oldradius=max(np.max(np.linalg.norm(gg._box_corners(c,np.eye(3),size),axis=1))for _,c,size in gg._stage_boxes(identity,g,d['opening_m'],'y','z'))
        row=dict(plan_id=original['plan_id'],receipt_reference=original['receipt_reference'],curves={},original_analytic_point_radius_m=oldradius,padded_union_point_radius_m=union_radius,
            point_motion_radius_preserved_or_increased=True)
        for kind,off in [('nominal_reconstructed',-bias),('recorded_raw_command',None)]:
            curve=make_curve(d['checked_curve'],off);desired=JointTrajectoryPoint()
            if off is None:assert guard.wire_digest(curve)==d['checked_curve']['wire_sha256']
            ds=d['controller_desired'];desired.positions=(np.array(ds['positions'])+(0. if off is None else off)).tolist();desired.velocities=ds['velocities'];desired.accelerations=ds['accelerations'];desired.effort=ds['effort']
            proofs.clear();overlap_events.clear();endpoint_data.clear();begin=time.perf_counter()
            try:
                result=certify(curve,s,fk,g,d['opening_m'],desired)
                checked=dict(ok=True,original_spline_checker_result=result,accepted_interval_separation_proofs=deepcopy(proofs),
                    minimum_certified_target_separating_axis_gap_m=min(rr['maximum_sufficient_axis_gap_m']for p in proofs for rr in p['finger_separation'].values()),
                    minimum_tested_target_separating_axis_gap_m=min(p['maximum_sufficient_axis_gap_m']for p in endpoint_data))
            except guard.ObservationPathError as exc:
                checked=dict(ok=False,reason=str(exc),replay_sample=getattr(exc,'contact_replay_sample',None),overlap_events=deepcopy(overlap_events),
                    already_certified_interval_count=len(proofs))
            checked['elapsed_sec']=time.perf_counter()-begin;row['curves'][kind]=checked
        row['both_nominal_and_command_continuous_pass']=all(c['ok']for c in row['curves'].values());rows.append(row)
        print(json.dumps(dict(plan_id=row['plan_id'],both=row['both_nominal_and_command_continuous_pass'],curves={k:{n:v.get(n)for n in ['ok','reason','minimum_certified_target_separating_axis_gap_m','elapsed_sec']}for k,v in row['curves'].items()}),default=serial),flush=True)
    report=dict(kind='GEN54_actual_padded_active_reference_union_conservative_15axis_continuous_proof',diagnostic_only=True,execution_authorized=False,source_modified=False,
        hull_source_path=str(source),hull_source_sha256=sha(source.read_bytes()),receipt_source_path=str(source2),receipt_source_sha256=sha(source2.read_bytes()),
        original_checker_path=str(path),original_checker_sha256=sha(path.read_bytes()),
        offline_changes=['Replace only target finger OBB predicate by 15 sufficient separating projections of complete active/reference CAD union plus original fixed per-tool-axis padding.',
            'Preserve exact original spline/Bernstein/joint-limit/support/palm/Noetic-bridge checks and max8192/depth20/5second budgets.',
            'Keep original point displacement bound and tool-axis L-infinity expansion; point radius is max(original,padded union radius).',
            'No separating axis means unchanged conservative rejection; no full SAT completeness is claimed.'],
        rows=rows,both_reference_full_curve_passes=sum(r['both_nominal_and_command_continuous_pass']for r in rows),
        nominal_curve_reconstructed_by_constant_frozen_bias_subtraction=True,nominal_last_point_goal_error_bound_m=max(r['goal_position_error_reconstructed_nominal_m']for r in rdata['rows']),
        full_arm_collision_checked=False,future_actual_bias_verified=False,physical_grip_verified=False,guard_denied_attempts=attempts,
        elapsed_wall_sec=time.perf_counter()-started,elapsed_cpu_sec=time.process_time()-cpu)
    report['recorded_raw_trajectory_wire_SHA_exact_match']=True
    report['prior_r1_note']='r1 retained exact spline points and times but omitted base_link header; r2 restores original header and asserts complete recorded raw RobotTrajectory wire SHA.'
    p=OUT/'padded_union_15axis_continuous_r2.json';p.write_text(json.dumps(report,ensure_ascii=False,indent=2,default=serial)+'\n');print('OUTPUT',p,'SHA256',sha(p.read_bytes()),flush=True)
if __name__=='__main__':main()
