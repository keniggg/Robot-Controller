"""Read and check the actual worker state; this module never integrates or commands."""
from collections import deque
from itertools import product
from math import asin, atan2, ceil, isfinite, sqrt

from .evidence import reference, read_json

NAMES = ("target_obb", "carton_work_support_geom")
EPS_M = 1e-12
ANGLE_EPS = 1e-10


def angle(np, a, b):
    a, b = np.asarray(a), np.asarray(b)
    if float(a @ b) < 0.:
        b = -b
    return float(4 * atan2(np.linalg.norm(a-b), np.linalg.norm(a+b)))


class Capture:
    def __init__(self, c, d, roles, policy, profile):
        self.ref = reference(profile)
        self.profile = read_json(self.ref)
        self.limits = self.profile["limits"]
        L = self.limits
        self.c, self.m, self.np, self.mj = c, c['model'], c['np'], c['mj']
        m, np, mj = self.m, self.np, self.mj
        self.target, self.table = (roles[name]['geom_id'] for name in NAMES)
        self.body = c['target_id']
        self.pos = d.xpos[self.body].copy()
        self.quat = d.xquat[self.body].copy()
        self.table_pos = d.geom_xpos[self.table].copy()
        self.table_rotation = d.geom_xmat[self.table].copy()
        half = m.geom_size[self.target]
        scale = float(m.geom_solimp[self.target, 2])
        g = float(np.linalg.norm(m.opt.gravity))
        r = float(np.linalg.norm(half))
        self.top = float(self.table_pos[2] + m.geom_size[self.table, 2])
        self.offsets = np.array(list(product((-1., 1.), repeat=3)))*half
        self.lo = (self.table_pos-m.geom_size[self.table])[:2]
        self.hi = (self.table_pos+m.geom_size[self.table])[:2]
        self.dt = policy['dt_s']
        self.count = policy['stationary_required_samples']
        self.speed = policy['terminal_linear_speed_max_m_s']
        self.omega = policy['terminal_angular_speed_max_rad_s']
        self.window = deque(maxlen=self.count)
        self.prior = None
        self.established = False
        signs = self._corners(d)
        clearance = self._margin(np, signs)
        # These assertions check the offline derivation against the compiled scene,
        # not the measured result of a physical trial.
        values = dict(width_m=scale, vertical_m=scale,
            horizontal_m=clearance-scale, orientation_rad=2*asin(scale/(2*r)),
            solver_depth_m=scale, geometric_overlap_m=scale,
            target_kinetic_j=float(m.body_mass[self.body])*g*scale,
            target_linear_speed_m_s=sqrt(2*g*scale),
            first_support_step=ceil(sqrt(2*scale/g)/self.dt),
            force_up_min_n=policy['force_upward_min_n'])
        if (self.profile['frozen_model_sha256'] != c['manifest']['model_sha256']
                or mj.__version__ != '3.2.3' or m.opt.timestep != .002
                or (m.nq,m.nv,m.nu,m.nmocap) != (15,14,8,1)
                or m.opt.integrator != mj.mjtIntegrator.mjINT_IMPLICITFAST
                or not np.array_equal(m.opt.gravity,[0.,0.,-9.81])
                or not np.array_equal(m.body_ipos[self.body],[0.,0.,0.])
                or any(m.geom_type[i]!=mj.mjtGeom.mjGEOM_BOX for i in (self.target,self.table))
                or m.geom_margin[self.target] or m.geom_margin[self.table]
                or m.geom_gap[self.target] or m.geom_gap[self.table]
                or not np.array_equal(m.geom_solimp[self.target],m.geom_solimp[self.table])
                or not np.array_equal(m.geom_solref[self.target],m.geom_solref[self.table])
                or not np.array_equal(self.table_rotation,np.eye(3).ravel())
                or self.count != 101 or self.speed != .00125 or self.omega != .03030029084417448
                or min(L['footprint_clearance_m'],clearance-L['footprint_clearance_m']) < 0.
                or clearance <= scale
                or any(not isfinite(float(L[k])) or abs(float(L[k])-v)>max(1e-12,abs(v)*1e-10)
                       for k,v in values.items())
                or type(L['first_support_step']) is not int):
            raise ValueError('CHARACTERIZATION_COMPILED_BOUND_MISMATCH')
        self.nominal = dict(target_body_id=self.body,target_geom_id=self.target,table_geom_id=self.table,
            target_center_m=self.pos.tolist(),target_quaternion_wxyz=self.quat.tolist(),
            target_mass_kg=float(m.body_mass[self.body]),gravity_m_s2=m.opt.gravity.tolist(),
            table_top_z_m=self.top,table_lo_xy_m=self.lo.tolist(),table_hi_xy_m=self.hi.tolist(),
            target_corners_world_m=signs.tolist(),initial_clearance_m=clearance,
            target_box_half_m=half.tolist(),table_box_half_m=m.geom_size[self.table].tolist(),
            model_sha256=c['manifest']['model_sha256'],mujoco_version=mj.__version__,
            timestep_s=self.dt,integrator='implicitfast', support_roles=roles, compiled_limits=values)

    def preflight(self, fixture, cold_guard):
        return dict(schema=1, status='CHARACTERIZATION_GUARDS_PASS', profile=self.ref, nominal=self.nominal,
            fixture_geometry=fixture, cold_guard=cold_guard, physics_steps=0,
            motion_permission=False, phase='SETTLING_CHARACTERIZATION')

    def _corners(self, d):
        return d.geom_xpos[self.target]+self.offsets@d.geom_xmat[self.target].reshape(3,3).T

    def _margin(self, np, corners):
        xy = corners[:, :2]
        return float(min(np.min(xy-self.lo),np.min(self.hi-xy)))

    def annotate(self, row, d):
        m,np,mj = self.m,self.np,self.mj
        xyz = np.asarray(row['target_pos_m'])
        delta = xyz-self.pos
        corners = self._corners(d)
        vv = np.asarray(row['target_linear_velocity_m_s'])
        omega = np.asarray(row['target_angular_velocity_rad_s'])
        omega_diag = d.ximat[self.body].reshape(3,3).T@omega
        target_ke = .5*(float(m.body_mass[self.body])*(vv@vv) + m.body_inertia[self.body]@(omega_diag**2))
        mj.mj_energyPos(m,d)
        mj.mj_energyVel(m,d)
        row.update(horizontal_displacement_m=float(np.linalg.norm(delta[:2])),
            signed_vertical_displacement_m=float(delta[2]),
            orientation_displacement_rad=angle(np,self.quat,d.xquat[self.body]),
            footprint_clearance_m=self._margin(np,corners),
            geometric_bottom_overlap_m=float(max(0.,self.top-corners[:,2].min())),
            target_kinetic_j=float(target_ke),world_potential_j=float(d.energy[0]),
            world_kinetic_j=float(d.energy[1]),
            numeric_platform_observation='original checks run per actual step',
            original_0p250mm_center_exceeded=bool(row['position_displacement_m']>.00025),
            stage='STATIONARY_QUALIFICATION' if self.established or row['active_support'] else 'SETTLING_CHARACTERIZATION')
        # Contact reporting keeps the unaltered solver measurements and separately checks table ownership.
        for p in row['support_contacts']:
            pos = np.asarray(p['position_m'])
            p['within_top_footprint'] = bool(np.all(pos[:2]>=self.lo-EPS_M) and np.all(pos[:2]<=self.hi+EPS_M))

    def static_failure(self, row, d, *, support_required):
        """Apply support/model rules only, not current-step clock or watchdog checks."""
        L,np = self.limits,self.np
        if not all(isfinite(row[k]) for k in (
            'horizontal_displacement_m','signed_vertical_displacement_m','orientation_displacement_rad',
            'footprint_clearance_m','geometric_bottom_overlap_m','support_penetration_m',
            'target_kinetic_j','world_potential_j','world_kinetic_j','linear_speed_m_s',
            'angular_speed_rad_s','support_force_up_n')) or row['target_kinetic_j'] < 0. or row['world_kinetic_j'] < 0.:
            return 'CHARACTERIZATION_ENERGY_OR_STATE_NONFINITE'
        if (not np.array_equal(d.geom_xpos[self.table],self.table_pos)
                or not np.array_equal(d.geom_xmat[self.table],self.table_rotation)):
            return 'CHARACTERIZATION_TABLE_MOVED'
        bounds = (
            (abs(row['signed_vertical_displacement_m']), L['vertical_m'], 'VERTICAL_BOUND'),
            (row['horizontal_displacement_m'],L['horizontal_m'],'HORIZONTAL_BOUND'),
            (row['orientation_displacement_rad'],L['orientation_rad'],'ORIENTATION_BOUND'),
            (row['geometric_bottom_overlap_m'],L['geometric_overlap_m'],'WORLD_CORNER_OVERLAP_BOUND'),
            (row['support_penetration_m'],L['solver_depth_m'],'SOLVER_DEPTH_BOUND'),
            (row['target_kinetic_j'],L['target_kinetic_j'],'TARGET_KINETIC_ENERGY_BOUND'),
            (row['linear_speed_m_s'],L['target_linear_speed_m_s'],'TARGET_SPEED_BOUND'))
        for x, limit, tag in bounds:
            if x > limit:
                return 'CHARACTERIZATION_'+tag
        if row['footprint_clearance_m'] < L['footprint_clearance_m']:
            return 'CHARACTERIZATION_FOOTPRINT_OUTSIDE'
        for p in row['support_contacts']:
            if (not p['within_top_footprint'] or not np.isfinite(p['force_torque_contact_frame']).all()
                    or not np.isfinite(p['normal_world']).all() or p['normal_world'][2]<=0.
                    or not isfinite(p['distance_m'])):
                return 'CHARACTERIZATION_SUPPORT_POINT_OR_DIRECTION_INVALID'
        if support_required and not row['active_support']:
            return 'CHARACTERIZATION_ACTIVE_SUPPORT_LOST_OR_NOT_ACQUIRED'
        return None

    def observe(self, row, data, prior_guard):
        self.annotate(row,data)
        np=self.np
        failure = prior_guard or self.static_failure(row,data,support_required=(
            self.established or row['step']>=self.limits['first_support_step']))
        self.established |= row['active_support']
        xyz,quat = row['target_pos_m'],row['target_quaternion_wxyz']
        if self.prior:
            dx = float(np.linalg.norm(np.asarray(xyz)-self.prior[0]))
            da = angle(np,quat,self.prior[1])
        else:
            dx = da = None
        row.update(center_increment_m=dx,orientation_increment_rad=da,stage_guard=failure or 'CLEAR')
        self.prior=(np.asarray(xyz),quat)
        stable = bool(not failure and row['active_support']
            and row['linear_speed_m_s']<=self.speed and row['angular_speed_rad_s']<=self.omega
            and (not self.window or (dx is not None and dx<=self.speed*self.dt+EPS_M
                                      and da<=self.omega*self.dt+ANGLE_EPS)))
        if stable:
            self.window.append((row['step'],row['simulated_seconds'],xyz,quat,
                row['linear_speed_m_s'],row['angular_speed_rad_s']))
        else:
            self.window.clear()
        return failure,stable

    def window_summary(self):
        W=list(self.window)
        if len(W)!=self.count or W[-1][0]-W[0][0]!=self.count-1 or abs(W[-1][1]-W[0][1]-.2)>1e-12:
            raise ValueError('CHARACTERIZATION_CONTIGUOUS_WINDOW_MISSING')
        np=self.np
        dp=[float(np.linalg.norm(np.asarray(a[2])-b[2])) for j,a in enumerate(W) for b in W[:j]]
        dq=[angle(np,a[3],b[3]) for j,a in enumerate(W) for b in W[:j]]
        return dict(first_step=W[0][0],last_step=W[-1][0],sample_boundaries=len(W),
            start_s=W[0][1],end_s=W[-1][1],duration_s=W[-1][1]-W[0][1],
            diameter_m=max(dp),orientation_diameter_rad=max(dq),
            path_length_m=sum(float(np.linalg.norm(np.asarray(a[2])-b[2])) for a,b in zip(W,W[1:])),
            orientation_path_rad=sum(angle(np,a[3],b[3]) for a,b in zip(W,W[1:])),
            conditional_discrete_distance_cap_m=.2*self.speed,
            conditional_discrete_angle_cap_rad=.2*self.omega,
            max_speed_m_s=max(a[4] for a in W),max_omega_rad_s=max(a[5] for a in W))
