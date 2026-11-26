"""Derive the frozen box-model diagnostic envelope. No MuJoCo state is advanced."""
import argparse
import csv
import hashlib
import itertools
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

PARENT_DEFAULT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116/versions/SIM-VT-SETTLE-01_20261119T104528Z_adc61f")
INPUTS = {
    "xml": ("settling/preparation/scene/model.xml", "f2dc05fafac156151564496982ebadad54f828720a2fc76e673458cd1a8fae57"),
    "reset": ("settling/preparation/research_carton_initial.json", "12ee1ca6dc9880d5d4d0eef9b1c344ff73c187ca1dd2aaa70775614ce9b8f301"),
    "pair": ("settling/preparation/support_pair_before_integration.json", "19d70d1de1b790e0fbbab7e5f83c9a8f53edd76789a184ffc7998551a7bd994d"),
    "policy": ("configs/settling_policy.json", "565863c5b7c2a6d087a7e75c59f9ed442cc4382813805840e9b18b3e3872bf2a"),
}
TARGET = "target_obb"
WORKTOP = "carton_work_support_geom"


def dot(a, b):
    return sum(x*y for x, y in zip(a,b))

def norm(a):
    return math.sqrt(dot(a, a))

def rotation(q):
    w,x,y,z = [s/norm(q) for s in q]
    return [[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
            [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
            [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]

def rotate_point(R,v):
    return [dot(row,v) for row in R]

def plus(a,b):
    return [x+y for x,y in zip(a,b)]

def rotation_multiply(A,B):
    return [[dot(row,col) for col in zip(*B)] for row in A]

def xyz(element,key):
    return [float(n) for n in element.get(key).split()]

def hull(points):
    pts = sorted(set(tuple(p) for p in points))
    def cross(o,a,b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    def chain(vs):
        out=[]
        for p in vs:
            while len(out)>=2 and cross(out[-2],out[-1],p)<=0:
                out.pop()
            out.append(p)
        return out[:-1]
    return chain(pts)+chain(pts[::-1])

def area(points):
    poly=hull(points)
    return .5*abs(sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(poly,poly[1:]+poly[:1])))

def derive(parent,output):
    refs={}
    for name,(rel,want) in INPUTS.items():
        p=parent/rel
        actual=hashlib.sha256(p.read_bytes()).hexdigest()
        if actual!=want:
            raise SystemExit("SETTLE-01 source SHA mismatch: "+str(p))
        refs[name]={"path":str(p),"sha256":actual}
    root=ET.parse(refs["xml"]["path"]).getroot()
    tgt=root.find(".//body[@name='diagnostic_target']")
    table=root.find(".//body[@name='detected_support']")
    g=tgt.find("./geom[@name='"+TARGET+"']")
    t=table.find("./geom[@name='"+WORKTOP+"']")
    assert g.get("type")==t.get("type")=="box" and len(root.findall("./contact/pair"))==0
    inertia=tgt.find("inertial")
    assert (tgt.find("freejoint").get("name")=="diagnostic_target_free"
            and xyz(inertia,"pos")==[0.,0.,0.] and xyz(inertia,"quat")==[1.,0.,0.,0.])
    assert g.get("pos") is None and g.get("quat") is None
    assert xyz(table,"pos")==[0.,0.,0.] and table.get("quat") is None and t.get("quat") is None
    assert table.get("mocap")=="true"
    init=json.loads(Path(refs["reset"]["path"]).read_text())
    pair=json.loads(Path(refs["pair"]["path"]).read_text())
    policy=json.loads(Path(refs["policy"]["path"]).read_text())
    assert init["model_sha256"]==pair["model"]["sha256"]==refs["xml"]["sha256"]
    assert pair["physics_steps"]==0 and pair["initial_support_records"]==0
    expect_ma=[0.9,0.95,.001,.5,2.]
    expect_sr=[.02,1.]
    for name in (TARGET,WORKTOP):
        e=pair["roles"][name]
        assert e["margin"]==e["gap"]==0. and e["solimp"]==expect_ma and e["solref"]==expect_sr
        assert e["contype"]==e["conaffinity"]==1
    assert root.find("option").get("integrator")=="implicitfast"
    assert root.find("option").get("gravity") is None
    gnorm=9.81 # MuJoCo 3.2.3 default; runtime loader must verify [0,0,-9.81]
    dt=float(policy["dt_s"])
    assert root.find("option").get("timestep") is None and dt==.002
    h=xyz(g,"size")
    mass=float(inertia.get("mass"))
    I=xyz(inertia,"diaginertia")
    origin,q=init["initial_qpos"][8:11],init["initial_qpos"][11:15]
    R=rotation(q)
    vertices=list(itertools.product(*((-v,v) for v in h)))
    pts=[plus(origin,rotate_point(R,v)) for v in vertices]
    half,center=xyz(t,"size"),xyz(t,"pos")
    bounds=[[x-y,x+y] for x,y in zip(center,half)]
    top=bounds[2][1]
    clearance=min(min(p[j]-bounds[j][0],bounds[j][1]-p[j]) for p in pts for j in (0,1))
    width=expect_ma[2]
    radius=norm(h)
    angular=2*math.asin(width/(2*radius))
    assert clearance>width and math.isclose(min(p[2] for p in pts), top,abs_tol=1e-15)
    # Use distance of any geometric corner, not body COM motion or yaw-only radius.
    cap_planar=clearance-width
    velocity=math.sqrt(2*gnorm*width)
    energy=mass*gnorm*width
    startup_steps=math.ceil(math.sqrt(2*width/gnorm)/dt)
    report={
        "schema":1,
        "scope":"characterization stop bounds only; no execution, no hardware or motion authorization",
        "frozen_model_sha256":refs["xml"]["sha256"],
        "source_files":refs,
        "geometry":{
            "world_frame":"meters, z upward",
            "worktop_world_center_m":center,"worktop_collision_half_axes_m":half,
            "worktop_axis_bounds_m":bounds,"worktop_top_z_m":top,
            "target_nominal_reset_pos_m":origin,"target_nominal_reset_quat_wxyz":q,
            "target_center_of_mass_world_m":origin,"target_center_of_mass_projection_xy_m":origin[:2],
            "target_collision_half_axes_m":h,"target_projection_hull_xy_m":hull([p[:2] for p in pts]),
            "target_world_corners_m":pts,"target_bottom_face_corners_m":[p for v,p in zip(vertices,pts) if v[2]<0],
            "target_nominal_min_edge_clearance_m":clearance,
            "target_nominal_projection_hull_area_m2":area([p[:2] for p in pts]),
            "target_corner_max_radius_m":radius,"target_mass_kg":mass,"target_body_inertia_kg_m2":I,
        },
        "contact":{
            "pair_names":[TARGET,WORKTOP],
            "compiled_role_evidence":pair["roles"],
            "integrator":"implicitfast","step_s":dt,"gravity_world_m_s2":[0,0,-gnorm],
            "gravity_and_dt_confirmation":"3.2.3 defaults plus inherited policy; require equality at runtime",
            "reference_load_n":mass*gnorm,
            "nominal_without_support_records":pair["initial_support_records"],
            "width_is_not_physical_tolerance":True,
        },
        "limits":{
            "width_m":width,"vertical_m":width,"horizontal_m":cap_planar,"orientation_rad":angular,
            "footprint_clearance_m":0.0,"solver_depth_m":width,"geometric_overlap_m":width,
            "target_kinetic_j":energy,"target_linear_speed_m_s":velocity,
            "first_support_step":startup_steps,"force_up_min_n":policy["force_upward_min_n"]
        },
        "limits_basis":{
            "width_m":"matched compiled solimp[2] (geom pair, margin=gap=0), stop at boundary of initial position-dependent impedance ramp",
            "vertical_m":"both signs, restrict COM motion to one contact-model length around nominal flush position",
            "horizontal_m":"initial support edge clearance minus guaranteed max rotation contribution to any corner (Euclidean norm bound)",
            "orientation_rad":"quaternion geodesic; 2*R*sin(theta/2)<=solimp[2] caps every corner's rotation shift over validated near-face configuration",
            "footprint_clearance_m":"all projected collision-box corners inside continuous worktop rectangle; absolute coverage condition, including tilted upper corners",
            "solver_depth_m":"measured max(0,-contact.dist) on exact pair; bound solver residual independently; not Euclidean box penetration",
            "geometric_overlap_m":"max(0,worktop_z-min_corner_z), using minimum world corner z; bound separately regardless of reported contacts",
            "target_kinetic_j":"maximum model-space free-fall gravitational energy m*g*width over permitted excursion; positive artificial divergence cutoff, not energy conservation assumption",
            "target_linear_speed_m_s":"finite positive free-fall scale sqrt(2*g*width), guard supplements total rigid-body kinetic limit",
            "first_support_step":"ceil(sqrt(2*width/g)/dt); elapsed free fall from nominal rest over allowed length, while geometry and velocity checks apply from step 0",
            "force_up_min_n":"prior E02-B and SETTLE-01 solved-contact positivity floor; exact pair and active solver constraint required; independent hard stop on loss after first qualified support",
        },
        "references":[
            "https://mujoco.readthedocs.io/en/3.2.3/modeling.html#impedance",
            "https://mujoco.readthedocs.io/en/3.2.3/XMLreference.html#option",
            "https://github.com/google-deepmind/mujoco/blob/3.2.3/src/engine/engine_collision_box.c"
        ]
    }
    (output/"configs").mkdir(parents=True,exist_ok=True)
    (output/"configs/geometry_envelope.json").write_text(json.dumps(report,indent=2,ensure_ascii=False)+"\n")
    dest=output/"figures/numerical_sources"
    dest.mkdir(parents=True,exist_ok=True)
    with (dest/"frozen_geometry_tilt.csv").open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow(("axis","fraction_of_orientation_bound","angle_rad","lowest_corner_z_m",
                    "full_footprint_clearance_m","full_footprint_area_m2","nominal_bottom_face_projected_area_m2"))
        for axis in (0,1):
            for frac in (-1.,-.5,0.,.5,1.):
                a=frac*angular
                qa=[math.cos(a/2),0.,0.,0.]
                qa[axis+1]=math.sin(a/2)
                Rs=rotation_multiply(R,rotation(qa))
                pp=[plus(origin,rotate_point(Rs,v)) for v in vertices]
                m=min(min(p[j]-bounds[j][0],bounds[j][1]-p[j]) for p in pp for j in (0,1))
                w.writerow(("carton_local_"+"xy"[axis],frac,a,min(p[2] for p in pp),m,
                            area([p[:2] for p in pp]),area([p[:2] for v,p in zip(vertices,pp) if v[2]<0])))
    print(json.dumps(report["limits"],indent=2))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--parent",type=Path,default=PARENT_DEFAULT)
    p.add_argument("--output",type=Path,required=True)
    a=p.parse_args()
    derive(a.parent,a.output)
