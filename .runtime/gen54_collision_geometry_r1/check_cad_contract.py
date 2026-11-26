#!/usr/bin/python3
"""Read CAD/STL contracts only; never claims a new physical calibration."""
from analyze_original import *
import struct,xml.etree.ElementTree as ET
from alicia_flexible_grasp.grasp.gripper_geometry import gripper_box_centers

def main():
    assert os.path.ismount('/media/zhuyupei/SanStand')
    tests=W/'src/alicia_flexible_grasp_supervisor/tests/test_gripper_geometry.py'
    funcs={'rotation_from_rpy','xml_vector','binary_stl_vertices','finger_cad_vertices_tool'}
    tree=ast.parse(tests.read_text());nodes=[n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name in funcs]
    assert len(nodes)==4;env=dict(np=np,struct=struct)
    exec(compile(ast.Module(body=nodes,type_ignores=[]),str(tests),'exec'),env)
    up=W/'src/arm-mujoco/synriard/urdf/Alicia_D_v5_6/Alicia_D_v5_6_gripper_50mm.urdf'
    robot=ET.parse(str(up)).getroot()
    g=GripperGeometry(.05,.002,np.array([.0434,.0286,.060]),np.array([.1175,.155,.0774]),.003)
    rows=[];meshes={}
    for opening in [0.,.0498,.05]:
        boxes=gripper_box_centers(np.zeros(3),np.eye(3),opening,g)
        verts={};bodies=[]
        for joint,body,sign in [('left_finger','right_finger',-1),('right_finger','left_finger',1)]:
            v=env['finger_cad_vertices_tool'](robot,up,joint,sign*(.05-opening)/2)
            verts[body]=v
            half=(g.finger_size_xyz_m+ANALYTICAL_FINGER_BOX_PADDING_XYZ_M)/2
            lower=boxes[body]-half;upper=boxes[body]+half
            gaps=np.concatenate([np.min(v,axis=0)-lower,upper-np.max(v,axis=0)])
            assert np.all(gaps>=.0005)
            bodies.append(dict(body=body,urdf_joint_name=joint,analytic_center_tool_m=boxes[body],cad_center_tool_m=(v.min(0)+v.max(0))/2,
                cad_size_tool_m=v.max(0)-v.min(0),per_face_conservative_cover_margin_m=gaps))
            link=robot.find("./joint[@name='%s']/child"%joint).attrib['link']
            file=(up.parent/robot.find("./link[@name='%s']/collision/geometry/mesh"%link).attrib['filename']).resolve()
            meshes[str(file)]=sha(file.read_bytes())
        gap=float(verts['left_finger'][:,1].min()-verts['right_finger'][:,1].max())
        pair=np.mean([(v.min(0)+v.max(0))/2 for v in verts.values()],axis=0)
        rows.append(dict(nominal_analytic_opening_m=opening,cad_inner_face_gap_m=gap,cad_finger_pair_center_tool_m=pair,
            analytic_pair_center_tool_m=ANALYTICAL_FINGER_PAIR_CENTER_TOOL_XYZ_M,bodies=bodies))
    data=dict(kind='GEN54_CAD_gripper_contract_read_only',production_source_modified=False,ROS_initialized=False,physical_calibration_performed=False,
        urdf_path=str(up),urdf_sha256=sha(up.read_bytes()),meshes=meshes,rows=rows,
        caveat='CAD/analytical envelope identity only; original accepted gripper opening is not a new independent physical gauge measurement.')
    p=OUT/'cad_contract.json';p.write_text(json.dumps(data,ensure_ascii=False,indent=2,default=jsonable)+'\n')
    print('CAD_OUTPUT',p,sha(p.read_bytes()))
    for r in rows:print(r['nominal_analytic_opening_m'],r['cad_inner_face_gap_m'],min(float(np.min(b['per_face_conservative_cover_margin_m'])) for b in r['bodies']))

if __name__=='__main__':main()
