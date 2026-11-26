"""Real MuJoCo forward geometry; synthetic model, zero mj_step, no grasp claim."""
import pytest

from simulation_validation.a_dynamic_model import load_engine
from simulation_validation.cad_aperture import CadAperture


def model(relative_joint='slide'):
    mj,np,_=load_engine()
    xml='''<mujoco><asset><mesh name="box" vertex="-.01 -.01 -.01 .01 -.01 -.01 -.01 .01 -.01 .01 .01 -.01 -.01 -.01 .01 .01 -.01 .01 -.01 .01 .01 .01 .01 .01"/></asset>
    <worldbody><body name="palm"><joint axis="0 0 1"/><inertial pos="0 0 0" mass="1" diaginertia="1 1 1"/>
    <body name="left"><joint type="%s" axis="0 1 0"/><geom type="mesh" mesh="box" pos="0 .03 0"/></body>
    <body name="right"><joint type="slide" axis="0 1 0"/><geom type="mesh" mesh="box" pos="0 -.03 0"/></body>
    </body></worldbody></mujoco>'''%relative_joint
    m=mj.MjModel.from_xml_string(xml);d=mj.MjData(m);mj.mj_forward(m,d)
    meshes=[]
    for g in range(2):
        a=int(m.mesh_vertadr[m.geom_dataid[g]]);n=int(m.mesh_vertnum[m.geom_dataid[g]])
        meshes.append([(g,m.mesh_vert[a:a+n].copy())])
    c=CadAperture(mj,np,m,1,[2,3],meshes,d)
    return mj,np,m,d,c


def test_prismatic_cache_matches_full_vertices_under_palm_rotation_and_asymmetric_fingers():
    mj,np,m,d,c=model();assert c.cached
    rng=np.random.RandomState(7301)
    for i in range(40):
        d.qpos[:]=rng.uniform(-.025,.025,3);d.qpos[0]=rng.uniform(-3.14,3.14)
        mj.mj_forward(m,d);before=d.qpos.copy()
        assert abs(c.measure(d)-c.original(d))<1e-12
        assert np.array_equal(before,d.qpos)


def test_rotating_finger_chain_uses_exact_uncached_fallback():
    mj,np,m,d,c=model('hinge');assert not c.cached
    for angle in (0.,.3,1.2):
        d.qpos[1]=angle;mj.mj_forward(m,d)
        assert c.measure(d)==c.original(d)


def test_unrelated_mesh_cannot_receive_finger_projection_cache():
    mj,np,m,d,c=model()
    with pytest.raises(ValueError,match='belong'):
        CadAperture(mj,np,m,1,[2,3],list(reversed(c.meshes)),d)
