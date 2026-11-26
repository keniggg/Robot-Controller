import numpy as np
import pytest
from simulation_validation.candidate_height import raised_transform


def test_measured_height_translation_is_equivariant_and_preserves_rotation():
    for height in (.03,.08,.12):
        for angle in (-1.,0.,.7):
            r=np.array([[np.cos(angle),0,np.sin(angle)],[0,1,0],[-np.sin(angle),0,np.cos(angle)]])
            t=np.eye(4);t[:3,:3]=r;t[:3,3]=r@np.array([.1,.2,.003])
            center=r@np.array([.1,.2,height/2]);n=r[:,2]
            out,a=raised_transform(t,center,r,[.03,.04,height],n,[0,0,.09],[.12,.15,.08],.0005)
            delta=max(0.,height+.0005-(.003+.09-.04))
            assert a['normal_translation_m']==pytest.approx(delta)
            np.testing.assert_allclose(out[:3,3],t[:3,3]+delta*n,atol=1e-15)
            np.testing.assert_array_equal(out[:3,:3],t[:3,:3])


def test_bad_measurement_cannot_create_a_proposal():
    args=[np.eye(4),[0,0,.04],np.eye(3),[.03,.04,.08],[0,0,1],[0,0,.09],[.12,.15,.08],.0005]
    for index,value in ((3,[.03,-.04,.08]),(4,[0,0,.5]),(1,[0,0,float('nan')]),(7,0)):
        changed=args.copy();changed[index]=value
        with pytest.raises(ValueError):raised_transform(*changed)
