import numpy as np
import sys

def offline(event, args):
    if event in ('socket.connect','socket.bind','socket.sendto'):
        raise RuntimeError('offline boundary fixture')
sys.addaudithook(offline)
from bounded_wrist_response_diagnostic import verify_fresh_scene

class Camera:
    evidence={'color_intrinsics':{'width':653,'height':489}}

camera=Camera()
pose=np.eye(4)
box=np.full((1,4,3),.27)
def image_margin(value):
    return lambda *args: np.array([[value,310.],[value,230.]])
cases=[
    (.03,.02,30.,True),(.03,.04,30.,False),(.019,.02,30.,False),
    (.04,.04,30.,True),(.02,.02,20.,True),(.05,.02,19.99,False),(.05,.04,19.99,False),
]
for clearance,threshold,margin,expect in cases:
    proof={'minimum_plane_clearance_lower_bound_m':clearance,'maximum_cad_distance_to_board_origin_m':0.,
           'physical_clearance_requirement_m':threshold}
    try:
        result=verify_fresh_scene(proof,pose,pose,camera,image_margin(margin),(box,box))
        accepted=True
        assert result['minimum_plane_clearance_lower_bound_m']==clearance
    except RuntimeError:
        accepted=False
    assert accepted==expect,(clearance,threshold,margin)
proof={'minimum_plane_clearance_lower_bound_m':.03,'maximum_cad_distance_to_board_origin_m':0.}
try:
    verify_fresh_scene(proof,pose,pose,camera,image_margin(30.),(box,box))
except RuntimeError as error:
    assert '40 mm' in str(error)
else:
    raise AssertionError('Existing caller should still use 40mm without an explicit receipt')
print('8/8 fresh-proof boundary fixtures pass')
