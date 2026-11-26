from test_contact_geometry_evidence import final_family_fixture,remote
from alicia_flexible_grasp.grasp.contact_evidence import decode_contact_evidence
n,p,r,plan,c=final_family_fixture();p.target_observation=n._latest_target_observation
plan.refinement_status='VALID_3D';plan.refinement_translation_m=.001
for pose in plan.poses:pose.position.z+=.0005
n.grasp_config.update(contact_height_registration_margin_enabled=True,handeye_translation_max_error_m=.0026767676132463574)
try:
 n._prepare_final_registered_contact_plan(plan,p,r)
 print('PASS',r.get('final_contact_height_recenter',{}).get('normal_translation_m'),r['final_contact_height_margin']['ok'])
except Exception as e: print(type(e).__name__,str(e),r.get('final_contact_height_recenter'),r.get('final_contact_height_margin'))
print('loaded',remote.__file__)
