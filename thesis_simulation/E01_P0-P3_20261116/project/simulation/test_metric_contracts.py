import unittest
import numpy as np
from visibility import evaluate_visibility,observation_record
from run_pilot import check_pin,select_states,PIN,OBJECTS

class MetricContracts(unittest.TestCase):
 def test_projection_denominator_is_isolated_target(self):
  p=np.ones((2,2),bool);v=np.array([[1,0],[0,0]],bool);r=evaluate_visibility(p,v,np.ones((2,2)))
  self.assertEqual(r['object_visibility_gt'],.25);self.assertEqual(r['valid_depth_ratio'],1.)
 def test_partial_and_severe_are_engineering_bins(self):
  p=np.ones((3,3),bool);v=np.zeros((3,3),bool);v[0,0]=1
  self.assertEqual(evaluate_visibility(p,v,np.ones((3,3)))['visibility_state'],'severe_occlusion')
 def test_complete_occlusion_requires_positive_projection(self):
  r=evaluate_visibility(np.ones((2,2)),np.zeros((2,2)),np.ones((2,2)))
  self.assertEqual(r['visibility_state'],'fully_occluded');self.assertEqual(r['object_visibility_gt'],0);self.assertIsNone(r['valid_depth_ratio'])
 def test_outside_fov_is_not_complete_occlusion(self):
  r=evaluate_visibility(np.zeros((2,2)),np.zeros((2,2)),np.ones((2,2)))
  self.assertEqual(r['visibility_state'],'out_of_fov_or_no_projection');self.assertIsNone(r['object_visibility_gt']);self.assertIsNone(r['occlusion_ratio'])
 def test_invalid_depth_excludes_nan_inf_zero_negative_far(self):
  d=np.array([[0,np.nan,np.inf],[-1,3,.2]])
  r=evaluate_visibility(np.ones((2,3)),np.ones((2,3)),d)
  self.assertEqual(r['valid_depth_pixels'],1);self.assertEqual(r['valid_depth_ratio'],1/6)
 def test_invalid_mask_subset_rejected(self):
  with self.assertRaises(ValueError):evaluate_visibility(np.zeros((2,2)),np.ones((2,2)),np.ones((2,2)))
 def test_mismatched_rasters_rejected(self):
  with self.assertRaises(ValueError):evaluate_visibility(np.ones((2,2)),np.ones((2,3)),np.ones((2,2)))
 def test_ground_truth_absent_from_observation(self):
  r=observation_record('rgb.png','depth.npy',{'fx':1},.3,'2026-11-16T00:00:00+00:00')
  self.assertFalse(any('gt' in k or 'mask' in k or 'pose' in k or 'object_visibility' in k for k in r))
  self.assertIsNone(r['tracking_status'])
 def test_simulation_and_wall_time_are_distinct(self):
  r=observation_record('rgb','depth',{},12.,'2026-11-16T00:00:00+00:00')
  self.assertEqual(r['timestamp_sim'],12.);self.assertIsInstance(r['timestamp_wall'],str);self.assertIn('MuJoCo',r['time_domains']['timestamp_sim'])
 def test_time_domain_ambiguity_rejected(self):
  with self.assertRaises(ValueError):observation_record('r','d',{},.5,.5)
  with self.assertRaises(ValueError):observation_record('r','d',{},float('nan'),'2026-11-16T00:00:00Z')
 def test_unsupported_model_rejected(self):
  check_pin(PIN)
  with self.assertRaises(ValueError):check_pin('legacy_B_or_unknown')
 def test_finite_selection_preserves_contact_and_endpoints(self):
  s=[dict(record=dict(phase='APPROACH_TARGET' if i==3 else 'COMPLIANT_CLOSE' if i>7 else 'MOVE_PREGRASP'),selection_reason=['first_recorded_target_finger_contact'] if i==8 else []) for i in range(10)]
  chosen=select_states(s,6);self.assertEqual(len(chosen),6);self.assertIn(s[0],chosen);self.assertIn(s[-1],chosen);self.assertIn(s[8],chosen)
class ProjectionDomainContracts(unittest.TestCase):
 def test_border_contact_does_not_claim_whole_object_visibility(self):
  p=np.zeros((4,4),bool);p[-1,1:3]=True
  r=evaluate_visibility(p,p,np.ones((4,4)))
  self.assertEqual(r['object_visibility_gt'],1.)
  self.assertTrue(r['target_touches_image_border'])
  self.assertFalse(r['whole_object_visibility_evaluated'])
  self.assertEqual(r['projection_scope'],'in_frame_projected_target_pixels')
 def test_interior_projection_not_marked_border(self):
  p=np.zeros((4,4),bool);p[1:3,1:3]=True
  self.assertFalse(evaluate_visibility(p,p,np.ones((4,4)))['target_touches_image_border'])
 def test_depth_limit_is_explicit_software_window(self):
  d=np.array([[.1,1.,1.5,2.]])
  r=evaluate_visibility(np.ones((1,4)),np.ones((1,4)),d,far_m=1.5)
  self.assertEqual(r['valid_depth_pixels'],2)
  self.assertEqual(r['valid_depth_range_m'],[0.,1.5])
  self.assertIn('not D405 hardware',r['valid_depth_range_source'])
 def test_depth_window_invalid_rejected(self):
  for bound in [0.,-1.,float('inf'),float('nan')]:
   with self.assertRaises(ValueError):evaluate_visibility(np.ones((1,1)),np.ones((1,1)),np.ones((1,1)),far_m=bound)

class CounterfactualGeometryContracts(unittest.TestCase):
 def test_replay_variants_preserve_reference_vertical_extent(self):
  self.assertEqual(len(OBJECTS),3)
  heights=[obj['dimensions_m'][2] for obj in OBJECTS]
  self.assertEqual(heights,[.0125,.0125,.0125])
  self.assertEqual([obj['primitive'] for obj in OBJECTS],['box','box','cylinder'])
  self.assertEqual(sum(obj['reference'] for obj in OBJECTS),1)

if __name__=='__main__':unittest.main()
