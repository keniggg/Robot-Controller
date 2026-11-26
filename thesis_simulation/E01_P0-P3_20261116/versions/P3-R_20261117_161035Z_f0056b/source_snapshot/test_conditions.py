import numpy as np,pytest
from conditions import ideal_support,transfer_template,quality

def test_structural_support_not_random_dropout_and_no_input_mutation():
 d=np.full((4,6),.2,np.float32);s=np.ones((4,6),bool);s[0]=False;old=d.copy();a=ideal_support(d,s);assert (a[0]==0).all() and np.array_equal(d,old);q=quality(a,s);assert q['support_pixels']==18 and q['structural_unsupported_pixels']==6 and q['valid_depth_ratio_in_support']==1

def test_transfer_requires_explicit_assumption_and_bound_source():
 d=np.full((4,6),.2,np.float32);s=np.ones((4,6),bool);loss=np.zeros_like(s);loss[1]=True;source={'source_condition_id':'localA','source_template_sha256':'a'*64,'source_support_sha256':'b'*64}
 with pytest.raises(ValueError):transfer_template(d,loss,s,source)
 out,p=transfer_template(d,loss,s,source,True);assert p['transfer_assumption'] and not p['calibrated_for_dynamic_scene'] and np.all(out[1]==0) and np.all(d==.2)
 with pytest.raises(ValueError):transfer_template(d,loss,s,{},True)

def test_no_resize_or_uint16_units_accepted():
 d=np.full((4,6),.2,np.float32);s=np.ones((4,6),bool)
 with pytest.raises(ValueError):ideal_support(d.astype(np.uint16),s)
 with pytest.raises(ValueError):ideal_support(d,np.ones((2,3),bool))

def test_predicted_mask_and_hidden_mask_denominators_stay_separate():
 d=np.full((4,6),.2,np.float32);s=np.ones((4,6),bool);v=np.zeros_like(s);p=np.zeros_like(s);v[0]=True;p[1]=True;d[0]=0;q=quality(d,s,v,p);assert q['valid_depth_ratio_visible_target_gt']==0 and q['mask_pred_valid_depth_ratio']==1
