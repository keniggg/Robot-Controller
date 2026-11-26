"""P3-R observation-only condition transforms with explicit transfer assumptions."""
from pathlib import Path
import hashlib,json
import numpy as np

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
class LocalBank:
 def __init__(self,index_path,source_condition):
  self.path=Path(index_path);self.index=json.loads(self.path.read_text());self.entries=[x for x in self.index['templates'] if x['condition_id']==source_condition]
  if not self.entries:raise ValueError('historical condition absent')
  p=self.path.parent/self.index['support_path']
  if sha(p)!=self.index['support_sha256']:raise ValueError('support hash mismatch')
  with np.load(p,allow_pickle=False) as z:self.support=z['depth_support_mask'].copy()
  self.loss=[]
  for e in self.entries:
   p=self.path.parent/e['template_path']
   if sha(p)!=e['template_sha256']:raise ValueError('template hash mismatch')
   with np.load(p,allow_pickle=False) as z:
    support=z['support_mask'];loss=z['loss_mask'].copy()
   if not np.array_equal(support,self.support) or np.any(loss&~support):raise ValueError('unbound template/support')
   self.loss.append(loss)
 def choose(self,frame_id,seed):
  i=int(np.random.default_rng(np.random.SeedSequence([int(seed),int(frame_id)])).integers(len(self.entries)));e=self.entries[i]
  return self.loss[i],{'source_condition_id':e['condition_id'],'source_frame_id':e['frame_id'],'source_template_path':str(self.path.parent/e['template_path']),'source_template_sha256':e['template_sha256'],'source_historical_depth_path':e['source_path'],'source_historical_depth_sha256':e['source_sha256'],'source_domain':self.index['source_domain'],'source_camera_signature':self.index['camera_signature'],'source_support_sha256':self.index['support_sha256']}

def ideal_support(depth,support):
 d=np.asarray(depth);s=np.asarray(support)
 if d.dtype!=np.float32 or d.ndim!=2 or s.shape!=d.shape or s.dtype!=bool or not np.isfinite(d).all() or np.any(d<0):raise ValueError('float32 meters and matching support required')
 out=d.copy();out[~s]=0;return out

def transfer_template(depth,loss,support,source,explicit_transfer=False):
 if not explicit_transfer:raise ValueError('historical-to-dynamic transfer requires explicit assumption')
 for k in ['source_condition_id','source_template_sha256','source_support_sha256']:
  if not source.get(k):raise ValueError('unbound historical source')
 out=ideal_support(depth,support);loss=np.asarray(loss)
 if loss.dtype!=bool or loss.shape!=out.shape or np.any(loss&~support):raise ValueError('same raster and within-support loss required; no resizing')
 out[loss]=0
 return out,dict(source,transfer_assumption=True,calibrated_for_dynamic_scene=False,applicability='local measured 2D pattern transferred as stress test; no general noise or new object failure-rate claim',distribution='seeded selection among 10 frames of one historical condition; spatial mask retained; temporal transfer assumed')

def quality(depth,support,visible=None,predicted=None):
 valid=np.isfinite(depth)&(depth>.03)&(depth<2.)&support
 def ratio(mask):
  mask=np.asarray(mask,bool);n=int(mask.sum());return float((valid&mask).sum()/n) if n else None
 return {'valid_depth_ratio_in_support':ratio(support),'valid_depth_ratio_visible_target_gt':ratio(visible) if visible is not None else None,'mask_pred_valid_depth_ratio':ratio(predicted) if predicted is not None else None,'support_pixels':int(support.sum()),'structural_unsupported_pixels':int((~support).sum()),'valid_depth_pixels_in_support':int(valid.sum()),'quality_window_m':[.03,2.],'validity_threshold_source':'recorded software operating interval, not calibrated hardware accuracy'}
