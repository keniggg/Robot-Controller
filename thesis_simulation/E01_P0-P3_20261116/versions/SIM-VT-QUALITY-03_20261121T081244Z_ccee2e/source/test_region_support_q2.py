"""Small independent fixtures for reference identity, unknown state and region support."""
import numpy as np
from region_support_q2 import RegionSupportQ2

config={
    "lab_bins_per_channel": 16, "histogram_smoothing_radius_bins": 1,
    "minimum_reference_sample_pixels_per_class": 32, "context_radius_divisor": 8,
    "reference_boundary_guard_px": 2, "minimum_class_likelihood_ratio": 2.0,
    "minimum_majority_fraction": .5,
}
test=RegionSupportQ2(config)
m=np.zeros((96,96),bool)
m[28:63,28:63]=True
rgb=np.zeros((96,96,3),np.uint8)
rgb[m]=[40,130,230]
assert test.evaluate(rgb,m)['status']=='UNKNOWN'
assert test.anchor(rgb,m)['anchor_status']=='REFERENCE_AVAILABLE'
assert test.evaluate(rgb,m)['status']=='VALID'
shift=np.roll(m,30,axis=1)
assert test.evaluate(rgb,shift)['status']=='REJECTED'
amb=np.full(rgb.shape,[255,25,50],np.uint8)
assert test.evaluate(amb,m)['status']=='UNKNOWN'
assert test.evaluate(rgb,np.zeros(m.shape,bool))['status']=='UNKNOWN'
test.anchor(np.zeros_like(rgb),m)
assert test.evaluate(rgb,m)['status']=='UNKNOWN'
print('PASS no anchor, valid target, context majority rejection, unknown texture, empty candidate, new inseparable anchor')
