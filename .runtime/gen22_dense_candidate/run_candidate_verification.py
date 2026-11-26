"""Offline external-disk evidence writer. No ROS imports, calls or production edits."""
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
import arrival_dense_candidate as candidate
import test_arrival_dense_candidate as fixture


HERE = Path(__file__).resolve().parent
OUT = fixture.BASE/'dense_candidate'
OUT.mkdir(exist_ok=True)
VERSION = 'final_r2'
XML = OUT/(VERSION+'.xml')
LOG = OUT/(VERSION+'.log')
APPEARANCE = HERE.parents[1]/'src/alicia_grasp_modes/src/alicia_grasp_modes/rgb_observation_handoff.py'
FILES = [HERE/'arrival_dense_candidate.py', HERE/'test_arrival_dense_candidate.py', Path(__file__).resolve(), APPEARANCE]
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
before = {str(p): sha(p) for p in FILES}
command = [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', str(HERE/'test_arrival_dense_candidate.py'),
           '--basetemp', str(OUT/(VERSION+'_tmp')), '--junitxml', str(XML)]
with LOG.open('w') as stream:
    completed = subprocess.run(command, stdout=stream, stderr=subprocess.STDOUT, check=False)
if completed.returncode:
    print('TEST_FAILED', completed.returncode, LOG)
    sys.exit(completed.returncode)

freeze_started = time.monotonic()
reference = candidate.freeze_reference(fixture.REFERENCE_INPUT['color'], fixture.REFERENCE_INPUT['recorded_refined_mask'],
                                       fixture.REFERENCE_INPUT['rgb_valid'], fixture.LAST['source_stamp_ns'])
freeze_elapsed = time.monotonic()-freeze_started
results = []
for source in fixture.SOURCES:
    frame = fixture.load_frame(source)
    variants = [('recorded_object', frame)] + [(name, fixture.challenge(frame, name)) for name in
        ['central_logo_peripheral_permutation', 'different_lettering_same_palette', 'hue_shift',
         'brightness_inversion', 'textureless', 'mask_intrusion', 'empty_mask']]
    for name, value in variants:
        started = time.monotonic()
        evidence = fixture.run(reference, source, value, clock=time.monotonic, deadline=started+1.)
        results.append(dict(source_ns=source, variant=name, elapsed_sec=time.monotonic()-started, evidence=asdict(evidence)))

# Independently time original fixed ORB proposals, including both detections,
# matching and RANSAC, with frozen reference reused for a view transition.
orb = cv2.ORB_create(nfeatures=1000, scaleFactor=1.2, nlevels=8, edgeThreshold=15,
                     firstLevel=0, WTA_K=2, scoreType=cv2.ORB_HARRIS_SCORE, patchSize=31, fastThreshold=20)
matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
def detect(image, mask):
    inner = cv2.erode((mask > 0).astype(np.uint8)*255, np.ones((7, 7), np.uint8))
    return orb.detectAndCompute(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), inner)
benchmarks = []
for source in fixture.SOURCES:
    frame = fixture.load_frame(source)
    start = time.monotonic()
    kr, dr = detect(reference.bgr, reference.mask)
    kc, dc = detect(frame['color'], frame['mask'])
    forward = {x[0].queryIdx: x[0] for x in matcher.knnMatch(dr, dc, k=2) if len(x) == 2 and x[0].distance < .75*x[1].distance}
    reverse = {x[0].queryIdx: x[0] for x in matcher.knnMatch(dc, dr, k=2) if len(x) == 2 and x[0].distance < .75*x[1].distance}
    matches = [x for i, x in forward.items() if x.trainIdx in reverse and reverse[x.trainIdx].trainIdx == i]
    src = np.array([kr[x.queryIdx].pt for x in matches], np.float32)
    dst = np.array([kc[x.trainIdx].pt for x in matches], np.float32)
    cv2.setRNGSeed(1729)
    H, inliers = cv2.findHomography(src, dst, cv2.RANSAC, 3., maxIters=2000, confidence=.995)
    proposal_sec = time.monotonic()-start
    assert np.allclose(H/H[2, 2], fixture.H_MAP[source]/fixture.H_MAP[source][2, 2], rtol=0., atol=1e-10)
    proposal = candidate.propose_homography(reference, source, H)
    evidence = candidate.evaluate_appearance(reference, frame['color'], frame['mask'], frame['rgb_valid'], source,
                                             proposal, deadline_monotonic=start+1.)
    total = time.monotonic()-start
    benchmarks.append(dict(source_ns=source, reference_freeze_sec=freeze_elapsed, proposal_sec=proposal_sec,
                           proposal_and_evaluation_sec=total, freeze_plus_proposal_plus_evaluation_sec=freeze_elapsed+total,
                           code=evidence.code, appearance_match=evidence.appearance_match))

report = dict(record=fixture.MANIFEST['record'], reference_source_ns=reference.source_stamp_ns,
              reference_digest=reference.digest, camera_shape=list(reference.mask.shape),
              reference_freeze_sec=freeze_elapsed,
              thresholds=dict(existing_histogram_and_contour='native HandoffPolicy',
                  maximum_AB_distance='native HandoffPolicy.max_colour_distance', minimum_bidirectional_mask_iou=.8,
                  minimum_bidirectional_retained_fraction=.85, gain_range=[.5, 2.], gain_clipping=False,
                  minimum_holdout_ncc=.65, maximum_holdout_nrmse=.8, minimum_test_cells=16,
                  minimum_good_cell_quadrants=3, minimum_good_cell_fraction_of_all_reference_preselected_test_cells=.5,
                  good_cell_ncc=.7),
              results=results, benchmarks=benchmarks, source_sha256=before,
              unchanged_original_three_consecutive_rule=True, production_connected=False,
              limitations=[
                  'Eleven genuine recorded neighboring frames, not the twelve exact online evaluated sources.',
                  'Nine appearance-only qualifications and two refusals; no existing arrival three-frame rule is bypassed.',
                  'Fixed H may contain outside-object descriptor support; it proposes only and grants no identity authority.',
                  'Dense measurements use original nearest pixels within both masks; H is estimated, not metric registration.',
                  'Current-source train/test duplicates are removed from training. Spatial correlation and H-estimation leakage remain.',
                  'Thresholds were chosen using this device record. Synthetic challenges are not real look-alike object validation.',
                  'The original histogram-passing path deliberately remains unchanged and can accept spatially shuffled same-histogram content.',
                  'No source freshness, epoch, owner, depth, collision, motion or execution authority is granted by this module.',
                  'Timing is offline on these 653x489 inputs, not an under-load real-time deadline guarantee.',
              ])
report_path = OUT/(VERSION+'_recorded_report.json')
report_path.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
after = {str(p): sha(p) for p in FILES}
manifest = dict(command=command, source_before=before, source_after=after, source_unchanged=before == after,
                exit_code=completed.returncode, test_xml=dict(path=str(XML), sha256=sha(XML)),
                test_log=dict(path=str(LOG), sha256=sha(LOG)),
                recorded_report=dict(path=str(report_path), sha256=sha(report_path)), production_connected=False,
                hardware_access=False)
manifest_path = OUT/(VERSION+'_manifest.json')
manifest_path.write_text(json.dumps(manifest, indent=2)+'\n')
positive = [r for r in results if r['variant'] == 'recorded_object']
negative = [r for r in results if r['variant'] != 'recorded_object']
print(json.dumps(dict(manifest=str(manifest_path), manifest_sha256=sha(manifest_path),
                     report=str(report_path), report_sha256=sha(report_path),
                     source_unchanged=before == after,
                     positive_qualified=sum(r['evidence']['appearance_match'] for r in positive), positive_total=len(positive),
                     negative_qualified=sum(r['evidence']['appearance_match'] for r in negative), negative_total=len(negative),
                     freeze_ms=freeze_elapsed*1000,
                     full_pipeline_ms_range=[min(r['freeze_plus_proposal_plus_evaluation_sec'] for r in benchmarks)*1000,
                                             max(r['freeze_plus_proposal_plus_evaluation_sec'] for r in benchmarks)*1000])))
