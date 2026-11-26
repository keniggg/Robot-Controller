"""Frozen M3 post-tracker vision stage for the isolated contact worker."""
import time


METHODS = ('V1', 'V2')
ARMS = ('M0', 'M3')


def _check(value, message):
    if not value:
        raise RuntimeError(message)


def _current_evidence(raw, frame):
    return (raw['visual_valid'] and raw['is_new_observation']
            and raw['evidence_frame_id'] == frame['frame_id']
            and raw['evidence_source_step'] == frame['source_step']
            and raw['evidence_delivery_step'] == frame['delivery_step'])


def _refreshed(np, raw, mask, valid, support):
    """Retain tracker freshness while recomputing mask-linked frozen diagnostics."""
    record = raw.copy()
    diag = raw['diagnostics'].copy()
    if mask is None:
        record['mask_bbox_xywh'] = record['mask_center_uv'] = None
    else:
        v, u = np.nonzero(mask)
        pixels = len(v)
        n_support = int(np.count_nonzero(mask & support))
        n_valid = int(np.count_nonzero(mask & valid))
        diag.update(predicted_mask_pixels=pixels, predicted_support_pixels=n_support,
                    predicted_valid_depth_pixels=n_valid,
                    predicted_depth_valid_fraction=n_valid/n_support if n_support else None,
                    predicted_depth_coverage_of_mask=n_valid/pixels)
        record['mask_bbox_xywh'] = [int(u.min()), int(v.min()), int(u.max())+1-int(u.min()),
                                    int(v.max())+1-int(v.min())]
        record['mask_center_uv'] = [float(u.mean()), float(v.mean())]
    record['diagnostics'] = diag
    return record


class M3Stage:
    """The tracker owns temporal propagation. Recovery owns only a separate result."""
    def __init__(self, np, gate_type, gate_config, frozen_recovery, q2_type, q2_config,
                 recovery_settings):
        self.np = np
        self.gate_type, self.gate_config = gate_type, gate_config
        self.region = frozen_recovery
        self.q2_type, self.q2_config = q2_type, q2_config
        self.settings = recovery_settings
        self.reset()

    def reset(self):
        self.appearance = self.q2_type(self.q2_config)
        self.anchor = None
        self.q1 = {arm: self.gate_type(self.gate_config) for arm in ARMS}
        self.q2 = {arm: {method: self.q2_type(self.q2_config) for method in METHODS} for arm in ARMS}
        self.times = None

    def require_calibration(self, rgb, depth, support, frame):
        shape = depth.shape
        _check(depth.ndim == 2 and depth.dtype == self.np.float32 and support.dtype == self.np.bool_
               and support.shape == shape and rgb.shape == (*shape, 3) and rgb.dtype == self.np.uint8
               and self.region.calibration(frame, shape) is not None, 'M3_REAL_PIXEL_CALIBRATION_REQUIRED')
        valid = self.region.depth_valid(depth, support, self.settings)
        _check(bool(valid.any()), 'M3_NO_VALID_METRIC_DEPTH')
        return valid

    def consume(self, tracker, packet):
        np = self.np
        frame = packet['frame']
        rgb = packet['rgb_bgr']
        depth = packet['depth_m']
        support = packet['depth_support']
        accepted = packet['accepted_detector_mask']
        valid = self.require_calibration(rgb, depth, support, frame)
        new_anchor = bool(frame['accepted_detector_anchor'])
        _check(new_anchor == (accepted is not None), 'M3_ACCEPTED_ANCHOR_PACKET_MISMATCH')
        stamp = time.monotonic_ns
        times = {'tracker_start_ns': stamp()}
        output = tracker.step(frame, rgb, depth, support, accepted)
        times['tracker_end_ns'] = stamp()
        times['M3_start_ns'] = stamp()
        if new_anchor:
            _check(frame['detection_scheduled'] and packet['prediction_status'] == 'qualified_anchor'
                   and frame['source_step'] <= frame['delivery_step']
                   and frame['source_time_s'] <= frame['delivery_time_s'], 'M3_ILLEGAL_ANCHOR')
            self.anchor = {key: frame[key] for key in ('frame_id','source_step','delivery_step','source_time_s',
                                                       'delivery_time_s')}
            self.appearance.anchor(rgb, accepted)
            for branch in self.q2.values():
                for gate in branch.values():
                    gate.anchor(rgb, accepted)
        method_times, records, layers, branches = {}, {}, {}, {}
        for method in METHODS:
            method_times[method] = {'M3_start_ns': stamp()}
            raw, base = output[method]
            raw.update(is_new_observation=raw['visual_quality_status'] in ('tracker_update','detector_seed')
                       and raw['visual_valid'], evidence_kind=('tracker' if raw['tracker_valid'] else
                       'detector' if raw['detector_valid'] else None))
            current = _current_evidence(raw, frame)
            eligible = bool(current and not new_anchor and raw['tracker_valid'] and raw['evidence_kind']=='tracker'
                            and base is not None and base.any())
            present = base is not None and base.any()
            if new_anchor:
                _check(current and present and raw['evidence_kind']=='detector' and np.array_equal(base,accepted),
                       'M3_ANCHOR_PASSTHROUGH_NOT_BIT_EXACT')
            rasters, evidence = self.region.recover(base,rgb,depth,support,frame,self.appearance,self.settings,eligible)
            layers[method] = rasters
            picked = None if not present else (base if not eligible else base | rasters['joint'])
            branches[method] = {'M0': base if present else None,'M3':picked}
            records[method] = (raw, eligible, evidence, bool(current))
            method_times[method]['M3_end_ns'] = stamp()
        times['M3_end_ns'] = stamp()
        times['Q1_start_ns'] = stamp()
        q1 = {}
        outside = {}
        for method in METHODS:
            method_times[method]['Q1_start_ns'] = stamp()
            raw = records[method][0]
            for arm in ARMS:
                candidate = branches[method][arm]
                record = _refreshed(np,raw,candidate,valid,support)
                decision, out = self.q1[arm].step(method,record,frame,rgb,depth,support,candidate)
                q1[method,arm] = {**record,**decision}
                if arm == 'M3':
                    outside[method] = out
            method_times[method]['Q1_end_ns'] = stamp()
        times['Q1_end_ns'] = stamp()
        times['Q2_start_ns'] = stamp()
        results = {}
        for method in METHODS:
            method_times[method]['Q2_start_ns'] = stamp()
            raw, eligible, evidence, current = records[method]
            base, mask = branches[method]['M0'],branches[method]['M3']
            for arm in ARMS:
                item = q1[method,arm]
                item_mask = branches[method][arm]
                verdict = self.q2[arm][method].evaluate(rgb,item_mask)
                first = item['q1_state']
                state = verdict['status'] if first == 'VALID' else ('UNKNOWN' if first == 'UNCERTAIN' else first)
                item.update(q2_state=state, q2_reason=verdict['reason'] if first=='VALID' else item['q1_reason'],
                            q2_features=verdict, available_for_use=bool(first=='VALID' and state=='VALID'
                                                                      and current and item_mask is not None),
                            original_visual_failure_reason=raw['visual_reject_reason'])
            method_times[method]['Q2_end_ns'] = stamp()
            main = q1[method,'M3']
            main.update(m3_update=eligible, m3_added_pixels=int(layers[method]['joint'].sum()),
                        current_tracker_evidence=current, recovery_evidence=evidence,
                        m3_anchor=None if self.anchor is None else dict(self.anchor),
                        tracker_transform=tracker.transform_events[method],m0_shadow=q1[method,'M0'],
                        method_timing_ns=method_times[method])
            results[method] = (main, mask, tracker.rejected_proposals[method], outside[method], base, layers[method])
        times['Q2_end_ns'] = stamp()
        self.times = times
        return results
