# Existing collector fields, before implementation

|Field|Status|Existing evidence|Adapter scope|
|---|---|---|---|
|capture_id + six_planes|supported|upstream_depth.validate binds source_stamp/activation/SDK frames and six payload hashes|preserve exact binding; reject duplicate or mixed identities|
|per_plane_K_distortion_units|supported_partial|native/color/geometry K and SDK unit in profile; output geometry and mask distinct|write one descriptor per plane; no geometry-model guessing|
|geometric_domain_and_numerical_validity|supported_partial|rgb_observed bitmap and selected valid_depth masks|save observed-domain and numerical-valid masks separately for every plane; unknown if absent|
|SDK_frame_number_and_time|supported|device_frames includes color/depth frame numbers and device timestamps/domains|preserve whole per-stream record and source clock meaning|
|actual_configuration|supported_partial|profile is saved runtime; before/after /camera are asynchronous configuration|retain configured values separately from same-read owner evidence|
|advanced_parameters_raw_JSON|missing|no complete advanced JSON in self-captured metadata|accept explicitly capture/owner-bound raw UTF8 readback plus SHA; absent remains unknown|
|filter_owner_epoch|missing_partial|per-read regional qualifications exist; complete private owner/epoch not in normal upstream descriptor|new passive evidence input, same capture binding; cannot infer from activation stamp|
|filter_qualifications_reset_reason|supported_partial|regional same-read evidence available; some reasons/epochs absent|preserve exact evidence, record unknown rather than false or default reset|
|all_source_inputs_and_drops|missing_partial|burst counts are selected subscriber events; publisher/SDK rejects not fully connected|separate source counters from observer counts; gaps/evictions/rejections explicit|
|writer_counts_and_seal|supported_partial|Writer is exclusive and SHA-readback verified; bounded buffers may evict|stream bounded snapshots, count every observed event/rejection/overflow, immutable seal|
|longer_capture_budget|not_confirmed|30 warmup +150 analysis is a proposal|keep pending; no default180, quality selection or sample-independence claim|
|precise_temporal_replay|unavailable|old sequences/state incomplete|no replay; frozen processed output preserved; completeness stays unknown|
