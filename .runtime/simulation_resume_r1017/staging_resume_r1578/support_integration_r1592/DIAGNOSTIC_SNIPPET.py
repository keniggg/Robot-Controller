# Insert these functions into the reviewed full-task support helper.
# Requires its existing W/C/SOURCE/CLOCK_SOURCE/DIAG_* constants and
# need/read/reference/checked_path/declared_delta/Path/json helpers.

def diagnostic_source_transition():
    transition = declared_delta(CLOCK_SOURCE, SOURCE, DIAG_PLAN, live=True)
    before, after, plan = read(reference(CLOCK_SOURCE)), read(reference(SOURCE)), read(reference(DIAG_PLAN))
    diagnostic = str(W/'simulation_validation/planning_diagnostics.py')
    codec = str(W/'simulation_validation/support_diagnostic_codec.py')
    need(transition['changed'] == [diagnostic] and transition['added'] == [codec]
         and {k:v for k,v in before.items() if k != 'canonical_source_sha256'}
         == {k:v for k,v in after.items() if k != 'canonical_source_sha256'},
         'support diagnostic transition changed another source or selection record')
    need(plan['component'] == reference(DIAG_COMPONENT)
         and plan['original_function_and_verdicts_preserved'] is True
         and plan['physical_or_algorithm_parameters_changed'] is False
         and plan['observer32_enabled'] is False and plan['diagnostic_record_schema'] == 2
         and plan['host_decoder_ready'] is False and plan['no_automatic_physical_launch'] is True,
         'support diagnostic application scope differs')
    application_ref = reference(DIAG_PLAN.parent/'application.json')
    application = read(application_ref)
    need(application['plan'] == reference(DIAG_PLAN) and application['source_manifest'] == reference(SOURCE)
         and application['targets'] == [reference(diagnostic), reference(codec)]
         and application['all_source_hashes_verified'] is True
         and application['production_unchanged'] is True and application['physical_task_started'] is False,
         'support diagnostic actual source application differs')
    return dict(transition, application=application_ref, original_numeric_predicates_changed=False)


def diagnostic_prerequisites():
    transition = diagnostic_source_transition()
    component, checks = read(reference(DIAG_COMPONENT)), read(reference(DIAG_CHECKS))
    for summary, count, manifest in ((component, 26, CLOCK_SOURCE), (checks, 12, SOURCE)):
        need(summary['all_passed'] is True and summary['collected'] == summary['executed'] == count
             and summary['source_manifest'] == reference(manifest)
             and summary['exact_collected_test_coverage'] is True and not summary['source_changed']
             and all(summary[k] == 0 for k in ('failures', 'errors', 'skipped', 'physical_steps'))
             and summary['hardware_connected'] is False,
             'support diagnostic finite check provenance or verdict differs')
    need(component['performance_screen_passed'] is True and component['fixture_bytes_unchanged'] is True
         and component['component_only'] is True and component['full_task_speedup_claimed'] is False,
         'support diagnostic component scope differs')
    criteria = read(checks['criteria'])
    active = read(reference(SOURCE))['canonical_source_sha256']
    targets = [str(W/'simulation_validation'/n) for n in ('planning_diagnostics.py', 'support_diagnostic_codec.py')]
    need(criteria['source_manifest'] == reference(SOURCE)
         and criteria['application'] == transition['application'], 'canonical12 application binding differs')
    for phase in ('collect', 'run'):
        row = checks[phase]; binding = read(row['canonical_import_binding']); iso = read(row['isolation'])
        need(binding['source_manifest'] == reference(SOURCE) and binding['staging_module_substitution'] is False
             and binding['physical_steps'] == 0 and binding['hardware_connected'] is False
             and len(binding['bindings']) == 2
             and [x['source']['path'] for x in binding['bindings']] == targets,
             'canonical12 actual module binding missing')
        for item in binding['bindings']:
            p = item['source']['path']
            need(item['co_filename'] == p and item['source'] == reference(p)
                 and item['source']['sha256'] == active[p], 'canonical12 imported code path/hash differs')
        need(iso['passed'] is True and iso['returncode'] == 0
             and iso['source_manifest_sha256'] == criteria['test_manifest']['sha256']
             and not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts'],
             'canonical12 isolation differs')
        found = set()
        for audit_ref in row['imports']:
            audit = read(audit_ref)
            need(audit['complete'] is True and not audit['violations'], 'canonical12 import audit incomplete')
            for item in audit['sources']:
                if item['path'] in targets:
                    need(item['category'] == 'project' and item['sha256'] == item['expected_sha256']
                         == active[item['path']], 'canonical12 diagnostic import hash differs')
                    found.add(item['path'])
        need(found == set(targets), 'canonical12 diagnostic sources not actually imported')
    validated_ref = reference(DIAG_PLAN.parent/'validated.json'); validated = read(validated_ref)
    need(validated['all12_passed'] is True and validated['source_manifest'] == reference(SOURCE)
         and validated['application'] == transition['application']
         and validated['canonical_import_regression'] == reference(DIAG_CHECKS)
         and validated['component'] == reference(DIAG_COMPONENT) and validated['automatic_deployment'] is False,
         'support diagnostic validation receipt differs')
    return dict(support_diagnostic_plan=reference(DIAG_PLAN), support_diagnostic_component=reference(DIAG_COMPONENT),
        support_diagnostic_checks=reference(DIAG_CHECKS), support_diagnostic_validation=validated_ref,
        support_diagnostic_source_transition=transition)


def actual_support_diagnostic_evidence(physics):
    """Host-only JSON/SHA custody proof; no isolated decoder or NPY execution."""
    import re
    root = Path(physics)
    output = root/'production_graph/planning_diagnostics'
    need(root.is_absolute() and root.resolve(strict=True) == root
         and output.resolve(strict=True) == output, 'support diagnostic output root is not canonical')
    source = read(reference(SOURCE))['canonical_source_sha256']
    runtime_ref = reference(root/'production_graph_process/runtime.json'); runtime = read(runtime_ref)
    pid = runtime['pid']
    need(type(pid) is int and pid > 0 and runtime['hardware_connected'] is False,
         'actual diagnostic graph process identity invalid')
    audit_ref = reference(root/('imports.%d.json' % pid)); audit = read(audit_ref)
    need(audit['pid'] == pid and audit['complete'] is True and not audit['violations'],
         'actual diagnostic graph import audit incomplete')
    imports = []
    for name in ('planning_diagnostics.py', 'support_diagnostic_codec.py'):
        p = str(W/'simulation_validation'/name); hits = [x for x in audit['sources'] if x['path'] == p]
        need(len(hits) == 1 and hits[0]['category'] == 'project'
             and hits[0]['sha256'] == hits[0]['expected_sha256'] == source[p] == reference(p)['sha256'],
             'actual diagnostic canonical source not imported: '+p)
        imports.append(reference(p))
    summary_ref = reference(output/'results.json'); summary = read(summary_ref)
    calls = summary['observation_support_calls']
    need(type(calls) is int and calls > 0 and summary['observation_support_record_limit'] == 256
         and summary['observation_support_record_errors'] == []
         and summary['observation_support_recording_complete'] is True
         and summary['verdicts_modified'] is False and summary['hardware_connected'] is False,
         'support diagnostic summary incomplete or contains a recording error')
    reports = sorted(output.glob('observation_support_[0-9][0-9][0-9][0-9].json'))
    metrics_paths = sorted(output.glob('observation_support_[0-9][0-9][0-9][0-9]_metrics.json'))
    need(len(reports) == min(calls, 256)
         and [p.name for p in reports] == ['observation_support_%04d.json' % n for n in range(1, min(calls, 256)+1)]
         and metrics_paths == [p.with_name(p.stem+'_metrics.json') for p in reports]
         and not list(output.glob('observation_support_*_error.json')),
         'support diagnostic report/metrics pairing or error inventory differs')
    tag = '__support_ticket_array_v1__'; codec = 'lossless_support_ticket_arrays_v1'
    blobs = {}; records = []
    def nonnegative(value):
        return type(value) is int and value >= 0
    def walk(value, allow_arrays):
        if isinstance(value, list):
            return sum(walk(x, allow_arrays) for x in value)
        if not isinstance(value, dict):
            return 0
        if tag not in value:
            return sum(walk(x, allow_arrays) for x in value.values())
        need(allow_arrays and set(value) == {tag}, 'support array marker outside ticket or mixed mapping')
        description = value[tag]
        need(isinstance(description, dict) and set(description) == {'file','dtype','shape','original_strides','original_writeable'},
             'support array metadata fields differ')
        ref = description['file']; path = Path(ref['path']); digest = ref['sha256']
        need(isinstance(digest, str) and re.fullmatch('[0-9a-f]{64}', digest) is not None
             and path.parent == output and path.name == 'support_array_'+digest+'.npy'
             and path.resolve(strict=True) == path and not path.is_symlink()
             and path.stat().st_size <= 64*1024**2+65536, 'support array escaped bound root or size')
        need(isinstance(description['dtype'], str) and bool(description['dtype'])
             and isinstance(description['shape'], list) and isinstance(description['original_strides'], list)
             and len(description['shape']) == len(description['original_strides']) <= 32
             and all(nonnegative(x) for x in description['shape'])
             and all(type(x) is int for x in description['original_strides'])
             and type(description['original_writeable']) is bool, 'support array declared layout malformed')
        checked_path(ref)
        blobs[str(path)] = ref
        return 1
    for path, metrics_path in zip(reports, metrics_paths):
        need(not path.is_symlink() and not metrics_path.is_symlink(), 'support diagnostic report symlink forbidden')
        report_ref = reference(path); report = read(report_ref)
        metrics_ref = reference(metrics_path); metrics = read(metrics_ref)
        need(report['schema'] == 2 and report['diagnostic_codec'] == codec
             and report['verdict_modified'] is False and report['execution_authority'] is False
             and type(report['source_stamp_ns']) is int and report['source_stamp_ns'] > 0
             and isinstance(report['result'], list) and len(report['result']) == 2
             and all(isinstance(item, dict) for item in report['result']),
             'support report schema/result/authority differs')
        occurrences = walk(report['ticket'], True); walk(report['result'], False)
        need(metrics['schema'] == 1 and metrics['codec'] == codec and metrics['record'] == report_ref
             and checked_path(metrics['record']) == path and metrics['blob_occurrences'] == occurrences
             and all(nonnegative(metrics[k]) for k in ('blob_occurrences','blob_writes','blob_reuses','blob_written_bytes'))
             and metrics['blob_writes'] + metrics['blob_reuses'] == occurrences,
             'support metrics/reference/array occurrence binding differs')
        need(all(nonnegative(metrics[k]) for k in ('original_call_wall_ns','original_call_thread_cpu_ns',
                 'recorder_lock_wait_ns','completed_record_wall_ns'))
             and metrics['metrics_receipt_write_excluded'] is True
             and metrics['encode_totals_include_array_stages'] is True and metrics['timings_additive'] is False
             and metrics['file_write_is_not_fsync_or_device_latency'] is True
             and metrics['clock'] == 'actual host perf_counter_ns/thread_time_ns'
             and metrics['hardware_connected'] is False, 'support timing scope or fields differ')
        stages = metrics['stages']
        need(isinstance(stages, dict) and {'encode_ticket_total','encode_result_total','json_encode','json_write',
             'json_byte_readback','json_memory_sha256','json_readback_sha256'} <= set(stages),
             'support diagnostic completed timing stages missing')
        for timing in stages.values():
            need(set(timing) == {'calls','wall_ns','thread_cpu_ns'} and all(nonnegative(x) for x in timing.values())
                 and timing['calls'] > 0, 'support diagnostic stage timing malformed')
        records.append(dict(report=report_ref, metrics=metrics_ref, source_stamp_ns=report['source_stamp_ns'],
            array_occurrences=occurrences, timings=metrics))
    return dict(passed=True, source_manifest=reference(SOURCE), graph_runtime=runtime_ref,
        graph_import_audit=audit_ref, actual_canonical_sources=imports, summary=summary_ref,
        report_count=len(records), original_support_call_count=calls, records=records,
        unique_blobs=[blobs[p] for p in sorted(blobs)], host_decoded_array_values=False,
        declared_layout_only=True, all_referenced_file_hashes_verified=True,
        original32_predicates_changed=False, timings_additive=False,
        source_timestamps_substituted=False, real_time_performance_accepted=False)
