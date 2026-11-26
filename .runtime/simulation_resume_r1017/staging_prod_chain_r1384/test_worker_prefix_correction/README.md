Staging test fixture correction only.

The actual 1402 consumer run reported two failures in the commit_written variants of test_actual_worker_control_prefix_rechecks_late_return_before_next_write_or_step. The current extracted worker prefix accesses args.main_motion_speed_component before graph.commit_written, but its manually constructed args fixture omitted this optional diagnostic selector.

The proposed file supplies main_motion_speed_component=False, keeping that unrelated diagnostic path disabled. The actual CLI defines this as an optional Path (unset None), so False preserves the same disabled branch for this explicitly constructed fixture. Runtime source, deadlines, operator stop handling, control-write counts, dynamic-state checks and no-physical-step assertions are unchanged.

Static review found exactly three args attributes in the selected prefix: run_id, closure_phase_qualification and main_motion_speed_component. All three are now explicitly provided. Other loaded names are already fixture bindings, builtins or assigned earlier within this prefix. AST parsing passed; no test was executed. The parent owns source freezing, application and real checks.
