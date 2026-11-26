"""Apply reviewed path/output/offline-boundary adaptations to new copies only."""
import ast
import json
from pathlib import Path
import shutil

F=Path(__file__).resolve().parents[1]


def replace(s,a,b):
    if s.count(a)!=1:raise RuntimeError('ambiguous adaptation anchor: '+a[:80])
    return s.replace(a,b)


def main():
    changes=[]
    for version in ('prep','passive'):
        root=F/'src'/version
        name='rgbd_recorder_prep_20261027T030256Z' if version=='prep' else 'rgbd_passive_wiring_20261027T062204Z'
        origin=F.parents[1]/'sources'/name
        for original in origin.rglob('*.py'):
            shutil.copy2(str(original),str(root/original.relative_to(origin)))
        for name in ('research_paths.py','offline_guard.py'):
            shutil.copy2(str(F/'tools'/name),str(root/name))
        shutil.copy2(str(F/'tools/worker_template.py'),str(root/'worker_runner.py'))
        (root/'frozen_helpers.py').write_text('''"""Load exact mapped frozen sources, verify retained SHA, never guess by basename."""
import importlib.util
from research_paths import frozen_source,load_context
CONTEXT=load_context()

def load(name,identity):
    path=frozen_source(identity)
    spec=importlib.util.spec_from_file_location(name,str(path))
    module=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

legacy=load('recorder_frozen_legacy_helpers','collector_legacy')
upstream=load('recorder_frozen_upstream_helpers','upstream_depth')
geometry=load('recorder_frozen_bitmap_helpers','geometry_bitmap')
''')
        p=root/'recorder.py';s=p.read_text()
        s=replace(s,"SANSTAND = Path('/media/zhuyupei/SanStand')\nOFFLINE_ROOT = SANSTAND / '实验记录/Robot-Controller/maintenance'\nLIVE_ROOT = Path('/home/zhuyupei/alicia_wa_full/picture/rgbd_upstream_sessions')",
            "from research_paths import checked_output,run_root\nOFFLINE_ROOT = run_root()\nLIVE_ROOT = None  # Real device recording is unavailable in this offline copy.")
        s=replace(s,"        self.root = Path(output).absolute()\n        allowed = LIVE_ROOT if source_kind == 'live_observer' else OFFLINE_ROOT",
            "        if source_kind == 'live_observer':\n            raise ContractError('real device recording is disabled in the isolated offline copy')\n        self.root = checked_output(output)\n        allowed = OFFLINE_ROOT")
        s=replace(s,"        if source_kind != 'live_observer' and not os.path.ismount(SANSTAND):\n            raise RecordingError('SanStand unavailable; no system disk fallback')\n",'')
        s=replace(s,"        if (self.kind != 'live_observer' and not os.path.ismount(SANSTAND)) or self.root.stat().st_dev != self.device:",
            "        if checked_output(self.root) != self.root or self.root.stat().st_dev != self.device:")
        p.write_text(s)
        p=root/'live_once.py';s=p.read_text()
        s=replace(s,"        if args.output is None or args.log_root is None or not 0 < args.timeout_sec <= 600:",
            "        raise ValueError('real ROS entry disabled in isolated offline copy; no subscription or ticket authorization')\n        if args.output is None or args.log_root is None or not 0 < args.timeout_sec <= 600:")
        p.write_text(s)
        # Archive/collection/old source-generation entrypoints cannot run from this research copy.
        for name in ('check_contract_fixture.py','check_existing_samples.py','finish_preparation.py','finish_delivery.py','wire_candidate.py','export_passive_examples.py'):
            p=root/name
            if not p.exists():continue
            s=p.read_text()
            mains=[n for n in ast.parse(s).body if isinstance(n,ast.FunctionDef) and n.name=='main']
            if len(mains)!=1:raise RuntimeError('ambiguous actual main function in '+name)
            first=mains[0].body[0];index=first.lineno-1
            if isinstance(first,ast.Expr) and isinstance(first.value,ast.Constant) and isinstance(first.value.value,str):index=first.end_lineno
            lines=s.splitlines(True);lines.insert(index,"    raise RuntimeError('historical entrypoint disabled; use guarded post-relocation regression only')\n")
            s=''.join(lines)
            p.write_text(s)
        (root/'run_offline_suite.py').write_text('''"""Post-relocation research suite entry, independent of cwd."""
import runpy
import sys
from pathlib import Path
sys.excepthook=sys.__excepthook__
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from research_paths import layout
code,followup,run,cfg=layout()
sys.argv=[str(followup/'tools/run_regression.py'),'--variant',cfg['version']]+sys.argv[1:]
sys.path.insert(0,str(followup/'tools'))
runpy.run_path(str(followup/'tools/run_regression.py'),run_name='__main__')
''')
        if version=='passive':
            p=root/'passive_sink.py';s=p.read_text()
            s=replace(s,'        self.root = Path(output)','        from research_paths import checked_output\n        self.root = checked_output(output)')
            s=replace(s,"            initial_filter_state='unknown',precise_filter_replay=False,physical_accuracy_verified=False,",
                "            context_readiness=dict(status='unknown',reason='TF chain, full-window coverage, clocks and message freshness not validated by file/counter acceptance'),\n            capture_accepted_scope='software recording budget/integrity only; not TF/feedback/physical-task acceptance',\n            initial_filter_state='unknown',precise_filter_replay=False,physical_accuracy_verified=False,")
            p.write_text(s)
            p=root/'passive_runtime.py';s=p.read_text()
            s=replace(s,"        if config.get('enabled') is not True:raise ValueError('explicit enabled flag required')",
                "        if config.get('enabled') is not True:raise ValueError('explicit enabled flag required')\n        from research_paths import require_simulation,checked_output\n        require_simulation(config)\n        checked_output(config['control_directory']);checked_output(config['output_root'])")
            s=replace(s,"        if self.active or (self.finalizer and self.finalizer.is_alive()):raise ValueError('recording already active/draining')",
                "        if self.kind!='synthetic_fixture':raise ValueError('only explicit synthetic_fixture enabled branch is allowed in offline copy')\n        if self.active or (self.finalizer and self.finalizer.is_alive()):raise ValueError('recording already active/draining')")
            p.write_text(s)
            p=root/'request_fixed_view_once.py';s=p.read_text()
            s=replace(s,"        control=args.control_directory","        raise ValueError('real camera recording tickets disabled in isolated offline copy')\n        control=args.control_directory")
            p.write_text(s)
            p=root/'tests/passive_common.py';s=p.read_text()
            s=replace(s,"output_root=str(self.root),source_kind='synthetic_fixture')","output_root=str(self.root),source_kind='synthetic_fixture',simulation_only=True,external_access_allowed=False)")
            p.write_text(s)
            p=root/'tests/test_passive_context.py';s=p.read_text()
            s=replace(s,"with self.assertRaisesRegex(ValueError,'context unknown'):self.start(rt,m)","with self.assertRaisesRegex(ValueError,'synthetic_fixture'):self.start(rt,m)")
            p.write_text(s)
            defaults=json.loads((root/'passive_recording.defaults.json').read_text())
            defaults.update(enabled=False,adapter_root=str(root),control_directory=str(F/'runs/passive/disabled_control'),
                output_root=str(F/'runs/passive/disabled_output'),simulation_only=False,external_access_allowed=False,
                note='real configuration remains disabled; only explicit synthetic_fixture under offline guard may use enabled branch; no deployment or device ticket')
            (root/'passive_recording.defaults.json').write_text(json.dumps(defaults,indent=2)+'\n')
            p=root/'candidate_ws/src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp/vision/passive_bootstrap.py'
            p.write_text('''"""Disabled by default. Enabled branch is exclusively guarded simulation."""
from pathlib import Path

def create_runtime(config,camera_config,ros):
    if config.get('enabled') is not True:return None
    from research_paths import require_simulation,layout
    require_simulation(config)
    code=layout()[0]
    if Path(config['adapter_root']).resolve()!=code:raise ValueError('adapter_root does not match current explicit copy')
    import passive_runtime
    if Path(passive_runtime.__file__).resolve()!=code/'passive_runtime.py':raise ValueError('loaded adapter module belongs to another root')
    return passive_runtime.PassiveRuntime(config,camera_config,ros)
''')
        for p in root.rglob('*.py'):ast.parse(p.read_text(),filename=str(p))
        changes.append(dict(version=version,code_root=str(root),frame_geometry_counter_and_filter_threshold_algorithms_unchanged=True,
            changed_scope='explicit loader identity, output namespace, guarded runners, offline-only enabled boundary, context unknown annotation'))
    (F/'checks/adaptation_scope.json').write_text(json.dumps(changes,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(adapted_variants=['prep','passive'],real_configuration_enabled=False,all_active_outputs_inside_followup=True)))


if __name__=='__main__':main()
