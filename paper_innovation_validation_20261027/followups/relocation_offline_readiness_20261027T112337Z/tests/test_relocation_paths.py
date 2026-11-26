"""Post-relocation identity/output regressions; no external service calls."""
import copy
import importlib
import json
import os
from pathlib import Path
import shutil
import socket
import subprocess
import sys

from common import Case
import frozen_helpers
import research_paths as paths

HERE=Path(paths.__file__).resolve().parent


class RelocationPaths(Case):
    def copy_case(self):
        code=self.root/'independent_copy';code.mkdir()
        for name in ('context.json','layout.json','path_mapping.json'):shutil.copy2(str(HERE/name),str(code/name))
        (code/'vendor').mkdir()
        for name in ('legacy_capture.py','upstream_depth.py','geometry_helpers.py'):shutil.copy2(str(HERE/'vendor'/name),str(code/'vendor'/name))
        layout=json.loads((code/'layout.json').read_text())
        layout.update(followup_relative=os.path.relpath(paths.followup_root(),code),run_relative=os.path.relpath(paths.run_root(),code))
        (code/'layout.json').write_text(json.dumps(layout))
        return code

    def edit_mapping(self,code,change):
        p=code/'path_mapping.json';data=json.loads(p.read_text());change(data);p.write_text(json.dumps(data))

    def test_all_three_vendor_sources_resolve_exact_current_copy(self):
        for identity,module in [('collector_legacy',frozen_helpers.legacy),('upstream_depth',frozen_helpers.upstream),('geometry_bitmap',frozen_helpers.geometry)]:
            actual=paths.frozen_source(identity)
            self.assertEqual(Path(module.__file__).resolve(),actual)
            actual.relative_to(HERE/'vendor')

    def test_different_cwd_does_not_change_source_or_run_identity(self):
        expected=paths.frozen_source('collector_legacy');previous=Path.cwd()
        try:
            os.chdir(self.root)
            self.assertEqual(paths.frozen_source('collector_legacy'),expected)
            self.assertEqual(paths.load_context()['code_dir'],str(HERE))
        finally:os.chdir(previous)

    def test_explicit_independent_root_never_falls_back_to_other_copy(self):
        code=self.copy_case();actual=paths.frozen_source('collector_legacy',code)
        self.assertEqual(actual,code/'vendor/legacy_capture.py')
        self.assertNotEqual(actual,Path(frozen_helpers.legacy.__file__).resolve())

    def test_wrong_vendor_sha_rejected(self):
        code=self.copy_case();p=code/'vendor/legacy_capture.py';p.write_bytes(p.read_bytes()+b'\n# corrupted synthetic fixture\n')
        with self.assertRaises(paths.IntegrityError):paths.frozen_source('collector_legacy',code)

    def test_mapping_sha_cannot_replace_retained_source_sha(self):
        code=self.copy_case();self.edit_mapping(code,lambda d:d['entries'][0].update(sha256='0'*64))
        with self.assertRaises(paths.IntegrityError):paths.frozen_source('collector_legacy',code)

    def test_missing_mapping_rejected_without_basename_guess(self):
        code=self.copy_case();self.edit_mapping(code,lambda d:d.update(entries=[e for e in d['entries'] if e['id']!='collector_legacy']))
        with self.assertRaises(paths.MappingError):paths.frozen_source('collector_legacy',code)

    def test_ambiguous_mapping_id_rejected(self):
        code=self.copy_case();self.edit_mapping(code,lambda d:d['entries'].append(copy.deepcopy(d['entries'][0])))
        with self.assertRaisesRegex(paths.MappingError,'ambiguous'):paths.frozen_source('collector_legacy',code)

    def test_ambiguous_historical_full_path_rejected(self):
        code=self.copy_case();p=code/'context.json';data=json.loads(p.read_text());data['source_provenance'].append(copy.deepcopy(data['source_provenance'][0]));p.write_text(json.dumps(data))
        with self.assertRaisesRegex(paths.MappingError,'ambiguous'):paths.frozen_source('collector_legacy',code)

    def test_missing_vendor_never_loads_another_existing_copy(self):
        code=self.copy_case();(code/'vendor/legacy_capture.py').unlink()
        with self.assertRaisesRegex(paths.MappingError,'missing'):paths.frozen_source('collector_legacy',code)

    def test_mapping_parent_escape_rejected(self):
        code=self.copy_case();self.edit_mapping(code,lambda d:d['entries'][0].update(relative_copy='../legacy_capture.py'))
        with self.assertRaises(paths.MappingError):paths.frozen_source('collector_legacy',code)

    def test_mapping_symlink_alias_rejected(self):
        code=self.copy_case();p=code/'vendor/legacy_capture.py';p.unlink();p.symlink_to(HERE/'vendor/legacy_capture.py')
        with self.assertRaisesRegex(paths.MappingError,'symbolic'):paths.frozen_source('collector_legacy',code)

    def test_layout_cannot_widen_followup_boundary(self):
        code=self.copy_case();p=code/'layout.json';data=json.loads(p.read_text());data['followup_relative']='/';p.write_text(json.dumps(data))
        with self.assertRaisesRegex(paths.MappingError,'boundary'):paths.layout(code)

    def test_absolute_output_outside_followup_rejected(self):
        with self.assertRaises(paths.MappingError):paths.checked_output('/tmp/RELOCATION_MUST_NOT_CREATE')
        self.assertFalse(Path('/tmp/RELOCATION_MUST_NOT_CREATE').exists())

    def test_relative_output_parent_escape_rejected(self):
        with self.assertRaises(paths.MappingError):paths.checked_output('../escape')

    def test_source_tree_output_rejected(self):
        with self.assertRaises(paths.MappingError):paths.checked_output(HERE/'out')

    def test_run_root_cannot_point_at_another_variant(self):
        code=self.copy_case();p=code/'layout.json';data=json.loads(p.read_text());data['run_relative']=str(paths.followup_root()/'runs/unregistered');p.write_text(json.dumps(data))
        with self.assertRaisesRegex(paths.MappingError,'variant'):paths.layout(code)

    def test_old_archive_write_rejected_before_creation(self):
        historical=paths.followup_root().parents[1]/'sources/rgbd_recorder_prep_20261027T030256Z/FORBIDDEN_READINESS_CACHE_PROBE'
        with self.assertRaises(PermissionError):historical.write_text('must not be written')
        self.assertFalse(historical.exists())

    def test_no_bytecode_or_test_cache_writes_enabled(self):
        self.assertTrue(sys.dont_write_bytecode)
        for name in ('TMPDIR','XDG_CACHE_HOME','MPLCONFIGDIR','NUMBA_CACHE_DIR','PYTHONPYCACHEPREFIX'):
            Path(os.environ[name]).relative_to(Path(os.environ['RGBD_WORKER_ROOT']))

    def test_socket_external_access_blocked_before_creation(self):
        with self.assertRaises(PermissionError):socket.socket()

    def test_unapproved_subprocess_blocked_before_exec(self):
        with self.assertRaises(PermissionError):subprocess.run(['/usr/bin/true'])
