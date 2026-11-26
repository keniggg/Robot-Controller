"""Explicit finite SSD cleanup using the existing verified trace/lease engine.

This entry has no discovery, auto-catalog, service, upload or robot operations.
Its reviewed plan binds the storage identity, exact paths and user permission.
The original SanStand executor remains unchanged.
"""
import json
from pathlib import Path
import sys
import time

TOOLS = Path(__file__).resolve().parents[1] / 'tools'
sys.path.insert(0, str(TOOLS))
from experiment_storage import select
from minimal_experiment_trace import (Cleanup, StorageControlChanged, identity,
                                      sha_file)


class SSDFiniteCleanup(Cleanup):
    def __init__(self, run):
        run = Path(run).absolute()
        plan = json.loads((run / 'plan.json').read_bytes())
        self.storage = select('ssd')
        if (plan.get('backend') != 'ssd' or plan.get('scope_reviewed') is not True
                or plan.get('adapter_sha256') != sha_file(Path(__file__))
                or run.parent != self.storage.base / 'maintenance'
                or not run.name.startswith('minimal_trace_cleanup_ssd_')):
            raise StorageControlChanged('explicit reviewed SSD plan required')
        self.storage.validate(run, expected=plan['storage_binding'])
        self.reviewed_paths = frozenset(row['path'] for key in ('text_files', 'raw_files')
                                       for row in plan[key])
        super().__init__(self.storage.base, run, production=True)
        self.mounted()

    def mounted(self):
        if identity(self.plan_path.stat()) != self.plan_identity:
            raise StorageControlChanged('reviewed cleanup plan identity changed')
        if time.monotonic() >= self.next_integrity_check:
            self.storage.validate(self.run, expected=self.plan['storage_binding'])
            if (sha_file(self.plan_path) != self.plan_sha
                    or sha_file(Path(__file__)) != self.plan['adapter_sha256']):
                raise StorageControlChanged('reviewed plan or SSD adapter changed')
            self.next_integrity_check = time.monotonic() + 1.
        control = json.loads((self.root / 'maintenance/storage_control.json').read_bytes())
        config = json.loads((self.root / 'grasp_records/archive_config.json').read_bytes())
        if (control.get('state') != 'resumed' or control.get('archive_policy') != 'local_only'
                or config.get('archive_policy') != 'local_only'
                or config.get('upload_enabled') is not False
                or config.get('delete_enabled') is not False):
            raise StorageControlChanged('local-only storage policy changed')

    def path(self, relative):
        if relative not in self.reviewed_paths:
            raise StorageControlChanged('path absent from finite reviewed cleanup plan')
        return super().path(relative)


if __name__ == '__main__':
    if len(sys.argv) != 2:
        raise SystemExit('usage: python -m simulation_validation.ssd_trace_cleanup REVIEWED_RUN')
    print(json.dumps(SSDFiniteCleanup(sys.argv[1]).run_cleanup(), ensure_ascii=False))
