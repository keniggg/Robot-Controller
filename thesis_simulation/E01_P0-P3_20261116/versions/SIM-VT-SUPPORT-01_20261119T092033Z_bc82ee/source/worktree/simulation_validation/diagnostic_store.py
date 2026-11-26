"""Production diagnostic encoding on the already verified isolated SSD bind.

Only the storage transport differs. The parent validates the real disk; the
child can write its one bound output subtree, not the archive root. Production
payload validation, compression, atomic write and readback are reused intact.
"""
import json
import os
from pathlib import Path

from alicia_flexible_grasp.robot.contact_replay_receipt import (
    DiagnosticStore, ReplayStorageUnavailable)


class IsolatedDiagnosticStore(DiagnosticStore):
    def __init__(self, root):
        super().__init__(root)
        self.output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
        self.binding=json.loads((self.output/'storage_alias.json').read_bytes())
        self._ready()

    def _ready(self):
        if (os.environ.get('INTEGRATED_SANDBOX')!='1' or
                os.readlink('/proc/self/ns/net')==os.environ.get('INTEGRATED_HOST_NET_NS')):
            raise ReplayStorageUnavailable('private kernel isolation required')
        stat=self.output.stat()
        b=self.binding
        if (b['host_path']!=str(self.output) or not b['same_physical_output'] or
                b['copy_or_fallback'] or (stat.st_dev,stat.st_ino)!=(b['device'],b['inode']) or
                not os.path.samefile(self.output,b['isolated_path'])):
            raise ReplayStorageUnavailable('verified experiment output binding changed')
        if (self.root.resolve()!=self.root or self.output not in self.root.parents or
                self.root.parent.stat().st_dev!=stat.st_dev):
            raise ReplayStorageUnavailable('diagnostics must remain in the bound experiment output')
        return self.root
