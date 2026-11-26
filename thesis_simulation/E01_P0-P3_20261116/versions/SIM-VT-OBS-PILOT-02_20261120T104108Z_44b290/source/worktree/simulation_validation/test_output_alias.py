"""Kernel-backed output alias checks; no physical simulation or grasp claim."""
import os
from pathlib import Path
import pytest


def test_alias_is_same_verified_disk_and_offline_audit_path_is_real():
    from simulation_validation.replay import original_module
    root=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    alias=Path(os.environ['SIMULATION_VALIDATION_OUTPUT_ALIAS'])
    assert os.path.samefile(root,alias)
    assert root.stat().st_dev==alias.stat().st_dev
    assert not os.statvfs(alias).f_flag & os.ST_RDONLY
    source=original_module('_simulation_original_audit_alias_probe',
        'src/alicia_flexible_grasp_supervisor/scripts/remote_grasp6d_node.py')
    target=alias/'real_audit_test.json'
    check=source._audit_storage_check(str(target))
    check();target.write_text('{"test":"original offline writer location; no motion"}\n');check()
    assert target.read_bytes()==(root/target.name).read_bytes()
    assert os.path.samefile(target,root/target.name)
    # The actual production-managed root retains its original read-only
    # rejection. The alias cannot turn a production directory writable.
    managed=root.parents[2]/'must_remain_read_only.json'
    with pytest.raises(Exception):source._audit_storage_check(str(managed))
