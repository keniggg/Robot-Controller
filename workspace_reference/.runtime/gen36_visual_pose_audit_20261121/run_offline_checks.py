"""Load only the isolated arithmetic candidate and run offline tests."""
import importlib.util
from pathlib import Path
import sys

here=Path(__file__).resolve().parent
runtime=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade/.runtime')
sys.path.insert(0,str(runtime));sys.path.insert(0,str(here))
spec=importlib.util.spec_from_file_location('bootstrap_mixed_geometry',here/'bootstrap_signed_candidate.py')
module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
import pytest
raise SystemExit(pytest.main(['-q','-p','no:cacheprovider',str(here/'test_signed_plane.py'),
             str(runtime/'test_bootstrap_mixed_geometry.py'),str(runtime/'test_bounded_bootstrap_sync_bound.py'),
             '-k','not test_real_geometry_reservation_and_report_match_selected_radius',
             *sys.argv[1:]]))
