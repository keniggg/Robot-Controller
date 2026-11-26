import importlib,os,socket,subprocess,sys,unittest
from pathlib import Path
from research_paths import ROOT,checked_output
class Isolation(unittest.TestCase):
    def test_socket_blocked_before_kernel(self):
        with self.assertRaises(PermissionError):socket.socket()
    def test_device_module_import_blocked(self):
        with self.assertRaises(PermissionError):__import__('rospy')
    def test_subprocess_blocked(self):
        with self.assertRaises(PermissionError):subprocess.run(['/usr/bin/true'])
    def test_old_seal_write_refused(self):
        p=ROOT.parent/'relocation_offline_readiness_20261027T112337Z'/'MUST_NOT_EXIST'
        with self.assertRaises(PermissionError):p.write_text('refused')
        self.assertFalse(p.exists())
    def test_no_bytecode_and_scoped_temp(self):
        self.assertTrue(sys.dont_write_bytecode);self.assertTrue(str(os.environ['TMPDIR']).startswith(str(ROOT/'runs')))
    def test_loaded_helpers_inside_new_copy(self):
        import frozen_helpers,frames,passive_phases
        for m in (frozen_helpers.legacy,frozen_helpers.upstream,frozen_helpers.geometry,frames,passive_phases):self.assertTrue(ROOT in Path(m.__file__).resolve().parents)
    def test_output_symlink_refused(self):
        p=Path(os.environ['TEST_OUTPUT'])/'alias';p.symlink_to(ROOT.parent/'relocation_offline_readiness_20261027T112337Z')
        with self.assertRaises(ValueError):checked_output(p/'new')
        p.unlink()
