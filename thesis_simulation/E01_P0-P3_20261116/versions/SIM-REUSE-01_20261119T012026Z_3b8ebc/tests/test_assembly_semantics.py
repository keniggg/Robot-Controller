"""Source-level mutation tests for the original A assembly alignment."""
import os
from pathlib import Path
import unittest

from safety.assembly_semantics import source_proof

PROJECT = Path("/home/zhuyupei/ssd_data/大论文/E01_P0-P3_20261116")
P0 = PROJECT / "versions/SIM-E04-B-P0_20261118T161259Z_f571fb"
DEFAULT_WORKTREE = Path("/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade")
SRDF_PATH = "src/real-arm/alicia_d_moveit/config/alicia_d_descriptions.srdf"


class FrozenAssemblyTest(unittest.TestCase):
    def setUp(self):
        self.xml = (P0 / "models/carton_proxy/model.xml").read_bytes()
        self.srdf = (Path(os.environ.get("REUSE_ORIGINAL_WORKTREE", str(DEFAULT_WORKTREE)))
                     / SRDF_PATH).read_bytes()

    def fail_restore(self, xml, profile):
        self.fail("Unapproved source reached original restoration")

    def test_extra_direct_world_geometry_does_not_align(self):
        xml = self.xml.replace(b"<worldbody>", b"<worldbody><geom type='plane'/>", 1)
        with self.assertRaisesRegex(ValueError, "world geometry changed"):
            source_proof(xml, self.srdf, self.fail_restore)

    def test_changed_pair_is_rejected(self):
        xml = self.xml.replace(b'body1="world" body2="Link1"', b'body1="world" body2="Link2"', 1)
        with self.assertRaisesRegex(ValueError, "world geometry changed"):
            source_proof(xml, self.srdf, self.fail_restore)

    def test_extra_body_exclusion_is_rejected(self):
        xml = self.xml.replace(b"</contact>", b'<exclude body1="Link1" body2="Link2"/></contact>', 1)
        with self.assertRaisesRegex(ValueError, "world geometry changed"):
            source_proof(xml, self.srdf, self.fail_restore)

    def test_even_equivalent_unaudited_xml_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "Unreviewed XML"):
            source_proof(self.xml + b" ", self.srdf, self.fail_restore)

    def test_missing_adjacent_srdf_rule_is_rejected(self):
        srdf = self.srdf.replace(b'link1="Link1" link2="base_link" reason="Adjacent"',
                                 b'link1="Link1" link2="base_link" reason="Never"', 1)
        with self.assertRaisesRegex(ValueError, "No unique SRDF"):
            source_proof(self.xml, srdf, self.fail_restore)

    def test_environment_sibling_is_not_accidentally_promoted_to_world(self):
        xml = self.xml.replace(b'<body name="detected_support" mocap="true" pos="0 0 0">',
                               b'<body name="detected_support" mocap="true" pos="0 0 0">'
                               b'<geom name="extra" type="plane" size="1 1 .1"/>', 1)
        with self.assertRaisesRegex(ValueError, "Unreviewed XML"):
            source_proof(xml, self.srdf, self.fail_restore)


if __name__ == "__main__":
    unittest.main()
