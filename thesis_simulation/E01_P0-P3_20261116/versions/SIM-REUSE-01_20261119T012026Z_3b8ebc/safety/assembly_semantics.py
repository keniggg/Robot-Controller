"""Reuse the one reviewed A fixed-base exclusion in the offline P0 checker."""

from copy import copy
from hashlib import sha256
import xml.etree.ElementTree as ET

PAIR = "robot_self:base_link~Link1"
EXCLUSION = {"name": "A_srdf_base_adjacent", "body1": "world", "body2": "Link1"}
EXPECTED_XML = "e2821dfa90f275170b9acef6eb8cd2cf41e436f9d12b4a1df5171b83af205dc0"
EXPECTED_SRDF = "ac14d9a4de083d30444b3c8e762bc166a61382ec334ac455a93ac792ae6a42c2"
EXPECTED_BUNDLE = "8ca4b71d7babe06a29414deaabdc3388550678127aafec7ab1cdf30aadff4b73"


def declaration(xml):
    """Read only the explicit A rule and world collision scope from MJCF."""
    root = ET.fromstring(xml)
    world = root.find("worldbody")
    if world is None:
        raise ValueError("Missing worldbody")
    active = [geom for geom in world.findall("geom")
              if geom.get("contype", "1") != "0" or geom.get("conaffinity", "1") != "0"]
    link1 = world.find("body[@name='Link1']")
    contacts = root.findall("contact")
    pairs = [dict(child.attrib) for element in contacts for child in element
             if child.tag == "exclude"]
    return {
        "world_collision_meshes": [geom.get("mesh") for geom in active],
        "link1_is_direct_child_of_world": link1 is not None,
        "contact_element_count": len(contacts),
        "contact_entry_count": sum(map(len, contacts)),
        "explicit_exclusions": pairs,
    }


def source_proof(xml, srdf, restore_semantics):
    """Check actual imported rule, original restoration, and approved identities."""
    source = declaration(xml)
    if (source["world_collision_meshes"] != ["base_link"]
            or not source["link1_is_direct_child_of_world"]
            or source["contact_element_count"] != 1
            or source["contact_entry_count"] != 1
            or source["explicit_exclusions"] != [EXCLUSION]):
        raise ValueError("A fixed-base MJCF rule or active world geometry changed")
    srdf_root = ET.fromstring(srdf)
    allowed = [pair.attrib for pair in srdf_root.findall("disable_collisions")
               if {pair.get("link1"), pair.get("link2")} == {"base_link", "Link1"}]
    if len(allowed) != 1 or allowed[0]["reason"] != "Adjacent":
        raise ValueError("No unique SRDF Adjacent declaration")
    if sha256(xml).hexdigest() != EXPECTED_XML or sha256(srdf).hexdigest() != EXPECTED_SRDF:
        raise ValueError("Unreviewed XML or SRDF identity")
    root = ET.fromstring(xml)
    root.remove(root.find("contact"))
    restored, receipt = restore_semantics(ET.tostring(root, encoding="unicode"), "adjacent")
    if declaration(restored) != source:
        raise ValueError("Original restore_semantics no longer generates the same scope")
    if receipt["sources"]["adjacency_srdf"]["sha256"] != EXPECTED_SRDF:
        raise ValueError("Original source uses a different SRDF")
    return {"model": source, "srdf_declaration": dict(allowed[0]),
            "original_restore_receipt": receipt}


def compiled_proof(checker):
    """Ensure compiler mapping cannot suppress a different pair."""
    m, mj = checker.model, checker.mj
    if checker.model_hash != EXPECTED_BUNDLE:
        raise ValueError("Unreviewed model package")
    if checker.configuration_error:
        raise ValueError("Unverified scene configuration")
    obj = mj.mjtObj
    world = mj.mj_name2id(m, obj.mjOBJ_BODY, "world")
    link1 = mj.mj_name2id(m, obj.mjOBJ_BODY, "Link1")
    if (world != 0 or link1 != 1 or m.body_parentid[link1] != world
            or m.nexclude != 1 or m.exclude_signature.tolist() != [1]
            or mj.mj_id2name(m, obj.mjOBJ_EXCLUDE, 0) != EXCLUSION["name"]):
        raise ValueError("Compiled A assembly rule changed")
    active = [i for i in range(m.ngeom) if m.geom_contype[i] or m.geom_conaffinity[i]]
    world_geoms = [i for i in active if m.geom_bodyid[i] == world]
    link1_geoms = [i for i in active if m.geom_bodyid[i] == link1]
    if len(world_geoms) != 1 or len(link1_geoms) != 1:
        raise ValueError("Body-wide rule would hide additional collision geometry")
    first, second = world_geoms[0], link1_geoms[0]
    for i, name in [(first, "base_link"), (second, "Link1")]:
        if (m.geom_type[i] != int(mj.mjtGeom.mjGEOM_MESH)
                or mj.mj_id2name(m, obj.mjOBJ_MESH, int(m.geom_dataid[i])) != name):
            raise ValueError("Compiled assembly geometry changed")
    support, target = checker.support_id, checker.target_id
    if any(m.geom_bodyid[i] in (world, link1) for i in (support, target)):
        raise ValueError("Environment geometry became part of assembly exclusion")
    return first, second


def aligned_copy(original, model_xml, srdf, restore_semantics):
    """Create a diagnostic-only checker view. Preserve the independent original."""
    proof = source_proof(model_xml, srdf, restore_semantics)
    first, second = compiled_proof(original)
    excluded = [(i, pair) for i, pair in enumerate(original.pairs) if pair[0] == PAIR]
    if (len(excluded) != 1 or excluded[0][1][1:] != (first, second)
            or len(original.pairs) != 64):
        raise ValueError("Unexpected reviewed pair inventory")
    index = excluded[0][0]
    aligned = copy(original)
    aligned.pairs = [pair for i, pair in enumerate(original.pairs) if i != index]
    aligned.shape_pairs = [pair for i, pair in enumerate(original.shape_pairs) if i != index]
    aligned.sweeps = [pair for i, pair in enumerate(original.sweeps) if i != index]
    proof["query_pair"] = PAIR
    proof["geometry_ids"] = [first, second]
    proof["scope"] = "one explicit A assembly pair, offline only"
    return aligned, proof
