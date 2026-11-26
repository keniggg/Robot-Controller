"""Review all isolated Python sources for stepping and actuation operations."""
import argparse
import ast
from pathlib import Path

from study_p0 import save, sha

FORBIDDEN_NAMES = {"mj_step", "mj_step1", "mj_step2", "mj_fwdActuation",
                   "mj_RungeKutta", "mj_Euler", "mj_implicit", "set_control",
                   "send_joint_command", "set_actuator_target"}
FORBIDDEN_IMPORTS = {"rospy", "rclpy", "serial", "socket", "requests", "usb", "can",
                     "moveit_commander", "ctypes"}


def check(root):
    sources = sorted(file for directory in ("scripts", "safety", "tests")
                     for file in (root / directory).rglob("*.py"))
    findings = []
    for file in sources:
        tree = ast.parse(file.read_text(encoding="utf-8"), filename=str(file))
        for node in ast.walk(tree):
            if isinstance(node, ast.Call):
                target = node.func
                if (getattr(target, "attr", None) in FORBIDDEN_NAMES
                        or getattr(target, "id", None) in FORBIDDEN_NAMES):
                    findings.append([str(file.relative_to(root)), node.lineno, "barred direct API call"])
                if getattr(target, "attr", None) in {"copyto", "setattr", "fill", "put"}:
                    if any(isinstance(descendant, ast.Attribute) and descendant.attr == "ctrl"
                           for descendant in ast.walk(node)):
                        findings.append([str(file.relative_to(root)), node.lineno, "possible actuator memory write"])
            if isinstance(node, (ast.Import, ast.ImportFrom)):
                modules = [alias.name for alias in node.names] if isinstance(node, ast.Import) else [node.module or ""]
                if set(module.split(".")[0] for module in modules) & FORBIDDEN_IMPORTS:
                    findings.append([str(file.relative_to(root)), node.lineno, "hardware/transport import"])
            if isinstance(node, (ast.Assign, ast.AnnAssign, ast.AugAssign)):
                targets = node.targets if isinstance(node, ast.Assign) else [node.target]
                if any(isinstance(descendant, ast.Attribute) and descendant.attr == "ctrl"
                       for target in targets for descendant in ast.walk(target)):
                    findings.append([str(file.relative_to(root)), node.lineno, "actuator memory assignment"])
    save(root / "audit/no_actuation_source_audit.json", {
        "status": "PASS" if not findings else "REJECT", "findings": findings,
        "sources": {str(file.relative_to(root)): sha(file) for file in sources},
        "scope": "AST of isolated P0 code; complemented by runtime API guard and state invariants",
    })
    if findings:
        raise RuntimeError(f"Prohibited operations found: {findings}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True)
    check(parser.parse_args().root.resolve())
