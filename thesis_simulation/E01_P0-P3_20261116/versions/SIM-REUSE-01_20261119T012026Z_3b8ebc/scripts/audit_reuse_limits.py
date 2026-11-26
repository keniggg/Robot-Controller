"""Record what the wrist RGB and original action-stop path actually support."""
import argparse
import ast
from collections import Counter
from pathlib import Path

from PIL import Image, ImageChops

from setup_reuse import mount_info, sha, write


def run(root):
    mount_info(root)
    rgb = root / "native_runs/fixed_close/physics/rgbd"
    images = sorted(rgb.glob("*.jpg"))
    frequencies = Counter(sha(path) for path in images)
    most_common, repeated = frequencies.most_common(1)[0]
    with Image.open(images[0]) as image:
        reference = image.convert("RGB")
    extrema = [list(v) for v in reference.getextrema()]
    max_channel_delta = 0
    for path in images:
        with Image.open(path) as image:
            delta = ImageChops.difference(reference, image.convert("RGB"))
        max_channel_delta = max(max_channel_delta, *(high for low, high in delta.getextrema()))
    source = root / "source_snapshot/.worktrees/protocol-v3-upgrade/simulation_validation/virtual_execution.py"
    tree = ast.parse(source.read_text(encoding="utf-8"))
    engine, = [n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "VirtualExecution"]
    functions = {n.name: n for n in engine.body if isinstance(n, ast.FunctionDef)}
    inspected = {}
    for name in ("_stop", "_cancel", "_trajectory_command", "stop", "next_command"):
        node = functions[name]
        references = sorted({v.attr for v in ast.walk(node)
                             if isinstance(v, ast.Attribute) and v.attr.startswith("gripper_")})
        inspected[name] = {"line": node.lineno, "gripper_state_attributes_referenced": references}
    if (len(images) != 41 or repeated < 40 or inspected["stop"]["gripper_state_attributes_referenced"]
            or inspected["_stop"]["gripper_state_attributes_referenced"]
            or "gripper_curve" not in inspected["next_command"]["gripper_state_attributes_referenced"]):
        raise RuntimeError("Captured evidence differs from reviewed reuse limits")
    record = {
        "ideal_wrist_rgb_frames": len(images), "distinct_rgb_jpeg_contents": len(frequencies),
        "rgb_jpeg_sha256_counts": dict(frequencies), "most_common_jpeg_sha256": most_common,
        "max_decoded_channel_delta_across_frames": max_channel_delta,
        "decoded_extrema_per_channel": extrema, "visual_target_usable_evidence": False,
        "depth_validity_is_not_target_visibility": True,
        "virtual_execution": {
            "source": str(source.relative_to(root)), "source_sha256": sha(source), "functions": inspected,
            "arm_stop_and_goalid_cancel_reusable": True,
            "arm_cancel_is_not_a_confirmed_gripper_curve_cancel": True,
            "stop_closing_execution_mapping": "HOLD until existing gripper-specific stop/retain contract audited and measured",
        },
    }
    write(root / "audit/reuse_limits.json", record)
    finite = root / "reports/SIM-REUSE-01_有限仿真复用验证结果.md"
    with finite.open("a", encoding="utf-8") as stream:
        stream.write(f"""
## 腕部图像与停止接口的适用范围

41 张腕部彩色 JPEG 中 {repeated} 张字节相同，并且全部图像相对首帧的最大解码通道变化为 {max_channel_delta} 个灰度级。人工查看留存截图未识别出独立目标。深度像素有效率为 100%，仍无法据此确认目标可见。该工况验证了原相机渲染、采帧和时间戳链。RGB-D 产物用于记录当前观测局限，视觉部署能力待单独验证。

源码检查确认 `VirtualExecution._stop()` 仅安装机械臂停止曲线。夹指 `gripper_curve` 仍由 `next_command()` 独立推进，精确 GoalID 取消也调用同一臂停止函数。原软件用例因此只支持机械臂停止及动作取消复用。夹指 `STOP_CLOSING` 的专用执行映射维持 HOLD。 [适用范围核查](../audit/reuse_limits.json)
""")
    next_plan = root / "reports/SIM-REUSE-01_下一步研究模块实际接入方案.md"
    with next_plan.open("a", encoding="utf-8") as stream:
        stream.write("""
## 夹指停止接线的首个验收项

原机械臂的 `VirtualExecution.stop()` 和 GoalID 取消可以直接复用在机械臂动作。它们不会清除独立的夹爪插值曲线。研究 `STOP_CLOSING` 仍留在影子层。先检查是否有可复用的夹爪专用保持接口与实际回显。如果缺少，再在独立适配层实现经过授权的最小夹爪停止/保持握手。以实际生效的夹指参考、开口变化、故障状态和停止证据作为验收依据。 
""")
    print("Wrist RGB content and arm vs gripper STOP scope verified")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    run(parser.parse_args().root.resolve(strict=True))
