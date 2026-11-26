"""Install minimal opt-in hooks against exact archived source1562 text."""
import argparse
from pathlib import Path

from grip_release import MODULES, PART, checked, load, require


def replace(text, old, replacement):
    require(text.count(old) == 1, "Archived source hook is not unique: " + repr(old))
    return text.replace(old, replacement, 1)


def new_cli(text):
    text = replace(text, "    args=parser.parse_args()\n", """    parser.add_argument('--grip01-case',type=Path,help='isolated fixed-close late-latch research case')
    args=parser.parse_args()
""")
    return text


def launcher(text):
    text = new_cli(text)
    text = replace(text, "    args=parser.parse_args()\n", """    args=parser.parse_args()
    if args.grip01_case:
        from .grip01_runtime import validate_scope
        validate_scope(args)
""")
    text = replace(text, "        motion_stage=reference(args.motion_stage) if args.motion_stage else None,\n",
                   """        motion_stage=reference(args.motion_stage) if args.motion_stage else None,
        grip01_case=reference(args.grip01_case) if args.grip01_case else None,
""")
    return replace(text, "    if args.motion_stage:command+=['--motion-stage',str(args.motion_stage)]\n",
                   """    if args.motion_stage:command+=['--motion-stage',str(args.motion_stage)]
    if args.grip01_case:command+=['--grip01-case',str(args.grip01_case)]
""")


def worker(text):
    text = new_cli(text)
    text = replace(text, "    args=parser.parse_args()\n", """    args=parser.parse_args()
    grip_scope=None
    if args.grip01_case:
        from .grip01_runtime import GripRuntime,validate_scope
        grip_scope=validate_scope(args)
""")
    text = replace(text, "    initializer=None\n", """    grip=GripRuntime(grip_scope,args,output,c,component) if grip_scope else None
    initializer=None
""")
    text = replace(text, "        motion_stage=reference(args.motion_stage) if args.motion_stage else None,\n",
                   """        motion_stage=reference(args.motion_stage) if args.motion_stage else None,
        grip01_case=reference(args.grip01_case) if args.grip01_case else None,
""")
    text = replace(text, "                    command_values=component.command(float(data.time));c['targets'][:len(command_values)]=command_values\n",
                   """                    command_values=(grip.choose(component,data.ctrl[c['actuators']].copy(),total_steps,float(data.time))
                                    if grip else component.command(float(data.time)))
                    c['targets'][:len(command_values)]=command_values
""")
    text = replace(text, "                if args.main_motion_speed_component:\n                    component.after_write(",
                   """                if grip:
                    grip.written(data.ctrl[c['actuators']].copy(),total_steps,float(data.time))
                    check_stop_deadline(output,args.run_id,deadline)
                if args.main_motion_speed_component:
                    component.after_write(""")
    text = replace(text, "                stage_contact_failure=(component.observe(last_measurement,data) if component and hasattr(component,'observe') else None)\n",
                   """                if grip:
                    stage_contact_failure=component.observe(last_measurement,data,closing_interrupted=grip.reference_active)
                else:
                    stage_contact_failure=(component.observe(last_measurement,data) if component and hasattr(component,'observe') else None)
""")
    text = replace(text, "                if failure:raise RuntimeError(failure)\n                if args.main_motion_speed_component:",
                   """                if failure:raise RuntimeError(failure)
                if grip:
                    grip.feedback(total_steps,float(data.time),component.phase,last_measurement)
                    check_stop_deadline(output,args.run_id,deadline)
                if args.main_motion_speed_component:""")
    text = replace(text, "        if closure_checks is not None:\n            status=graph.status()\n",
                   """        grip_result=reference(grip.finish(termination,total_steps)) if grip else None
        if closure_checks is not None:
            status=graph.status()
""")
    return replace(text, "            trajectory_component=component.evaluate(last_measurement,termination,simulated) if component else None,\n",
                   """            trajectory_component=component.evaluate(last_measurement,termination,simulated) if component else None,
            research_grip01=grip_result,
""")


def close_stage(text):
    text = replace(text, "    def observe(self,measurement,data):\n",
                   "    def observe(self,measurement,data,*,closing_interrupted=False):\n")
    target = "            if self.phase=='finger_closing':\n                self.close_samples+=1\n"
    return replace(text, target, """            if closing_interrupted:
                # Deliberately stopped closing has no successful-contact
                # endpoint to qualify. All collision, support and single-
                # finger object-displacement guards above remain active.
                if self.phase!='research_gripper_hold':
                    raise RuntimeError('GRIP01_INTERRUPTED_HOLD_PHASE_MISMATCH')
                detail['original_positive_closure_evaluation']='interrupted'
            elif self.phase=='finger_closing':
                self.close_samples+=1
""")


TRANSFORMS = dict(zip(MODULES, (launcher, worker, close_stage)))


def install(root):
    inherited = load(root / "source/source1562_scope.json")["inherited_files"]
    for name, edit in TRANSFORMS.items():
        relative = Path("simulation_validation") / name
        file = root / PART / relative
        checked(file, inherited[str(relative)])
        updated = edit(file.read_text(encoding="utf-8"))
        compile(updated, str(relative), "exec")
        file.write_text(updated, encoding="utf-8")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, required=True)
    install(p.parse_args().root.resolve(strict=True))
