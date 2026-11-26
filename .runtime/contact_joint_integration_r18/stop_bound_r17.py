#!/usr/bin/python3
"""Stop only the bound previous startup after a fresh read-only idle window."""
from pathlib import Path
import hashlib, importlib.util, json, os, subprocess, sys, time
W=Path("/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade")
S=Path("/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/manual_full_restart_r17")
D=Path("/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11/joint_contact_placement_r18")/'idle_stop_r18'
def read(path): return json.loads(path.read_bytes())
def pin(path): return dict(path=str(path),sha256=hashlib.sha256(path.read_bytes()).hexdigest())
def save(path,value):
    with path.open('x') as f: json.dump(value,f,ensure_ascii=False,indent=2); f.write('\n')
def unit(name):
    p=subprocess.run(['systemctl','--user','show',name,'--property=MainPID,ActiveState,SubState,InvocationID'],capture_output=True,text=True)
    return dict(line.split('=',1) for line in p.stdout.splitlines() if '=' in line)
def main():
    assert Path('/media/zhuyupei/SanStand').is_mount()
    D.mkdir()
    startup=read(S/'startup.json'); acceptance=read(S/'acceptance_after_alignment_r1/result.json')
    assert acceptance['passed'] and startup['dispatched']
    core=startup['components']['core']['unit']; sim=startup['components']['simulation']['unit']
    wanted={core:dict(MainPID=acceptance['core_service']['MainPID'],InvocationID=acceptance['core_service']['InvocationID']),
            sim:dict(MainPID=str(acceptance['simulation']['pid']),InvocationID=acceptance['simulation']['invocation_id'])}
    before={name:unit(name) for name in wanted}
    for name,expected in wanted.items():
        assert before[name]['ActiveState']=='active' and before[name]['SubState']=='running',before
        assert all(before[name][k]==v for k,v in expected.items()),before
    contract=read(S/'contract.json')
    config_ref=contract['configuration']; config_path=Path(config_ref['path'])
    assert pin(config_path)==config_ref
    spec=importlib.util.spec_from_file_location('r18_stop_native_observer',W/'tools/full_stack_start.py')
    module=importlib.util.module_from_spec(spec);sys.modules[spec.name]=module;spec.loader.exec_module(module)
    import rospy
    rospy.init_node('r18_user_restart_idle_check',anonymous=True,disable_rosout=True)
    assert rospy.get_param('/gui/joint_direct_mode') is True
    observer=module.Monitor(read(config_path))
    deadline=time.monotonic()+12.
    state=None; last=''
    while time.monotonic()<deadline:
        try:
            state=observer.sample(startup['started_ns'])
            break
        except RuntimeError as e:
            last=str(e);time.sleep(.1)
    assert state is not None,last
    assert rospy.get_param('/gui/joint_direct_mode') is True
    assert {name:unit(name) for name in wanted}==before,'startup instance changed during idle observation'
    record=dict(started_ns=time.time_ns(),reason='User-authorized r18 repair installation and full restart',
                startup=pin(S/'startup.json'),acceptance=pin(S/'acceptance_after_alignment_r1/result.json'),
                before=before,manual_parameter=True,state=state,
                temperature_queried=False,torque_disable_commands_sent=False,motion_commands_sent=False)
    save(D/'intent.json',record)
    rospy.signal_shutdown('Read-only idle check complete; bound services will stop')
    stops=[]
    for name in (core,sim):
        p=subprocess.run(['systemctl','--user','stop',name],capture_output=True,text=True,timeout=25.)
        stops.append(dict(unit=name,returncode=p.returncode,stdout=p.stdout,stderr=p.stderr))
        assert p.returncode==0,stops
    after={name:unit(name) for name in wanted}
    assert all(x.get('MainPID')=='0' and x.get('ActiveState')=='inactive' for x in after.values()),after
    save(D/'receipt.json',dict(record,finished_ns=time.time_ns(),after=after,stops=stops,stopped=True))
    print(json.dumps(dict(stopped=True,receipt=str(D/'receipt.json'),state=state),ensure_ascii=False))
if __name__=='__main__':main()

