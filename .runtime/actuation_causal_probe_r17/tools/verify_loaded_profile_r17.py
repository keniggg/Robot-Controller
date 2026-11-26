#!/usr/bin/python3
"""Read the accepted native instances and verify the final parameter profile."""
from pathlib import Path
import argparse,hashlib,json,os,socket,time,xmlrpc.client
W=Path("/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade")
D=Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller/ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1/integrated_failure_repair_r1/aligned_grasp_after_r10_powercycle_r1/gate_relaxation_r11/actuation_causal_repair_r17')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def ref(p):return dict(path=str(Path(p).resolve()),sha256=sha(p))
def main():
    a=argparse.ArgumentParser();a.add_argument('--acceptance',type=Path,required=True)
    a.add_argument('--output',type=Path,required=True);args=a.parse_args()
    acceptance=json.loads(args.acceptance.read_bytes())
    assert acceptance['passed'] and acceptance['all_configured_nodes_started'] and acceptance['source_cache_process_binding']
    planpath=D/'startup_parameter_acceptance_r17.json'
    plan=json.loads(planpath.read_bytes())
    stackpath=W/'tools/full_stack_start.py'
    n=dict(__file__=str(stackpath),__name__='_read_only_parameter_check')
    exec(compile(stackpath.read_bytes(),str(stackpath),'exec'),n)
    contract=n['read_ref'](acceptance['contract'])
    configuration=n['read_ref'](contract['configuration'])
    assert all(sha(W/p)==h for p,h in plan['source_sha256'].items())
    socket.setdefaulttimeout(5.)
    master=xmlrpc.client.ServerProxy('http://127.0.0.1:11311',allow_none=True)
    caller='/final_software_profile_readonly'
    def call(method,*pos):
        code,message,value=getattr(master,method)(caller,*pos)
        assert code==1,(method,message)
        return value
    def bind():
        assert n['process'](acceptance['master_identity']['pid'])==acceptance['master_identity']
        for name,node in acceptance['nodes'].items():
            assert call('lookupNode',name)==node['uri']
            code,message,pid=xmlrpc.client.ServerProxy(node['uri'],allow_none=True).getPid(caller)
            assert code==1 and pid==node['pid']
            assert all(n['process'](pid)[k]==node[k] for k in ('pid','start_ticks','parent_pid'))
            assert sha(Path('/proc',str(pid),'cmdline'))==node['cmdline_sha256']
    bind()
    wanted=dict(plan['explicit_parameters'],**plan['protected_and_related_parameters'])
    observed={}
    for name,value in wanted.items():
        assert configuration['parameters'].get(name)==value,('startup value differs',name)
        actual=call('getParam',name)
        assert type(actual)==type(value) or (type(actual) in (int,float) and type(value) in (int,float)),name
        assert actual==value,(name,actual,value)
        observed[name]=actual
    absent=plan['expected_absent_precedence_overrides']
    assert all(not call('hasParam',name) for name in absent)
    bind()
    output=dict(schema=1,passed=True,accepted_instances_unchanged=True,
        acceptance=ref(args.acceptance),checklist=ref(planpath),verifier=ref(Path(__file__)),
        parameters=observed,absent_overrides=absent,explicit_parameter_count=len(plan['explicit_parameters']),
        driver_startup_probe_minimum=observed['/alicia_d_driver_node/actuation_command_probe_min_delta_rad'],
        driver_instance=acceptance['nodes']['/alicia_d_driver_node'],recorded_ns=time.time_ns(),
        temperature_queried=False,motion_commands_sent=False,parameters_written=False)
    with args.output.open('x') as f:json.dump(output,f,ensure_ascii=False,indent=2);f.write('\n')
    print(json.dumps(dict(passed=True,explicit_parameters=len(plan['explicit_parameters']),driver_instance=output['driver_instance'])))
if __name__=='__main__':main()

