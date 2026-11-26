"""Plan and run each admitted trajectory once in the frozen scenario order."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]


def write(path,value):
    with path.open('x',encoding='utf-8') as f:
        json.dump(value,f,ensure_ascii=False,indent=2)
        f.write('\n')


def main():
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument('--cpus',default='0,1,2,3')
    args=arg.parse_args()
    protocol=json.loads((ROOT/'configs/experiment_protocol.json').read_bytes())
    driver=ROOT/'audit/actual_frozen_set_start.json'
    write(driver,{'version':ROOT.name,'ordered_scenarios':protocol['scenario_order'],'cpu_affinity':args.cpus,
        'policy':'one attempt each, continue after a blocked scenario, preserve receipts'})
    stages=[]
    for scenario, frozen in protocol['scenarios'].items():
        receipt=ROOT/f'audit/physical_{scenario}_driver.json'
        if frozen['status']!='ADMITTED':
            outcome={'scenario':scenario,'status':'BLOCKED_NATIVE','reason':frozen['reason'],
                     'actual_launches':0,'new_mj_steps':0,'ctrl_write_calls':0,'formal_exposures':0}
            write(receipt,outcome)
            stages.append(outcome)
            continue
        stage=f'physical_{scenario}'
        command=[sys.executable,'-B',str(ROOT/'source/launch_quality_stage.py'),stage,
            '--out',f'runs/{scenario}','--cpus',args.cpus,'--timeout',str(frozen['isolator_wall_limit_s'])]
        child=['--',str(ROOT/'source/bootstrap_quality_trajectory.py'),'--policy',
            str(ROOT/f'configs/{scenario}.json'),'--run-id',frozen['run_id']]
        with (ROOT/f'audit/{stage}_plan.log').open('x') as log:
            plan=subprocess.run([*command,'--mode','plan',*child],stdout=log,stderr=subprocess.STDOUT)
        actual = None
        if plan.returncode==0:
            with (ROOT/f'audit/{stage}_launch.log').open('x') as log:
                actual=subprocess.run([*command,'--mode','run',*child],stdout=log,stderr=subprocess.STDOUT)
        outcome={'scenario':scenario,'status':'DRIVER_RETURNED','plan_exit_code':plan.returncode,
            'launch_exit_code':actual.returncode if actual else None,
            'actual_launches':int((ROOT/f'runs/{scenario}_launch.json').is_file())}
        write(receipt,outcome)
        stages.append(outcome)
        print(json.dumps(outcome,ensure_ascii=False),flush=True)
    write(ROOT/'audit/frozen_set_driver_end.json',{'stages':stages})


if __name__=='__main__':
    main()
