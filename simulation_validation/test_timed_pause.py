"""Process selection tests only; no physical result is implied."""
from pathlib import Path
from simulation_validation.timed_pause import qualifies, identity, same_process
import os


def test_exact_module_and_output_scope(tmp_path):
    root = tmp_path/'experiment'; root.mkdir()
    argv = ['/usr/bin/python3','-B','-m','simulation_validation.a_physics_run','run',
            '--output',str(root/'round_1')]
    assert qualifies(argv, root)['output'] == str(root/'round_1')
    assert qualifies(argv, tmp_path/'other') is None
    assert qualifies([x.replace('simulation_validation.a_physics_run','real_driver') for x in argv],root) is None
    assert qualifies(['/usr/bin/python3','-c',' '.join(argv)],root) is None
    link = root/'link'; link.symlink_to(tmp_path/'outside')
    assert qualifies(argv[:-1]+[str(link/'round_1')],root) is None


def test_pid_reuse_or_command_change_is_rejected():
    row = identity(os.getpid())
    assert same_process(row)
    assert not same_process(dict(row,start_ticks=row['start_ticks']+1))
    assert not same_process(dict(row,argv_sha256='0'*64))


def test_deadline_only_selects_owned_simulation_gpu_processes(tmp_path):
    root=tmp_path/'campaign';root.mkdir()
    for module in ('simulation_validation.gpu_broker','simulation_validation.gpu_registration_dispatch'):
        argv=['python3','-B','-m',module,'run','--output',str(root/'session'/'result')]
        assert qualifies(argv,root)['module']==module
        assert qualifies(argv[:-1]+[str(tmp_path/'other'/'result')],root) is None
        assert qualifies(argv[:4]+['plan']+argv[5:],root) is None
    assert qualifies(['python3','-m','tools.graspnet_baseline_server','run','--output',str(root/'production')],root) is None


def test_independent_prediction_owner_is_stopped_only_within_this_campaign(tmp_path):
    root=tmp_path/'campaign';root.mkdir()
    argv=['python3','-B','-m','simulation_validation.prediction_run','run',
          '--output',str(root/'closure')]
    assert qualifies(argv,root)['module']=='simulation_validation.prediction_run'
    assert qualifies(argv[:-1]+[str(tmp_path/'other'/'closure')],root) is None
    assert qualifies(argv[:4]+['plan']+argv[5:],root) is None
