"""Contract/Mock tests. Real mj_step acceptance is recorded separately."""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

from simulation_validation.experiment_runner import parse_cases,collect_round
from simulation_validation.publication import PublicationReader,load_generation,atomic_replace_json


@pytest.mark.parametrize('value',['','3','-1',','.join(['0']*11)])
def test_unbounded_or_unsupported_case_list_rejected(value):
    with pytest.raises(ValueError):parse_cases(value)


def test_predeclared_case_list_is_not_expanded():
    assert parse_cases('0,1,2')==[0,1,2]


def baseline():
    root=Path(os.environ['SIM_AUTOMATION_ROOT'])
    batch=Path(os.environ.get('SIM_AUTOMATION_BASELINE',str(root/'baseline_r1')))
    generation=json.loads((batch/'round_00/package/publication.json').read_text())
    return root,generation


def test_wrong_identity_rejected():
    root,descriptor=baseline();wrong=copy.deepcopy(descriptor);wrong['run_id']='incorrect'
    with pytest.raises(ValueError):load_generation(wrong,root)


def test_corrupted_zip_hash_rejected():
    root,descriptor=baseline();wrong=copy.deepcopy(descriptor);wrong['bundle']['sha256']='0'*64
    with pytest.raises(ValueError):load_generation(wrong,root)


def test_path_escape_rejected():
    root,descriptor=baseline();wrong=copy.deepcopy(descriptor);wrong['manifest']['path']='/etc/passwd'
    with pytest.raises(ValueError):load_generation(wrong,root)


def test_generation_changes_and_corrupt_pointer_fail_closed(tmp_path):
    root,first=baseline()
    batch=Path(os.environ.get('SIM_AUTOMATION_BASELINE',str(root/'baseline_r1')))
    second=json.loads((batch/'round_01/package/publication.json').read_text())
    pointer=tmp_path/'current.json';atomic_replace_json(pointer,first)
    reader=PublicationReader(pointer,root);a=reader.get()
    atomic_replace_json(pointer,second);b=reader.get()
    assert a['manifest']['run_id']!=b['manifest']['run_id']
    assert a['archive']!=b['archive']
    pointer.write_text('{')
    with pytest.raises(ValueError):reader.get()


def test_timeout_collection_does_not_invent_physics_result(tmp_path):
    result=collect_round(tmp_path,'mujoco-'+'1'*32,0,dict(passed=False,returncode=124),[],{})
    assert result['status']=='timeout' and result['executions']==[]
    assert result['original_responses']==[] and result['raw_trajectory_rows']==0
    assert result['partial_physics_metrics']['physics_only_rtf'] is None
    assert (tmp_path/'results.json').is_file() and (tmp_path/'events.jsonl').is_file()
    assert (tmp_path/'analysis_summary.md').is_file()


def test_default_plan_creates_no_output(tmp_path):
    root,_=baseline();output=tmp_path/'not_created'
    result=subprocess.run([sys.executable,'-B','-m','simulation_validation.experiment_runner',
        '--output',str(output),'--source-manifest',str(root/'source_manifest_r1.json'),
        '--publication-root',str(root),'--publication-pointer',str(root/'serving/current.json')],
        capture_output=True,text=True)
    assert result.returncode==0,result.stderr
    assert not output.exists() and json.loads(result.stdout)['operation']=='plan'
