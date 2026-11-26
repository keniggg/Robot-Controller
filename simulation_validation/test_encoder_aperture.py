"""SDK endpoint digitization: constructed boundaries and actual recorded states.

No physical stepping, task completion or hardware calibration is claimed.
"""
import hashlib
import json
import os
from pathlib import Path

import numpy as np
import pytest

from simulation_validation.inprocess_transport import InProcessTransport
from simulation_validation.virtual_feedback import VirtualFeedback
from simulation_validation.test_virtual_feedback import encoder_parameters


@pytest.fixture(scope='module')
def encoder():
    params=encoder_parameters()
    bus=InProcessTransport(params,1_000_000_000).install()
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'endpoint_encoder';out.mkdir()
    driver=VirtualFeedback(bus,params,out,'constructed-boundary-only','0'*64,
                           measurement_model='sdk_encoder')
    try:yield driver,bus,out
    finally:driver.close();bus.close()


def positions(gap):
    return np.array([.1,-.2,.3,-.4,.5,-.6,-gap/2.,gap/2.])


def test_original_counts_and_commands_are_unchanged(encoder):
    driver,_,_=encoder
    for count in range(1001):
        gap=count/1000.*.05;q=positions(gap)
        original,words=driver.quantize_measurement(q)
        actual,encoded=driver.quantize_measurement(q,physical_aperture_m=gap)
        assert np.array_equal(actual,original) and np.array_equal(encoded,words)
    for gap in (-.000000003,.050000003):
        q=positions(gap)
        with pytest.raises(ValueError):driver.quantize_command(q)
        with pytest.raises(ValueError):driver.quantize_measurement(q)


@pytest.mark.parametrize('gap,physical,word',[
    (-.000000003,0.,0),(-.00002499,0.,0),
    (.050000003,.049999497,1000),(.05002499,.05,1000)])
def test_only_sensor_endpoint_cell_uses_actual_physical_clearance(encoder,gap,physical,word):
    driver,_,_=encoder;q=positions(gap);before=q.copy()
    measured,words=driver.quantize_measurement(q,physical_aperture_m=physical)
    assert int(words[-1])==word and measured[-1] in (0.,.05)
    assert np.array_equal(q,before)


@pytest.mark.parametrize('gap,physical',[
    (.05002501,.05),(-.00002501,0.),(.051,.049),(-.001,.001),
    (.050000003,.050000000001),(.050000003,-.000000000001),
    (.049,float('nan')),(.049,float('inf')),(.049,True),(.049,'0.049'),
    (float('nan'),.04),(float('inf'),.04)])
def test_invalid_or_physical_excess_inputs_still_reject(encoder,gap,physical):
    driver,_,_=encoder
    with pytest.raises(ValueError):
        driver.quantize_measurement(positions(gap),physical_aperture_m=physical)


def test_endpoint_feedback_keeps_raw_state_time_and_no_fabricated_actuation(encoder):
    driver,bus,out=encoder
    q=positions(.050000003);v=np.zeros(8)
    for index in range(1,5):
        stamp=1_000_000_000+index*100_000_000;bus.advance(stamp,run_timers=False)
        status=driver.observe(q,v,stamp,index,positions(.04),physical_aperture_m=.049999497)
        bus.drain();assert not status.startswith('CONFIRMED:')
    rows=[json.loads(l) for l in (out/'virtual_feedback.jsonl').read_text().splitlines()]
    assert len(rows)==4
    for index,row in enumerate(rows,1):
        assert row['positions']==q.tolist() and row['raw_aperture_m']>.05
        assert row['public_aperture_m']==.05 and row['encoder_endpoint_cell_used']
        assert row['physical_cad_aperture_m']==.049999497
        assert row['stamp_ns']==1_000_000_000+index*100_000_000
        assert row['real_mj_step_calls']==index
    with pytest.raises(ValueError,match='source clock reversal'):
        driver.observe(q,v,stamp,5,q,physical_aperture_m=.049999497)


def test_every_recorded_r719_state_without_rewriting_physics(encoder):
    driver,_,out=encoder
    source=Path(os.environ['SIMULATION_ENCODER_HISTORY'])
    expected=os.environ['SIMULATION_ENCODER_HISTORY_SHA256']
    assert hashlib.sha256(source.read_bytes()).hexdigest()==expected
    count=endpoint_count=0;largest_excess=0.
    with source.open() as stream:
        for line in stream:
            row=json.loads(line);m=row['measurement'];q=np.array(m['joint_qpos']);before=q.copy()
            gap=float(q[7]-q[6]);physical=m['aperture_m']
            assert 0.<=physical<=.05
            observed,words=driver.quantize_measurement(q,physical_aperture_m=physical)
            assert 0.<=observed[-1]<=.05 and np.array_equal(q,before)
            if 0.<=gap<=.05:
                original,old_words=driver.quantize_measurement(q)
                assert np.array_equal(original,observed) and np.array_equal(old_words,words)
            else:
                endpoint_count+=1
                with pytest.raises(ValueError):driver.quantize_measurement(q)
            count+=1;largest_excess=max(largest_excess,gap-.05)
    assert count==14851 and endpoint_count>0
    assert hashlib.sha256(source.read_bytes()).hexdigest()==expected
    (out/'historical_replay.json').write_text(json.dumps(dict(
        recorded_states=count,endpoint_cell_states=endpoint_count,
        maximum_raw_opening_excess_m=largest_excess,
        source_path=str(source),source_sha256=expected,source_bytes_unchanged=True,
        physical_steps=0,full_task_passed=False),indent=2)+'\n')
