"""Storage integrity checks, not physics or grasp success."""
import gzip
import json
import pytest

from simulation_validation.prediction_records import open_prediction_trace,encode_trace_record


@pytest.mark.parametrize('suffix',['.jsonl','.jsonl.gz'])
def test_every_source_byte_and_float_survives_trace_close(tmp_path,suffix):
    path=tmp_path/('steps'+suffix)
    rows=[dict(step=i,phase='接近',q=[i*.002,-0.,1.2345678901234567,1e-250])
          for i in range(2000)]
    lines=[json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n' for row in rows]
    with open_prediction_trace(path,'xt') as stream:
        for line in lines:stream.write(line)
    stream_metrics=stream.metrics() if suffix=='.jsonl.gz' else None
    with open_prediction_trace(path,'rt') as stream:
        recovered=stream.readlines()
    assert recovered==lines and [json.loads(s) for s in recovered]==rows
    if suffix=='.jsonl.gz':
        metrics=stream_metrics
        assert metrics['fully_closed'] and metrics['dropped_records']==0
    with pytest.raises(FileExistsError):open_prediction_trace(path,'xt')


def test_interrupted_rollout_can_close_and_read_complete_prefix(tmp_path):
    path=tmp_path/'steps.jsonl.gz'
    with pytest.raises(RuntimeError):
        with open_prediction_trace(path,'xt') as stream:
            stream.write('{"step":1}\n')
            raise RuntimeError('physical rejection')
    with open_prediction_trace(path,'rt') as stream:assert list(stream)==['{"step":1}\n']
    raw=path.read_bytes();path.write_bytes(raw[:-8])
    with pytest.raises(EOFError):
        with open_prediction_trace(path,'rt') as stream:list(stream)


@pytest.mark.parametrize('mode',['w','a','wt','at','rb+'])
def test_history_cannot_be_overwritten_or_appended(tmp_path,mode):
    with pytest.raises(ValueError,match='exclusive'):
        open_prediction_trace(tmp_path/'trace.jsonl.gz',mode)


@pytest.mark.parametrize('bad',[float('nan'),float('inf'),float('-inf')])
def test_fast_trace_encoder_rejects_nonfinite_numbers_before_recording(bad):
    with pytest.raises(ValueError):encode_trace_record({'force':[1.,bad]})


def test_float_bits_large_timestamp_and_text_survive_standard_decoder():
    import numpy as np
    rng=np.random.default_rng(20261106)
    values=rng.integers(0,2**64-1,size=20000,dtype=np.uint64).view(np.float64)
    values=values[np.isfinite(values)].tolist()+[-0.,0.,5e-324,1.7976931348623157e308]
    row=dict(values=values,stamp_ns=1793956556216601554,flags=[True,False,None],
             text='观察 / RGB-D\n\\"',large_ints=[2**64,-2**80])
    actual=json.loads(encode_trace_record(row))
    assert [x.hex() for x in actual.pop('values')]==[x.hex() for x in row.pop('values')]
    assert actual==row


def test_background_writer_failure_is_reported_before_result_acceptance(tmp_path):
    from simulation_validation.prediction_records import BufferedTraceWriter
    import time
    stream=BufferedTraceWriter(tmp_path/'fault.jsonl.gz')
    class BrokenDisk:
        def write(self, data): raise OSError('injected write failure')
        def close(self): pass
    stream.stream.close()
    stream.stream=BrokenDisk()
    stream.write('x'*(stream.chunk_size+1))
    deadline=time.monotonic()+2.
    while stream.failure is None and time.monotonic()<deadline:time.sleep(.001)
    with pytest.raises(OSError,match='injected write failure'):stream.write('another sample')
    with pytest.raises(OSError,match='injected write failure'):stream.close()
    assert not stream.metrics()['fully_closed']
