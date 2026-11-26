"""Persist inspectable, explicitly simulated recording and failure examples."""
import argparse
import datetime
import json
import os
from pathlib import Path
import resource
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE)); sys.dont_write_bytecode=True
CONTEXT=json.loads((HERE/'context.json').read_text()); RUN=Path(CONTEXT['run_dir'])


def main():
    raise RuntimeError('historical entrypoint disabled; use guarded post-relocation regression only')
    parser=argparse.ArgumentParser();parser.add_argument('--name',default='synthetic_contract_r1');args=parser.parse_args()
    if not os.path.ismount('/media/zhuyupei/SanStand'):raise SystemExit('SanStand missing; no fallback')
    output=RUN/'results'/args.name;output.mkdir()
    from offline_guard import install
    blocked=install(RUN)
    import numpy as np
    from frames import PLANES
    from fixtures import fixture
    from frozen_helpers import legacy
    from recorder import RecordingSession, verify_session
    from producer_events import ProducerJournal
    start,cpu=time.monotonic(),time.process_time()
    session=RecordingSession(output/'SIMULATED_complete_local_recording','synthetic_fixture')
    journal=ProducerJournal('synthetic_fixture','SIMULATED_owner',3)
    for seq,outcome,publication in [(0,'accepted','published'),(1,'rejected','not_applicable'),
                                     (2,'read_error','not_applicable'),(3,'accepted','dropped')]:
        e=fixture(seq,shape=(5,7),unit=.00037)
        journal.observe(dict(source_kind='synthetic_fixture',owner_id='SIMULATED_owner',epoch=3,
            input_seq=seq,read_id='SIMULATED_read_%s'%seq,outcome=outcome,publication_outcome=publication,
            filter_processed=outcome=='accepted',capture_id=e['upstream_metadata']['capture_id'] if outcome=='accepted' else None,
            input_pixels_available=outcome=='accepted',
            reason='SIMULATED explicit recorded outcome; no SDK/filter execution'))
        if outcome=='accepted':
            if not session.submit(e):raise AssertionError('simulated nominal input rejected')
            session.q.join()
    producer=journal.finish();session.attach_document('producer_journal.json',legacy.json_bytes(producer))
    summary=session.close(source_counts=producer['counts']);closed=verify_session(session.root)
    overflow=RecordingSession(output/'SIMULATED_queue_overflow','synthetic_fixture',capacity=1,start_worker=False)
    assert overflow.submit(fixture(0));assert not overflow.submit(fixture(1));overflow_summary=overflow.close()
    missing=RecordingSession(output/'SIMULATED_missing_owner_readback','synthetic_fixture')
    assert missing.submit(fixture(with_evidence=False));missing_summary=missing.close()
    checks=[]
    for row in json.loads((session.root/'frames_index.json').read_text()):
        frame=session.root/row['folder'];record=json.loads((frame/'record.json').read_text())
        source=fixture(0 if row['input_index']==0 else 3,shape=(5,7),unit=.00037)
        for n in PLANES:
            saved=np.load(str(frame/(n+'.npy')),allow_pickle=False)
            assert saved.dtype==source['arrays'][n].dtype and saved.tobytes()==source['arrays'][n].tobytes()
        assert record['advanced_parameters']['status']=='recorded'
        checks.append(dict(capture_id=record['capture_id'],all_six_planes_identical=True,
                           raw_advanced_readback_preserved=True,owner_epoch_bound=True))
    result=dict(status='passed',source_kind='synthetic_fixture',actual_hardware_data=False,
        recorded_checks=checks,source_counts=producer['counts'],observer_counts=summary['counts'],
        source_sequence_complete=summary['source_sequence_complete'],
        file_integrity=closed,overflow_is_explicit=overflow_summary['counts']['queue_overflow_dropped']==1,
        overflow_not_complete=not overflow_summary['observer_capture_complete'],
        missing_state_remains_unknown=missing_summary['unresolved_record_fields'],
        warmup_30_analysis_150_not_selected=True,physical_accuracy_verified=False,
        precise_temporal_replay_performed=False,guard_actions=blocked,
        wall_elapsed_sec=time.monotonic()-start,process_cpu_sec=time.process_time()-cpu,
        maximum_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    assert result['overflow_is_explicit'] and result['overflow_not_complete']
    (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    with (RUN/'logs/commands.jsonl').open('a',encoding='utf-8') as f:
        f.write(json.dumps({'argv':[sys.executable,'-I','-B',str(Path(__file__).resolve()),'--name',args.name],
            'cwd':os.getcwd(),'result':str(output/'result.json')},ensure_ascii=False)+'\n')
    print(json.dumps({k:result[k] for k in ('status','source_counts','observer_counts','overflow_is_explicit','missing_state_remains_unknown','wall_elapsed_sec')},ensure_ascii=False))
    return 0


if __name__=='__main__':raise SystemExit(main())
