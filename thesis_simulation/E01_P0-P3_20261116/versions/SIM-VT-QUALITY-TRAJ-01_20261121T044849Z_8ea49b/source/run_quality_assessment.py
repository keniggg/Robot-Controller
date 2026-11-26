"""Invoke the archived isolated launcher on nonmotion assessment stages."""
import argparse
import json
from pathlib import Path
import subprocess
import sys


SCENARIOS = ('N1','N2','N3')
ROOT = Path(__file__).resolve().parents[1]


def load(path):
    return json.loads(path.read_bytes())


def rows(path):
    return (json.loads(line) for line in path.read_bytes().splitlines() if line.strip())


def pins_from_run(scenario, mode):
    raw = ROOT/'runs'/scenario
    online = raw/'vision'
    yield raw/'observation_result.json'
    yield raw/'isolation_result.json'
    for name in ('frames.jsonl','detections.jsonl','tracking_q1.jsonl'):
        file = online/name
        if file.is_file():
            yield file
    index = online/'frames.jsonl'
    if not index.is_file():
        return
    for frame in rows(index):
        if not frame['consumer_completed']:
            continue
        for name in ('rgb','depth','support') if mode=='replay' else ('rgb','depth','capture_state'):
            yield online/frame[name+'_path']
    if mode=='replay':
        for name, columns in (('detections.jsonl',('mask',)),('tracking_q1.jsonl',('mask','outside_support','rejected_proposal'))):
            for row in rows(online/name):
                for col in columns:
                    if row[col]:
                        yield online/row[col]['path']
    else:
        yield raw/'trajectory.jsonl'


def pins_from_replay(scenario, mode):
    seal_path = ROOT/'replays'/scenario/'prediction_seal.json'
    yield seal_path
    seal = load(seal_path)
    for branch in seal['branches'].values():
        for kind in ('candidates','deliveries'):
            yield ROOT/branch[kind]['path']
        if mode == 'score':
            for row in rows(ROOT/branch['candidates']['path']):
                if row['candidate_mask']:
                    yield ROOT/row['candidate_mask']['path']


def pins_from_truth(scenario):
    out = ROOT/'supervision'/scenario
    yield out/'isolation_result.json'
    summary_path = out/'supervision_summary.json'
    yield summary_path
    summary = load(summary_path)
    index = ROOT/summary['index']['path']
    yield index
    for row in rows(index):
        yield out/row['visible_mask']['path']


def run(mode, cpus, scenario):
    if mode=='score':
        phase, out = 'quality_statistics_nullable_fov', 'results/quality_assessment'
        pins = []
        frames = 0
        for name in SCENARIOS:
            if (ROOT/'supervision'/name/'supervision_summary.json').is_file():
                pins.extend(pins_from_run(name, 'score'))
                pins.extend(pins_from_replay(name, mode))
                pins.extend(pins_from_truth(name))
                frames += load(ROOT/'supervision'/name/'supervision_summary.json')['exposures']
        timeout = max(90, 35+2*frames)
    else:
        if scenario not in SCENARIOS:
            raise ValueError('Assessment requires one frozen trajectory')
        phase=mode+'_'+scenario
        out=('replays/' if mode=='replay' else 'supervision/')+scenario
        pins = list(pins_from_run(scenario,mode))
        frames = load(ROOT/'runs'/scenario/'observation_result.json')['complete_visual_capture_calls']
        if mode=='supervise':
            if frames<=0:
                raise ValueError('A zero-frame sealed archive has no supervisor stage')
            pins.extend(pins_from_replay(scenario,mode))
            pins.append(ROOT/'replays'/scenario/'isolation_result.json')
        timeout = max(90, 35+math_budget(mode,frames))
    prefix = [sys.executable,'-B',str(ROOT/'source/launch_quality_stage.py'),phase,'--cpus',cpus,
              '--out',out,'--timeout',str(timeout)]
    for item in sorted(set(pins)):
        prefix.extend(('--pin',str(item)))
    analyzer = 'analyze_quality_trajectory_score.py' if mode=='score' else 'analyze_quality_trajectory.py'
    child = ['--',str(ROOT/'source'/analyzer),mode,'--root',str(ROOT)]
    if scenario:
        child.extend(('--scenario',scenario))
    for stage in ('plan','run'):
        subprocess.run(prefix+['--mode',stage]+child,cwd=ROOT,check=True)


def math_budget(mode, frames):
    return (3 if mode=='supervise' else 1) * frames


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('mode',choices=('replay','supervise','score'))
    cli.add_argument('--scenario',choices=SCENARIOS)
    cli.add_argument('--cpus',default='0,1,2')
    args=cli.parse_args()
    run(args.mode,args.cpus,args.scenario)
