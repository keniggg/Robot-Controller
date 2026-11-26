"""Recompute J5 recurrence timing from sealed samples and selected driver lines."""
import argparse
from collections import Counter
import json
from pathlib import Path
import re
import statistics

AXIS_DEGREES_PER_WORD = 360.0 / 4096.0
DRIVER = '/alicia_d_driver_node'
FEEDBACK_LINE = re.compile(r'Real SDK feedback: joints_deg=\[([^\]]+)\]')
COMMAND_LINE = re.compile(
    r'Streaming SDK command \(ok\): joints_deg=\[([^\]]+)\] gripper_raw=(\d+) crc=(0x[0-9A-F]+)'
)
TIME_LINE = re.compile(r'\[(\d{10}\.\d+)\]')


def log_evidence(path, start_sec, end_sec):
    feedback, commands, stale = [], [], []
    # Log output may occasionally interleave messages. Only parse full entries.
    for index, raw in enumerate(path.read_text(errors='replace').splitlines(), 1):
        line = re.sub(r'\x1b\[[0-9;]*m', '', raw)
        match = TIME_LINE.search(line)
        if match is None:
            continue
        seconds = float(match[1])
        if not start_sec <= seconds <= end_sec + 2:
            continue
        axes = FEEDBACK_LINE.search(line)
        if axes and seconds <= end_sec:
            try:
                positions = tuple(float(value) for value in axes[1].split(','))
            except ValueError:
                continue
            if len(positions) == 6:
                feedback.append((seconds, index, positions))
        command = COMMAND_LINE.search(line)
        if command and seconds <= end_sec:
            commands.append((seconds, index, command.groups()))
        if 'hardware feedback is stale' in line or 'Pausing SDK command stream' in line:
            stale.append((seconds, index, line[:280]))
    if not feedback or not commands or not stale:
        raise ValueError('missing eligible records in driver log excerpt')
    columns = tuple(zip(*(row[2] for row in feedback)))
    command_types = Counter(row[2] for row in commands)
    first_stale = min(stale, key=lambda row: row[0])
    return dict(
        source=str(path), feedback_count=len(feedback), command_count=len(commands),
        first_feedback_line=feedback[0][1], last_feedback_line=feedback[-1][1],
        first_stale_line=first_stale[1], first_stale_log=first_stale[2],
        first_feedback_precedes_stale_sec=round(first_stale[0]-feedback[0][0], 3),
        observed_feedback_span_sec=round(feedback[-1][0]-feedback[0][0], 3),
        per_axis_sampled_span_deg=[round(max(c)-min(c), 3) for c in columns],
        distinct_printed_target_gripper_and_crc=len(command_types),
        source_kind='throttled diagnostic logs with rounded positions',
    )


def compare(sample_path, timing_path, comparison_path, console_path):
    data = json.loads(sample_path.read_text())
    history = json.loads(timing_path.read_text())
    prior_trial = json.loads(comparison_path.read_text())
    rows = data['received']
    sent, accepted, raw = (rows[name] for name in ('held_sdk', 'accepted_encoder', 'raw_encoder'))
    if not all(row['owner'] == DRIVER for stream in (sent, accepted, raw) for row in stream):
        raise ValueError('unexpected driver topic owner')
    actual = [row['value'] for row in accepted]
    raw_words = [row['value'] for row in raw]
    if actual != raw_words or len(actual) < 10:
        raise ValueError('accepted and raw words differ or are missing')
    parser_delay = [encoder['stamp_ns']-source['stamp_ns'] for encoder, source in zip(accepted, raw)]
    if min(parser_delay) < 0 or max(parser_delay) >= 1_000_000:
        raise ValueError('raw frame and accepted sample do not align')
    targets = {sample['value'] for sample in sent}
    if len(targets) != 1:
        raise ValueError('fixed J5 target was not observed')
    same_goal = next(iter(targets))
    tx_intervals = [(b['stamp_ns']-a['stamp_ns'])/1e6 for a,b in zip(sent,sent[1:])]
    latest_stable_length = len(actual)
    for index, value in enumerate(reversed(actual)):
        if value != actual[-1]:
            latest_stable_length = index
            break
    early = accepted[:-latest_stable_length]
    if len(early) < 2:
        raise ValueError('insufficient encoder samples before the final identical run')
    early_rx_intervals = [(b['stamp_ns'] - a['stamp_ns']) / 1e6 for a, b in zip(early, early[1:])]
    current = dict(
        sample_path=str(sample_path), fixed_sdk_j5_word=same_goal, sdk_message_count=len(sent),
        driver_speed_request_deg_s=data['parameters'][DRIVER+'/joint_speed_deg_s'],
        sdk_median_interval_ms=round(statistics.median(tx_intervals), 3),
        accepted_raw_pairs=len(actual), raw_parser_to_accepted_max_ns=max(parser_delay),
        j5_peak_to_peak_deg=round((max(actual)-min(actual))*AXIS_DEGREES_PER_WORD, 3),
        first_oscillating_encoder_group={
            'frames':len(early),
            'duration_sec':round((early[-1]['stamp_ns'] - early[0]['stamp_ns']) / 1e9, 3),
            'j5_span_counts':max(row['value'] for row in early)-min(row['value'] for row in early),
            'median_encoder_interval_ms':round(statistics.median(early_rx_intervals),3),
        },
        final_equal_word_samples=latest_stable_length,
        last_encoder_stamp_ns=accepted[-1]['stamp_ns'],
        last_sdk_stamp_ns=sent[-1]['stamp_ns'],
        automatic_task_active=rows['task'][-1]['value']['active'],
        manual_mode=rows['gui'][-1]['value'],
    )
    before, after = (prior_trial['comparison'][key] for key in ('before', 'after'))
    other_deltas = [
        round(abs(p-q)*AXIS_DEGREES_PER_WORD, 2)
        for i,(p,q) in enumerate(zip(before['sdk_final_words'],after['sdk_final_words'])) if i!=4
    ]
    return dict(
        recurrence=current,
        driver_log=log_evidence(console_path, 1795594718.9, 1795594804.95),
        historical_stable_sections_sec=[
            round(item['identical_sdk_position_hold_windows'][0]['duration_sec'],2)
            for item in history['runs']
        ],
        historical_same_j5_target_comparison={
            'prior_peak_to_peak_j5_deg':before['j5_peak_to_peak_deg'],
            'later_peak_to_peak_j5_deg':after['j5_peak_to_peak_deg'],
            'other_five_axis_target_abs_delta_deg':other_deltas,
            'comparison_window_sec':prior_trial['comparison_window_sec'],
        },
    )


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('current_sample', type=Path)
    p.add_argument('historical_timing', type=Path)
    p.add_argument('trial_comparison', type=Path)
    p.add_argument('original_driver_log', type=Path)
    p.add_argument('output', type=Path)
    a=p.parse_args()
    evidence=compare(a.current_sample,a.historical_timing,a.trial_comparison,a.original_driver_log)
    with a.output.open('x') as f:
        json.dump(evidence,f,ensure_ascii=False,indent=2)
        f.write('\n')
    print(json.dumps(evidence,ensure_ascii=False))
