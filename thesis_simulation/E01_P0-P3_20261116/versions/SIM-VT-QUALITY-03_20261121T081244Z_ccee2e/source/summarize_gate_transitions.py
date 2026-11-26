"""Report withheld runs and recovery using scores from sealed observations."""
import argparse
import csv
from collections import Counter, defaultdict
from itertools import groupby
from pathlib import Path

from evaluate_known_regressions import POLICIES, table, save
from regression_inputs import digest, json_obj, require


def summarize(rows):
    groups = defaultdict(list)
    for row in rows:
        groups[row['sequence'], row['observation_branch'], row['method']].append(row)

    for (sequence, branch, method), exposures in groups.items():
        for policy, state_column in POLICIES.items():
            withheld_runs = [
                (withheld, list(run))
                for withheld, run in groupby(exposures, key=lambda row: row[state_column] != 'VALID')
            ]
            base = dict(sequence=sequence, branch=branch, method=method, policy=policy)
            for index, (withheld, episode) in enumerate(withheld_runs):
                if not withheld:
                    continue
                recovery = withheld_runs[index + 1][1][0] if index + 1 < len(withheld_runs) else {}
                first, last = episode[0], episode[-1]
                statuses = Counter(row[state_column] for row in episode)
                reasons = Counter(row['q2_reason'] for row in episode) if policy == 'Q2' else {}
                yield dict(base, start_frame_id=first['frame_id'], end_frame_id=last['frame_id'],
                           start_delivery_sim_s=first['delivery_time_s'],
                           end_frame_delivery_sim_s=last['delivery_time_s'],
                           withheld_exposures=len(episode), hard_rejected=statuses['REJECTED'],
                           uncertain_or_unknown=statuses['UNKNOWN'] + statuses['UNCERTAIN'],
                           withheld_duration_sim_s=round(sum(float(row['held_span_s']) for row in episode), 12),
                           q2_raw_reason_counts=';'.join(f'{r}={n}' for r, n in sorted(reasons.items())),
                           outcome='VALID_RESUMED' if recovery else 'NO_RESUMPTION_BEFORE_ARCHIVE_END',
                           recovered_frame_id=recovery.get('frame_id'),
                           recovered_source_sim_s=recovery.get('source_time_s'),
                           recovered_delivery_sim_s=recovery.get('delivery_time_s'),
                           time_to_resumption_sim_s=(round(float(recovery['delivery_time_s']) -
                                                            float(first['delivery_time_s']), 12) if recovery else None),
                           recovered_offline_quality_label=recovery.get('quality_label'),
                           recovery_new_detector_anchor=recovery.get('anchor_newly_delivered'),
                           recovery_evidence_kind=recovery.get('evidence_kind'),
                           recovery_detector_anchor_age_sim_s=recovery.get('last_detector_anchor_age_s'),
                           recovery_original_q1_reason=recovery.get('q1_reason'),
                           recovery_q2_reason=recovery.get('q2_reason') if policy == 'Q2' else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result_directory', type=Path)
    args = parser.parse_args()
    source = args.result_directory / 'regression_exposure_results.csv'
    receipt = json_obj(args.result_directory / 'regression_score_receipt.json')
    source_sha = digest(source)
    require(receipt['status'] == 'PASS' and source_sha == receipt['result_sha256'][source.name],
            'Input score table does not match its sealed receipt')
    with source.open(encoding='utf-8-sig') as stream:
        results = list(summarize(csv.DictReader(stream)))
    output = args.result_directory / 'regression_recovery_events.csv'
    table(output, results)
    save(args.result_directory / 'regression_recovery_receipt.json', dict(
        status='PASS', withheld_episodes=len(results),
        resumed_episodes=sum(r['outcome'] == 'VALID_RESUMED' for r in results),
        source_sha256=source_sha, result_sha256=digest(output),
        q2_candidate_run_repeated=False, supervision_used_only_as_offline_scored_quality_label=True,
        timestamp_scope='simulation time of recorded or archived-replay deliveries for each branch',
    ))


if __name__ == '__main__':
    main()
