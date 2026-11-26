"""Capture raw contact telemetry without changing native collision semantics."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess

from simulation_validation.evidence import checked_path, read_json, reference, write_new


def call(argv, log, timeout):
    result = subprocess.run([str(v) for v in argv], check=False, capture_output=True, timeout=timeout)
    log.write_bytes(result.stdout + result.stderr)
    if result.returncode:
        raise RuntimeError(f'native subprocess failed, see {log}')


def checked_original_fields(old, current):
    expected = old['states'][0]
    actual = current['states'][0]
    for key in ('bounds','collision','tool0_transform_row_major'):
        if expected[key] != actual[key]:
            raise ValueError('different original probe field: '+key)
    keys = ('first','second','depth_m')
    def base_contacts(state):
        return sorted(tuple(contact[key] for key in keys) for contact in state['contacts'])
    if base_contacts(expected) != base_contacts(actual):
        raise ValueError('different original probe collision pairs or depths')
    return True


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--config',type=Path,required=True)
    cli.add_argument('--diagnostic-source',type=Path,required=True)
    cli.add_argument('--diagnostic-patch',type=Path,required=True)
    args=cli.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('original kernel namespace required')
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    config=json.loads(args.config.read_text())
    prior=read_json(config['baseline_pair_diagnostic'])
    build=read_json(prior['build'])
    original=checked_path(build['binary'])
    original_source=checked_path(prior['source'])
    if reference(original_source)['sha256']!=build['source']['sha256']:
        raise ValueError('frozen FCL probe source changed')
    old_urdf=checked_path(prior['robot'])
    srdf=checked_path(prior['srdf'])
    old_raw_query=checked_path(config['baseline_pair_request'])
    recorded=read_json(config['baseline_pair_result'])
    actual_query=out/'exact_query.json'
    shutil.copyfile(old_raw_query,actual_query)

    first_path=out/'original_probe_result.json'
    call([original,old_urdf,srdf,actual_query,first_path],out/'original_probe.log',30)
    first=json.loads(first_path.read_text())
    checked_original_fields(recorded,first)

    binary=out/'moveit_scene_probe_diagnostic'
    argv=[str(args.diagnostic_source) if token==build['source']['path']
          else str(binary) if token==build['binary']['path'] else token for token in build['argv']]
    if argv.count(str(args.diagnostic_source))!=1 or argv.count(str(binary))!=1:
        raise RuntimeError('frozen build recipe cannot be reproduced')
    write_new(out/'build_command.json',dict(argv=argv, original_build=prior['build'],
              original_source=reference(original_source),diagnostic_source=reference(args.diagnostic_source),
              diagnostic_patch=reference(args.diagnostic_patch),alteration='telemetry fields only'))
    call(argv,out/'compiler.log',90)
    output=out/'contact_coordinates.json'
    call([binary,old_urdf,srdf,actual_query,output],out/'diagnostic_probe.log',30)
    detailed=json.loads(output.read_text())
    checked_original_fields(first,detailed)
    if detailed['states'][0]['bounds']!='true' or detailed['states'][0]['collision']!='true':
        raise ValueError('diagnostic must maintain the original rejected collision/support state')
    write_new(out/'contact_coordinates_receipt.json',dict(
        scope='original collision checking with diagnostic contact fields',
        baseline_pair_result=config['baseline_pair_result'],unchanged_baseline_fields=True,
        unchanged_frozen_urdf=prior['robot'],unchanged_frozen_srdf=prior['srdf'],
        query=reference(actual_query),original_binary=reference(original),
        original_probe_result=reference(first_path),diagnostic_binary=reference(binary),
        diagnostic_result=reference(output),execution_authority=False,mj_steps=0))


if __name__=='__main__':
    main()
