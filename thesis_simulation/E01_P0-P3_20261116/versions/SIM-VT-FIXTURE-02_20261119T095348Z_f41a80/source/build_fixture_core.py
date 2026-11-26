"""Compile the fixed-fixture research binary using archived r217 build inputs."""
import argparse
import json
import os
from pathlib import Path
import subprocess
from simulation_validation.evidence import checked_path, read_json, reference, write_new
from simulation_validation.isolation import WORKSPACE


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('original-build','source','header'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('original isolation required')
    cfg=read_json(reference(args.original_build))
    original=WORKSPACE/'simulation_validation/moveit_native_core.cpp'
    if reference(original)['sha256']!=cfg['source']['sha256']:
        raise ValueError('original r217 source changed')
    for field in ('binary','native_parameters','vendor_sources','original_parameter_header',
                  'generated_parameter_header','generated_kdl_source','transport_seed_patch'):
        checked_path(cfg[field])
    out=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    b=out/'moveit_native_core_fixture'
    argv=[]
    for arg in cfg['command']:
        if arg==cfg['source']['path']:arg=str(args.source)
        elif arg==cfg['binary']['path']:arg=str(b)
        elif arg=='-I'+str(Path(cfg['source']['path']).parent):arg='-I'+str(original.resolve().parent)
        elif arg.endswith('/simulation_validation/vendor/moveit_1_1_16/chainiksolver_vel_mimic_svd.cpp'):
            arg=str(original.resolve().parent/'vendor/moveit_1_1_16/chainiksolver_vel_mimic_svd.cpp')
        argv.append(arg)
    write_new(out/'build_command.json',dict(command=argv,original=reference(args.original_build),
              source=reference(args.source),header=reference(args.header),execution_authority=False))
    with (out/'compiler.log').open('xb') as log:
        process=subprocess.run(argv,stdout=log,stderr=subprocess.STDOUT,timeout=120)
    if process.returncode:
        raise RuntimeError(f'fixture C++ build failed {process.returncode}')
    record=dict(cfg,command=argv,binary=reference(b),source=reference(args.source),
                fixture_header=reference(args.header),archived_core_build=reference(args.original_build),
                algorithm_changes='exact declared fixed fixture pair plus diagnostic contact telemetry',
                installed_into_production=False,hardware_connected=False)
    write_new(out/'results.json',record)


if __name__=='__main__':
    main()
