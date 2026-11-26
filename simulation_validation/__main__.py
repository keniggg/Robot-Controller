"""Independent entry. No arguments only describe the available offline commands."""
import json
import sys


def main():
    if len(sys.argv)==1 or sys.argv[1] in ('--help','-h'):
        print(json.dumps(dict(entry='simulation_validation',default_read_only=True,
            commands=dict(catalog='hash-bound historical inventory; prints only unless --output supplied',
                freeze='verify unchanged production source; prints only unless --output supplied',
                plan='read-only batch plan',run='explicit isolated recorded-input replay'),
            hardware_access=False,production_deployment_changes=False,
            physics_or_end_to_end_success_not_implied=True),indent=2))
        return 0
    command=sys.argv.pop(1)
    if command=='catalog':
        from .build_catalog import main as target
    elif command=='freeze':
        from .freeze import main as target
    elif command in ('plan','run'):
        from .batch import main as target
        sys.argv.insert(1,command)
    else:
        raise SystemExit('unknown simulation_validation command: '+command)
    return target()


if __name__=='__main__':
    raise SystemExit(main())
