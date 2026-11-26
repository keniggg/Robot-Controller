"""Explicit research-copy identity and output contract; no legacy fallback."""
import hashlib
import json
from pathlib import Path

HERE=Path(__file__).resolve().parent
FOLLOWUP_BOUNDARY=Path('/home/zhuyupei/alicia_wa_full/paper_innovation_validation_20261027/followups/relocation_offline_readiness_20261027T112337Z')


class MappingError(ValueError):pass
class IntegrityError(MappingError):pass


def no_alias(path):
    path=Path(path).absolute()
    if any(p.is_symlink() for p in (path,)+tuple(path.parents)):
        raise MappingError('symbolic-link path is not an explicit independent copy')
    return path.resolve()


def _beneath(path,parent):
    try:path.relative_to(parent);return True
    except ValueError:return False


def layout(code_root=None):
    code=no_alias(HERE if code_root is None else code_root)
    row=json.loads((code/'layout.json').read_text())
    if row.get('schema')!='isolated_research_layout_v1' or row.get('offline_only') is not True or row.get('external_access_allowed') is not False:
        raise MappingError('explicit offline layout required')
    followup=no_alias(code/row['followup_relative'])
    run=no_alias(code/row['run_relative'])
    if followup!=no_alias(FOLLOWUP_BOUNDARY):raise MappingError('followup boundary differs from this explicitly authorized copy')
    if row.get('version') not in ('prep','passive') or run!=followup/'runs'/row['version']:
        raise MappingError('run root differs from this explicit variant mapping')
    if not _beneath(code,followup) or not _beneath(run,followup) or run==followup or run==code or _beneath(run,code):
        raise MappingError('code/run root escapes explicit followup')
    return code,followup,run,row


def followup_root():return layout()[1]
def run_root():return layout()[2]


def load_context():
    code,followup,run,_=layout()
    value=json.loads((code/'context.json').read_text())
    value['code_dir']=str(code);value['run_dir']=str(run)
    return value


def checked_output(value,code_root=None):
    code,followup,run,_=layout(code_root)
    p=Path(value)
    if not p.is_absolute():p=run/p
    p=no_alias(p)
    if not _beneath(p,run) or p==run:raise MappingError('output outside explicitly mapped run root')
    return p


def frozen_source(identity,code_root=None):
    code,_,_,cfg=layout(code_root)
    mapping=cfg['mapping_file']
    if Path(mapping).is_absolute() or '..' in Path(mapping).parts:raise MappingError('mapping path is not local')
    data=json.loads((code/mapping).read_text())
    if data.get('schema')!='research_source_mapping_v1':raise MappingError('mapping schema differs')
    entries=data['entries']
    if len({e['id'] for e in entries})!=len(entries) or len({e['historical_copied_path'] for e in entries})!=len(entries):
        raise MappingError('ambiguous mapping identities')
    rows=[e for e in entries if e['id']==identity]
    if len(rows)!=1:raise MappingError('missing or ambiguous identity: '+identity)
    row=rows[0]
    context=json.loads((code/'context.json').read_text())
    original=[r for r in context['source_provenance'] if r['copied_path']==row['historical_copied_path']]
    if len(original)!=1:raise MappingError('missing or ambiguous historical full-path provenance')
    if original[0]['sha256']!=row['sha256']:raise IntegrityError('mapping SHA differs from retained source SHA')
    relative=Path(row['relative_copy'])
    if relative.is_absolute() or '..' in relative.parts:raise MappingError('mapped source escapes copy')
    target=no_alias(code/relative)
    if not _beneath(target,code):raise MappingError('mapped source outside copy')
    if not target.is_file():raise MappingError('explicit mapped source missing: '+str(target))
    actual=hashlib.sha256(target.read_bytes()).hexdigest()
    if actual!=row['sha256']:raise IntegrityError('frozen source SHA mismatch: '+identity)
    return target


def require_simulation(config):
    if config.get('source_kind')!='synthetic_fixture' or config.get('simulation_only') is not True or config.get('external_access_allowed') is not False:
        raise MappingError('enabled branch requires explicit synthetic_fixture simulation_only; external access forbidden')
    import offline_guard
    if not offline_guard.is_active():raise MappingError('enabled simulation requires active offline external-access guard')
