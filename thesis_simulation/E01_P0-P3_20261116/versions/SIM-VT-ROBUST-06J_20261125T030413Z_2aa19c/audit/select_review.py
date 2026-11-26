"""Include all technical records in the small handoff except the ten binary meshes."""
from pathlib import Path
import json
R=Path(__file__).resolve().parents[1]
paths={p.relative_to(R).as_posix() for p in R.rglob('*') if p.is_file()
       and p.relative_to(R).parts[0]!='handoff' and p.suffix.lower()!='.stl'}
paths.update(['SHA256SUMS','audit/review_members.json'])
(R/'audit/review_members.json').write_text(json.dumps(sorted(paths),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
