"""Emit the C++ pair data from the static source re-derivation."""
import csv
import json
from pathlib import Path
root=Path(__file__).resolve().parents[1]
rows=list(csv.DictReader((root/'geometry_136/pair_classification.csv').open()))
names={int(r[i]):r[n] for r in rows for i,n in [('i','a'),('j','b')]}
pairs=[(int(r['i']),int(r['j'])) for r in rows if r['relation']=='must_check']
if set(names)!=set(range(17)) or len(set(pairs))!=len(pairs) or len(pairs)!=85:
    raise ValueError('roster')
content=('#pragma once\nnamespace bench06k {\nstatic constexpr const char* geom_names[] = {'+
         ','.join(json.dumps(names[i]) for i in range(17))+'};\n'+
         'static constexpr int pair_ids[85][2] = {\n'+
         ',\n'.join('  {%d,%d}'%p for p in pairs)+'\n};\n}\n')
(root/'fcl_85/pair_roster.hpp').open('x').write(content)
