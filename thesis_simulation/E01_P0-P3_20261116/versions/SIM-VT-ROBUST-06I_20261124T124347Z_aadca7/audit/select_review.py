"""Freeze the small verification package. SHA256SUMS inventories the full version."""
from pathlib import Path
import io
import json
import zipfile
ROOT=Path(__file__).resolve().parents[1]
def select():
    names={'SHA256SUMS','audit/review_members.json'}
    paths=['admission','reports','figures','inputs/06H','inputs/proof','final_elf_preflight','same_state_fcl','mjb_zero_step_load',
           'trust_anchor','off_guest_witness','parent_child_handshake','final_deadline','mjb_provenance']
    for rel in paths:
        names.update(str(p.relative_to(ROOT)) for p in (ROOT/rel).rglob('*') if p.is_file())
    for name in ('freeze_06h.py','input_identity.json','windows_technical_record.json','check_contracts.py','certificate_binding.json',
                 'portable_verify.py','readback.py','check_scopes.py','select_review.py','PAUSED.json','RESUMED.json'):
        names.add('audit/'+name)
    for name in ('final_receipt.json','registered_locations.json','binary_name_neighbors.json','registered_runtime/receipt.json',
                 'resumed/scan_receipt.json','repaired/exception_closure.json','opaque_named_formats.json'):
        names.add('mjb_recovery/'+name)
    for p in (ROOT/'runtime_dependencies').rglob('*'):
        if p.is_file() and 'frozen_bytes' not in p.parts and p.suffix in ('.json','.md','.c','.py','.csv','.tsv','.maps'):
            names.add(str(p.relative_to(ROOT)))
    (ROOT/'audit/review_members.json').write_text(json.dumps(sorted(names),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    b=io.BytesIO()
    with zipfile.ZipFile(b,'w',zipfile.ZIP_DEFLATED) as z:
        for n in sorted(names-{'SHA256SUMS'}):z.write(ROOT/n,n)
    assert b.tell()+150000<5000000
    print('Review files:',len(names),'Preliminary compressed bytes:',b.tell())
if __name__=='__main__':select()
