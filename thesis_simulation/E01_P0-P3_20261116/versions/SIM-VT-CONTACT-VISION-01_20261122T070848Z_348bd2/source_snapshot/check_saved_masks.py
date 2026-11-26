"""Decode all saved PNGs and compare their logical rasters with the branch's pre-encoding NPY hashes."""
import hashlib
import io
import json
from pathlib import Path
import cv2
import numpy as np

root=Path(__file__).resolve().parents[1]
counts={}
for branch in ("A","B"):
    masks=missing=0
    with (root/"predictions"/(branch+".jsonl")).open() as stream:
        for line in stream:
            r=json.loads(line)
            for method in r["methods"].values():
                for kind in ("m0","m3"):
                    ref=method[kind+"_mask"]
                    expected=method[kind+"_sha256_npy"]
                    if ref is None:
                        assert expected is None
                        missing+=1
                        continue
                    img=cv2.imread(str(root/ref),cv2.IMREAD_GRAYSCALE)
                    assert img is not None and img.shape==(489,653)
                    raw=io.BytesIO()
                    np.save(raw,img.astype(bool),allow_pickle=False)
                    assert hashlib.sha256(raw.getbuffer()).hexdigest()==expected,ref
                    masks+=1
    counts[branch]=dict(verified_decoded_masks=masks,missing_as_recorded=missing)
    assert masks+missing==1424*2*2
with (root/"audit/saved_mask_readback.json").open("x") as out:
    json.dump(dict(status="PASS",counts=counts),out,indent=2)
print(counts)
